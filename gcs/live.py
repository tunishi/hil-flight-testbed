"""
Uçuş sekmesi: uçuşu başlatır, köprünün localhost UDP 5600 yayınını dinler,
iki uçak ekranında (kartın kestirimi ↔ FlightGear'ın gerçeği) ve grafiklerde
gösterir, köprüye emir yollar (UDP 5602: hedef adımı, arıza, bitir).

Başlatma: "Uçuşu başlat" → (isteğe bağlı) FlightGear + QGC açılıp dizilir →
serbest uçuş (sil_fly.py, süre 0 = Bitir'e kadar) ya da tek senaryo
(tests/kosucu.py; süre, seed ve olaylar YAML'dan, sonunda GEÇTİ/KALDI).

Yer istasyonu kartın seri portuna dokunmaz. Uçuşu başlatan ve kartla
konuşan sil_fly.py'dir; emirler köprüye gider, köprü onları senaryoya olay
olarak ekler (kayıt başlığına düşer). Arıza köprünün sensör modelinde
bindirilir, kart habersizdir. Uçuş komut satırından başlatılmışsa
da yayın aynı şekilde görünür.
"""
import csv
import glob
import json
import os
import re
import socket
import time

import numpy as np
from PyQt6 import QtCore, QtWidgets

import aircraft  # noqa: E402
from bridge import scenario as scn  # noqa: E402
from bridge.scenario import FAULT_NAMES, fault_names  # noqa: E402
from gcs import runner as rn
from gcs import theme
from gcs.common import (CMD_ADDR, LINK_ALIGN, LINK_DOWN, ROOT, TELEM_PORT, FlightPlots, banner_style, finish,
                        finite, mono_font, section)
from gcs.pfd import PFD, ALERT, DIM, WARN

SCN_DIR = os.path.join(ROOT, "tests", "senaryolar")

# (ad, emir, değer (alt, üst, varsayılan, birim) | None, eksenler, süre | None, açıklama)
FAULTS = [
    ("Jiroskop bias'ı", "gyro_bias", (-20, 20, 2, " °/s"), ["roll", "pitch", "yaw"], None,
     "kalıcı; art arda verilirse toplanır"),
    ("GPS kaybı", "gps_loss", None, [], 10, "fix düşer, mesaj güncellenmez"),
    ("IMU donması", "imu_freeze", None, [], 3, "jiro + ivme son değerde, geçerli görünür"),
    ("Jiroskop doygunluğu", "gyro_saturation", (1, 250, 10, " °/s"), [], 20, "jiro ±sınırda kırpılır"),
    ("Aktüatör kilitlenmesi", "actuator_stuck", None, ["aileron", "elevator", "rudder", "throttle"], 10,
     "yüzey o anki değerinde kalır"),
    ("Paket kaybı", "packet_loss", (1, 100, 5, " %"), [], 30, "paket karta gitmez, kart o tik çalışmaz"),
    ("Paket gecikmesi", "packet_delay", (10, 1000, 50, " ms"), [], 30, "kumanda FG'ye geç ulaşır"),
    ("Bozuk CRC", "crc_error", (1, 100, 5, " %"), [], 30, "HIL: kart çerçeveyi reddeder; SIL: kayıp gibi"),
]

# Hızlı düğmeler: gösteride en çok kullanılanlar, varsayılan büyüklükleriyle.
QUICK_FAULTS = [
    ("Jiro bias +2 °/s", {"cmd": "gyro_bias", "value": 2, "axis": "roll"}, "roll jiroskobuna +2 °/s, kalıcı"),
    ("GPS kaybı 10 s", {"cmd": "gps_loss", "duration": 10}, "GPS fix'i 10 s düşer"),
    ("IMU donması 3 s", {"cmd": "imu_freeze", "duration": 3},
     "jiro + ivme 3 s son değerde. DİKKAT: otopilot fark etmiyor, dönüşteyse uçak devrilebilir"),
    ("Paket kaybı %5", {"cmd": "packet_loss", "value": 5, "duration": 30}, "30 s boyunca paketlerin %5'i"),
]

KEYS = ("t", "alt", "est_alt", "tgt_alt", "hdg", "est_hdg", "tgt_hdg", "roll", "est_roll", "roll_cmd",
        "pitch", "est_pitch", "ias", "est_ias", "tgt_spd", "ail", "ele", "thr", "link", "engaged", "fault")
LIVE_PANELS = ("İrtifa", "Heading", "Yatış (roll)", "Kestirim hatası")
STALE_S = 1.0
FREE = "Serbest uçuş"
TAKEOFF = "Pistten kalkış (KALK emriyle)"
TAKEOFF_KEY = "__kalkis__"
# Kartın bildirdiği kalkış fazı (autopilot/control/takeoff.h TO_*).
TO_PHASE_NAMES = ("", "gaz rampası", "koşu", "dönme", "tırmanış", "seyre geçti", "İPTAL")
# Uçuş sırasında günlüğe düşen alt süreç satırları (gerisi gürültü).
IMPORTANT = re.compile(r"!!!|UYARI|HATA|Traceback|Error|kriter gecti|Sonuc:|kayit:|MOTOR|bulunamadi|baslamaz"
                       r"|KALK|kalkis fazi|DRL")


class LiveTab(QtWidgets.QWidget):
    log_line = QtCore.pyqtSignal(str)
    scenario_done = QtCore.pyqtSignal(str)     # kampanya klasörü (tek senaryo bitti)

    def __init__(self, runner, parent=None):
        super().__init__(parent)
        self.runner = runner
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.bound = True
        try:
            self.sock.bind(("127.0.0.1", TELEM_PORT))
        except OSError:
            self.bound = False
        self.sock.setblocking(False)
        self.cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self.buf = {k: [] for k in KEYS}
        self.last = None
        self.last_rx = 0.0
        self.ended = False
        self.dirty = False
        self.pfd_dirty = False
        self.events = []     # (t, etiket) — emir ve arıza değişimleri
        self.result_text = None

        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(10)

        # --- sol: başlat, emirler, olaylar ---
        side = QtWidgets.QVBoxLayout()
        side.setSpacing(4)
        self.cmd_buttons = []
        self.fault_buttons = []     # öğrenmeli kontrolcü tezgâhında kapalı (sensör modeli yok)
        side.addWidget(self._launch_box())
        side.addWidget(self._target_box())
        side.addWidget(self._fault_box())
        lab = QtWidgets.QLabel("Olaylar")
        lab.setStyleSheet(f"color: {theme.MUTED}; font-weight: 600; margin-top: 6px;")
        side.addWidget(lab)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setFont(mono_font(8))
        self.log.setMaximumBlockCount(800)
        side.addWidget(self.log, 1)
        sidew = QtWidgets.QWidget()
        sidew.setLayout(side)
        sidew.setFixedWidth(330)
        lay.addWidget(sidew)
        self.log_line.connect(self.log.appendPlainText)

        # --- orta: durum, uçak ekranları, grafikler ---
        mid = QtWidgets.QVBoxLayout()
        mid.setSpacing(6)
        self.banner = QtWidgets.QLabel()
        self.banner.setWordWrap(True)
        self.banner.setMinimumWidth(1)       # metin uzayınca pencereyi genişletmesin
        mid.addWidget(self.banner)
        self.status = QtWidgets.QLabel(" ")
        self.status.setFont(mono_font(8))
        self.status.setStyleSheet(f"color: {theme.MUTED};")
        self.status.setMinimumWidth(1)
        mid.addWidget(self.status)
        pfds = QtWidgets.QHBoxLayout()
        pfds.setSpacing(8)
        self.pfd_est = PFD("Kartın gördüğü · kestirim")
        self.pfd_true = PFD("Gerçek · FlightGear")
        self.pfd_est.setToolTip("Otopilotun kendi durum kestirimi: uçağı buna göre uçuruyor.\n"
                                "Macenta işaretler otopilotun hedefleri.")
        self.pfd_true.setToolTip("FlightGear'ın gerçek durumu. Arızada iki ekranın ayrışmasına bak.")
        pfds.addWidget(self.pfd_est)
        pfds.addWidget(self.pfd_true)
        mid.addLayout(pfds, 4)
        row = QtWidgets.QHBoxLayout()
        lab = QtWidgets.QLabel("Grafikler · gerçek ↔ kestirim ↔ hedef")
        lab.setStyleSheet(f"color: {theme.MUTED}; font-weight: 600;")
        row.addWidget(lab)
        row.addStretch(1)
        self.window = QtWidgets.QComboBox()
        self.window.addItems(["tüm uçuş", "son 60 s", "son 20 s"])
        self.window.setCurrentIndex(1)
        self.window.currentIndexChanged.connect(lambda: setattr(self, "dirty", True))
        row.addWidget(self.window)
        mid.addLayout(row)
        self.plots = FlightPlots(interactive=False, panels=LIVE_PANELS)
        mid.addWidget(self.plots, 5)
        lay.addLayout(mid, 1)

        if self.bound:
            self._idle_banner()
        else:
            self._banner(f"UDP {TELEM_PORT} başka bir pencerede açık (demo_view / live_view?): onu kapatıp "
                         f"yer istasyonunu yeniden aç", theme.DANGER)
        self._enable(False)

        runner.output.connect(self._runner_line)
        runner.phase_changed.connect(self._phase)
        runner.finished.connect(self._runner_done)

        self.rx = QtCore.QTimer(self)
        self.rx.timeout.connect(self.receive)
        self.rx.start(20)
        self.draw_t = QtCore.QTimer(self)
        self.draw_t.timeout.connect(self.draw)
        self.draw_t.start(150)
        self.pfd_t = QtCore.QTimer(self)
        self.pfd_t.timeout.connect(self.draw_pfd)
        self.pfd_t.start(40)

    # ================= başlatma =================
    def _launch_box(self):
        box = section("Uçuş")
        g = QtWidgets.QGridLayout(box)
        g.setVerticalSpacing(6)
        # Kontrolcü: kartın otopilotu (C, SIL/HIL) ya da öğrenmeli kontrolcü tezgâhı (PC).
        self.ctrl = QtWidgets.QComboBox()
        self.ctrl.addItem("Otopilot (C kodu, SIL/HIL)", "otopilot")
        # Aynı C çekirdeğinde, aynı kestirimle kaskad yerine sinir ağı (kartta da koşar).
        self.ctrl.addItem("Sinir ağı (C kodu, SIL/HIL)", "otopilot_ag")
        if rn.DRL_AVAILABLE:
            self.ctrl.addItem("DRL ağı (PC, öğrenmiş)", "ag")
            self.ctrl.addItem("Kaskad PID (DRL tezgâhında)", "pid")
        self.ctrl.currentIndexChanged.connect(self._ctrl_changed)
        g.addWidget(QtWidgets.QLabel("kontrol"), 0, 0)
        g.addWidget(self.ctrl, 0, 1, 1, 2)
        self.turb_lab = QtWidgets.QLabel("türbülans")
        self.turb = QtWidgets.QComboBox()
        self.turb.addItems(rn.TURBULENCE)
        self.turb.setCurrentIndex(2)
        g.addWidget(self.turb_lab, 1, 0)
        g.addWidget(self.turb, 1, 1, 1, 2)
        # Öğrenmeli kontrolcüyle pistten kalkış: KALK düğmesi aynı (emir aynı biçimde köprü yerine geçen sürece gider).
        self.drl_to = QtWidgets.QCheckBox("Pistten kalkış (KALK ile)")
        self.drl_to.setToolTip("Uçak LTAC 03R'de durur. KALK: ağ seçiliyse kalkış ağı (kartın kalkış mantığı + "
                               "öğrenilmiş düzeltme), PID seçiliyse kartın kalkış mantığı kaldırır; pistin 30 m "
                               "üstünde seyir kontrolcüsü devralır.")
        self.drl_to.toggled.connect(lambda _: self._ctrl_changed())
        self.wind_lab = QtWidgets.QLabel("yan rüzgâr")
        self.wind = QtWidgets.QDoubleSpinBox()
        self.wind.setRange(-5, 5)
        self.wind.setSingleStep(1)
        self.wind.setDecimals(1)
        self.wind.setSuffix(" m/s")
        self.wind.setToolTip("+ soldan. Ağ ±5 m/s ile eğitildi; ~4 m/s üstünde duran uçak kanat ucuna yatabilir.")
        self.what_lab = QtWidgets.QLabel("ne")
        self.what = QtWidgets.QComboBox()
        self.what.currentIndexChanged.connect(self._what_changed)
        g.addWidget(self.what_lab, 2, 0)
        g.addWidget(self.what, 2, 1, 1, 2)
        self.what_hint = QtWidgets.QLabel()
        self.what_hint.setWordWrap(True)
        self.what_hint.setStyleSheet(f"color: {theme.MUTED};")
        g.addWidget(self.what_hint, 3, 1, 1, 2)
        self.dur_lab = QtWidgets.QLabel("süre")
        self.dur = QtWidgets.QDoubleSpinBox()
        self.dur.setRange(0, 3600)
        self.dur.setDecimals(0)
        self.dur.setSingleStep(30)
        self.dur.setSuffix(" s")
        self.dur.setSpecialValueText("Bitir'e kadar")
        g.addWidget(self.dur_lab, 4, 0)
        g.addWidget(self.dur, 4, 1, 1, 2)
        self.ucak_lab = QtWidgets.QLabel("uçak")
        self.ucak = QtWidgets.QComboBox()
        self.ucak.addItems(aircraft.names())
        self.ucak.setCurrentText("rascal110")
        g.addWidget(self.ucak_lab, 5, 0)
        g.addWidget(self.ucak, 5, 1, 1, 2)
        self.mode_lab = QtWidgets.QLabel("mod")
        self.mode_sil = QtWidgets.QRadioButton("SIL (PC)")
        self.mode_hil = QtWidgets.QRadioButton("HIL (kart)")
        self.mode_hil.setChecked(True)
        g.addWidget(self.mode_lab, 6, 0)
        g.addWidget(self.mode_sil, 6, 1)
        g.addWidget(self.mode_hil, 6, 2)
        self.prep = QtWidgets.QCheckBox("FlightGear + QGC'yi aç, pencereleri diz")
        self.prep.setChecked(True)
        self.prep.setToolTip("Kapalıysa FlightGear seçili uçakla açılır; QGC her seferinde yeniden başlatılır\n"
                             "(Comms Lost tuzağı). HIL'de kart takılı değilse hiçbir şey açılmaz.")
        g.addWidget(self.prep, 7, 0, 1, 3)
        self.go = QtWidgets.QPushButton()
        self.go.clicked.connect(self._go_clicked)
        g.addWidget(self.go, 8, 0, 1, 3)
        # Pistten kalkış: köprü uçağı pistte hizalayınca açılır; emir köprü → ICD → kart.
        self.kalk = QtWidgets.QPushButton("KALK")
        self.kalk.setObjectName("primary")
        self.kalk.setToolTip("Pistte hizalanmış uçağa kalkış emri: kart gazı açar, pist yönünü tutar, "
                             "kalkar ve pistin 60 m üstünde seyre geçer.")
        self.kalk.clicked.connect(lambda: self.send({"cmd": "takeoff"}, "KALK"))
        self.kalk.setEnabled(False)
        self.kalk.setVisible(False)
        g.addWidget(self.kalk, 9, 0, 1, 3)
        g.setColumnStretch(1, 1)
        g.setColumnStretch(2, 1)
        g.addWidget(self.drl_to, 10, 0, 1, 3)
        g.addWidget(self.wind_lab, 11, 0)
        g.addWidget(self.wind, 11, 1, 1, 2)
        self.launch_inputs = [self.ctrl, self.turb, self.drl_to, self.wind, self.what, self.dur, self.ucak, self.mode_sil, self.mode_hil,
                              self.prep]
        self._fill_what()
        self._ctrl_changed()
        self._go_state()
        return box

    def _drl_selected(self):
        return self.ctrl.currentData() in ("ag", "pid")

    def _ctrl_changed(self, _i=0):
        drl = self._drl_selected()
        for w in (self.what_lab, self.what, self.ucak_lab, self.ucak, self.mode_lab, self.mode_sil,
                  self.mode_hil, self.prep):
            w.setVisible(not drl)
        drl_to = drl and self.drl_to.isChecked()
        self.turb_lab.setVisible(drl and not drl_to)
        self.turb.setVisible(drl and not drl_to)
        self.drl_to.setVisible(drl)
        self.wind_lab.setVisible(drl_to)
        self.wind.setVisible(drl_to)
        if drl:
            self.dur_lab.setVisible(True)
            self.dur.setVisible(True)
            self.kalk.setVisible(drl_to)
            self.what_hint.setText("Rascal, PC'de. Uçağı JSBSim uçurur, FlightGear yalnız çizer (gerekirse "
                                   "çizim modunda yeniden açılır). Kontrolcü gerçek durumu görür: sensör hatası, "
                                   "kestirim ve kart yok, arıza düğmeleri kapalı. Hedef adımlarını aşağıdan ver "
                                   "(eğitim aralığı: irtifa ±50 m, heading ±60°, hız 20–30 m/s).")
        else:
            self._what_changed(self.what.currentIndex())

    def _fill_what(self):
        self.what.clear()
        self.what.addItem(FREE, None)
        self.what.addItem(TAKEOFF, TAKEOFF_KEY)
        for p in sorted(glob.glob(os.path.join(SCN_DIR, "*.yaml"))):
            try:
                sc = scn.load(p)
            except Exception:  # bozuk dosya listeyi düşürmesin
                continue
            self.what.addItem(f"Senaryo: {sc.name}", p)

    def _what_changed(self, _i):
        path = self.what.currentData()
        free = path is None or path == TAKEOFF_KEY
        self.dur_lab.setVisible(free)
        self.dur.setVisible(free)
        self.kalk.setVisible(path == TAKEOFF_KEY)
        if path == TAKEOFF_KEY:
            self.what_hint.setText("FlightGear LTAC 03R pistinde açılır. Filtre hizalanınca KALK düğmesi açılır; "
                                   "kart kalkıp pistin 60 m üstünde seyre geçer.")
            self.what.setToolTip("")
            return
        if free:
            self.what_hint.setText("Olayları uçuşta aşağıdan sen verirsin. Kayıt data/sil, data/hil.")
            self.what.setToolTip("")
            return
        sc = scn.load(path)
        from gcs.scenarios import event_text
        self.what_hint.setText(f"{sc.duration:.0f} s · seed {sc.seed} · {len(sc.events)} olay · "
                               f"{len(sc.criteria)} kriter. Kendiliğinden biter, sonunda GEÇTİ/KALDI.")
        self.what.setToolTip("\n".join(f"{e.t:g} s  {event_text(e)}" for e in sc.events))

    def _go_state(self):
        flying = self.runner.busy or self._fresh()
        if flying:
            self.go.setText("Uçuşu bitir (kayıt yazılır)")
            self.go.setObjectName("danger")
        else:
            self.go.setText("Uçuşu başlat")
            self.go.setObjectName("primary")
        self.go.style().unpolish(self.go)
        self.go.style().polish(self.go)
        for w in self.launch_inputs:
            w.setEnabled(not flying)

    def _go_clicked(self):
        if self.runner.busy:
            self.runner.stop()
            return
        if self._fresh():            # komut satırından başlatılmış uçuş
            self.send({"cmd": "stop"}, "uçuşu bitir")
            return
        if not self.bound:
            QtWidgets.QMessageBox.warning(self, "Yayın dinlenemiyor",
                                          f"UDP {TELEM_PORT} başka bir pencerede açık; önce onu kapat.")
            return
        if self._drl_selected():
            kontrol, seviye = self.ctrl.currentData(), self.turb.currentIndex()
            kalkis = self.drl_to.isChecked()
            self.result_text = None
            self.log.clear()
            label = (f"{self.ctrl.currentText()}, pistten kalkış, yan rüzgâr {self.wind.value():g} m/s" if kalkis
                     else f"{self.ctrl.currentText()}, türbülans {rn.TURBULENCE[seviye]}")
            self.runner.start([rn.drl_step(kontrol, seviye, self.dur.value(), kalkis, self.wind.value())], label)
            self._go_state()
            return
        ucak, hil, path = self.ucak.currentText(), self.mode_hil.isChecked(), self.what.currentData()
        kontrol = "ag" if self.ctrl.currentData() == "otopilot_ag" else "pid"
        ctl_txt = ", sinir ağı" if kontrol == "ag" else ""
        steps = [rn.prep_step(ucak, hil)] if self.prep.isChecked() else []
        if path == TAKEOFF_KEY:
            steps = [rn.prep_step(ucak, hil, rn.RUNWAY)] if self.prep.isChecked() else []
            steps.append(rn.takeoff_step(ucak, hil, self.dur.value()))
            label = f"pistten kalkış, {ucak}, {'HIL' if hil else 'SIL'}"
        elif path is None:
            steps.append(rn.free_flight_step(ucak, hil, self.dur.value(), kontrol))
            label = f"serbest uçuş, {ucak}, {'HIL' if hil else 'SIL'}{ctl_txt}"
        else:
            steps.append(rn.scenario_step(ucak, hil, [os.path.splitext(os.path.basename(path))[0]], kontrol=kontrol))
            label = f"senaryo {os.path.basename(path)}, {ucak}, {'HIL' if hil else 'SIL'}{ctl_txt}"
        self.result_text = None
        self.log.clear()
        self.runner.start(steps, label)
        self._go_state()

    def _runner_line(self, line):
        if line.startswith("==") or line.startswith("$"):
            if line.startswith("=="):
                self.log_line.emit(line)
            return
        if self.runner.phase == "hazırlık" or IMPORTANT.search(line):
            self.log_line.emit(line.strip())

    def _phase(self, phase):
        self._go_state()
        if self.last is not None and self._fresh():
            return
        if phase == "hazırlık":
            self._banner("HAZIRLANIYOR · FlightGear ve QGC açılıyor, pencereler diziliyor", theme.MUTED)
        elif phase == "uçuş" and self._drl_selected():
            self._banner("HAZIRLANIYOR · FlightGear çizim modunda açılıyor, ağ yükleniyor (~1 dk)", theme.MUTED)
        elif phase == "uçuş":
            self._banner("UÇUŞ HAZIRLANIYOR · FlightGear başa dönüyor, motor çalışıyor (~40 s)", theme.MUTED)

    def _runner_done(self, code, out_dir):
        self._go_state()
        if out_dir:
            try:
                with open(os.path.join(out_dir, "sonuc.csv"), encoding="utf-8") as f:
                    rows = list(csv.DictReader(f))
                ok = sum(r["sonuc"] == "GEÇTİ" for r in rows)
                self.result_text = (f"SENARYO BİTTİ · {ok} / {len(rows)} kriter geçti · ayrıntı Kayıtlar sekmesinde",
                                    theme.OK if ok == len(rows) else theme.DANGER)
                self.log_line.emit(f"sonuç: {ok} / {len(rows)} kriter geçti ({os.path.relpath(out_dir, ROOT)})")
            except (OSError, KeyError):
                pass
            self.scenario_done.emit(out_dir)
        elif code != 0 and self.last is None:
            self._banner("Başlatılamadı · ayrıntı soldaki Olaylar'da", theme.DANGER)
        self.dirty = True

    def _idle_banner(self):
        self._banner("Hazır · soldan uçuşu seç ve başlat (ya da komut satırından başlatılan uçuş burada görünür)",
                     theme.MUTED)

    # ================= emirler =================
    def _spin(self, lo, hi, val, step, suffix):
        s = QtWidgets.QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setValue(val)
        s.setSingleStep(step)
        s.setDecimals(0 if step >= 1 else 1)
        s.setSuffix(suffix)
        return s

    def _target_box(self):
        box = section("Hedef adımı")
        g = QtWidgets.QGridLayout(box)
        rows = (("irtifa", "altitude_step", self._spin(-200, 200, 50, 10, " m")),
                ("heading", "heading_step", self._spin(-180, 180, 30, 10, " °")),
                ("hız", "airspeed_step", self._spin(-10, 10, 3, 1, " m/s")))
        for i, (name, cmd, spin) in enumerate(rows):
            b = QtWidgets.QPushButton("uygula")
            b.clicked.connect(lambda _, c=cmd, s=spin, n=name: self.send(
                {"cmd": c, "value": s.value()}, f"{n} adımı {s.value():+g}"))
            g.addWidget(QtWidgets.QLabel(name), i, 0)
            g.addWidget(spin, i, 1)
            g.addWidget(b, i, 2)
            self.cmd_buttons.append(b)
        g.setColumnStretch(1, 1)
        return box

    def _fault_box(self):
        """Dört hızlı düğme; ayrıntılı form (tüm türler, değer/eksen/süre) katlanır."""
        box = section("Arıza enjeksiyonu")
        v = QtWidgets.QVBoxLayout(box)
        grid = QtWidgets.QGridLayout()
        for i, (label, msg, tip) in enumerate(QUICK_FAULTS):
            b = QtWidgets.QPushButton(label)
            b.setToolTip(tip)
            b.clicked.connect(lambda _, m=msg, lab=label: self.send(dict(m), lab))
            grid.addWidget(b, i // 2, i % 2)
            self.cmd_buttons.append(b)
            self.fault_buttons.append(b)
        v.addLayout(grid)
        self.more = QtWidgets.QPushButton("▸ diğer arızalar ve ayar")
        self.more.setObjectName("quiet")
        self.more.setCheckable(True)
        v.addWidget(self.more)
        detail = QtWidgets.QWidget()
        g = QtWidgets.QGridLayout(detail)
        g.setContentsMargins(0, 0, 0, 0)
        self.f_type = QtWidgets.QComboBox()
        for spec in FAULTS:
            self.f_type.addItem(spec[0])
        self.f_val = QtWidgets.QDoubleSpinBox()
        self.f_axis = QtWidgets.QComboBox()
        self.f_dur = QtWidgets.QDoubleSpinBox()
        self.f_dur.setRange(0, 600)
        self.f_dur.setDecimals(0)
        self.f_dur.setSuffix(" s")
        self.f_dur.setSpecialValueText("kalıcı")
        self.f_hint = QtWidgets.QLabel()
        self.f_hint.setWordWrap(True)
        self.f_hint.setStyleSheet(f"color: {theme.MUTED};")
        b = QtWidgets.QPushButton("uygula")
        b.clicked.connect(self._send_fault)
        g.addWidget(self.f_type, 0, 0, 1, 3)
        g.addWidget(self.f_val, 1, 0)
        g.addWidget(self.f_axis, 1, 1)
        g.addWidget(self.f_dur, 1, 2)
        g.addWidget(self.f_hint, 2, 0, 1, 2)
        g.addWidget(b, 2, 2)
        self.cmd_buttons.append(b)
        self.fault_buttons.append(b)
        self.f_type.currentIndexChanged.connect(self._fault_form)
        self._fault_form(0)
        detail.setVisible(False)
        v.addWidget(detail)

        def toggle(on):
            detail.setVisible(on)
            self.more.setText(("▾" if on else "▸") + " diğer arızalar ve ayar")
        self.more.toggled.connect(toggle)
        return box

    def _fault_form(self, i):
        name, cmd, val, axes, dur, hint = FAULTS[i]
        self.f_val.setVisible(val is not None)
        if val is not None:
            lo, hi, v, suffix = val
            self.f_val.setRange(lo, hi)
            self.f_val.setValue(v)
            self.f_val.setSuffix(suffix)
            self.f_val.setDecimals(1 if hi <= 20 else 0)
        self.f_axis.setVisible(bool(axes))
        self.f_axis.clear()
        self.f_axis.addItems(axes)
        self.f_dur.setVisible(dur is not None)
        if dur is not None:
            self.f_dur.setValue(dur)
        self.f_hint.setText(hint)

    def _send_fault(self):
        name, cmd, val, axes, dur, _ = FAULTS[self.f_type.currentIndex()]
        msg, label = {"cmd": cmd}, name
        if val is not None:
            msg["value"] = self.f_val.value()
            label += f" {self.f_val.value():g}{val[3]}"
        if axes:
            msg["axis"] = self.f_axis.currentText()
            label += f" {msg['axis']}"
        if dur is not None:
            msg["duration"] = self.f_dur.value()
            label += f", {self.f_dur.value():g} s" if self.f_dur.value() else ", kalıcı"
        self.send(msg, label)

    def _enable(self, on):
        drl = bool((self.last or {}).get("kontrol"))
        for b in self.cmd_buttons:
            b.setEnabled(on and not (drl and b in self.fault_buttons))

    def _banner(self, text, bg):
        self.banner.setText(text)
        self.banner.setStyleSheet(banner_style(bg))

    def send(self, msg, label):
        self.cmd.sendto(json.dumps(msg).encode(), CMD_ADDR)
        t = self.last["t"] if self.last else 0.0
        self.log_line.emit(f"t={t:6.1f} s  emir → köprü: {label}")
        if msg["cmd"] != "stop":
            self.events.append((t, label))
            self.plots.set_events(self.events)

    # ================= alım =================
    def _fresh(self):
        return self.last is not None and not self.ended and time.monotonic() - self.last_rx < STALE_S

    def _reset(self):
        for v in self.buf.values():
            v.clear()
        self.events.clear()
        self.plots.set_events([])
        self.ended = False
        self.result_text = None
        self.log_line.emit("— yeni uçuş —")

    def receive(self):
        was = self._fresh()
        while True:
            try:
                raw = self.sock.recv(8192)
            except (BlockingIOError, ConnectionResetError, OSError):
                break
            try:
                d = json.loads(raw)
            except ValueError:
                continue
            if d.get("bitti"):
                self.ended = True
                self.dirty = self.pfd_dirty = True
                rec = d.get("toparlanma") or []
                self.log_line.emit("uçuş bitti" + (f" · kart kaybından {rec[-1]:.0f} s'de toparlandı" if rec else ""))
                continue
            if "est" not in d:      # chain_demo yayını
                continue
            if self.buf["t"] and d["t"] < self.buf["t"][-1]:
                self._reset()
            self.ended = False
            self._ingest(d)
            self.last_rx = time.monotonic()
            self.dirty = self.pfd_dirty = True
        fresh = self._fresh()
        self._enable(fresh)
        self.kalk.setEnabled(fresh and bool((self.last or {}).get("kalkis_bekliyor")))
        if fresh != was:
            self._go_state()
            self.pfd_dirty = True

    def _ingest(self, d):
        prev = self.last
        b = self.buf
        est = d["est"]
        vals = {"t": d["t"], "alt": d["alt"][0], "est_alt": est[3], "tgt_alt": d["tgt"][0],
                "hdg": d["hdg"], "est_hdg": est[2], "tgt_hdg": d["tgt"][1],
                "roll": d["roll"], "est_roll": est[0], "roll_cmd": d["roll_cmd"],
                "pitch": d["pitch"], "est_pitch": est[1],
                "ias": d["ias"][0], "est_ias": est[4], "tgt_spd": d["tgt"][2],
                "ail": d["ctl"][0], "ele": d["ctl"][1], "thr": d["ctl"][3],
                "link": d["link"], "engaged": float(d["engaged"]), "fault": d.get("fault", 0)}
        for k, v in vals.items():
            b[k].append(np.nan if v is None else v)
        if prev is not None:
            pf, nf = prev.get("fault", 0), d.get("fault", 0)
            for bit, name in FAULT_NAMES.items():
                if nf & bit and not pf & bit:
                    self.log_line.emit(f"t={d['t']:6.1f} s  arıza başladı: {name}")
                elif pf & bit and not nf & bit:
                    self.log_line.emit(f"t={d['t']:6.1f} s  arıza bitti: {name}")
            ph, pph = d.get("to_phase", 0), prev.get("to_phase", 0)
            if ph != pph and ph:
                self.log_line.emit(f"t={d['t']:6.1f} s  kalkış: {TO_PHASE_NAMES[ph]} "
                                   f"(hava hızı {d['ias'][0]:.1f} m/s)")
            if d.get("kalkis_bekliyor") and not prev.get("kalkis_bekliyor"):
                self.log_line.emit(f"t={d['t']:6.1f} s  uçak pistte hizalandı: KALK bekleniyor")
            if d["engaged"] and not prev["engaged"]:
                self.log_line.emit(f"t={d['t']:6.1f} s  otopilot devrede")
            if d["link"] != prev["link"] and d["engaged"]:
                self.log_line.emit(f"t={d['t']:6.1f} s  bağlantı: "
                                   f"{ {0: 'KART KOPUK', 1: 'tamam', 2: 'kart geri geldi, hizalama'}[d['link']] }")
        else:
            src = "PC (DRL tezgâhı)" if d.get("kontrol") else ("HIL" if d["hil"] else "SIL")
            self.log_line.emit(f"telemetri geldi: {src}, {d.get('ucak', '?')}, senaryo {d.get('sc', '?')}")
            self.pfd_est.title = ("Kontrolcünün gördüğü · gerçek durum" if d.get("kontrol")
                                  else "Kartın gördüğü · kestirim")
            self.pfd_true.title = "Gerçek · JSBSim (FG çiziyor)" if d.get("kontrol") else "Gerçek · FlightGear"
        self.last = d

    # ================= çizim =================
    def draw_pfd(self):
        if not self.pfd_dirty:
            return
        self.pfd_dirty = False
        d = self.last
        if d is None:
            self.pfd_est.set_state(None)
            self.pfd_true.set_state(None)
            return
        est = d["est"]
        on = d["engaged"]
        tg = d["tgt"]
        tgt = {"tgt_alt": tg[0], "tgt_hdg": tg[1], "tgt_spd": tg[2]} if on else {}
        s_est = dict(roll=est[0], pitch=est[1], hdg=est[2], alt=est[3], ias=est[4], **tgt)
        s_true = dict(roll=d["roll"], pitch=d["pitch"], hdg=d["hdg"], alt=d["alt"][0], ias=d["ias"][0], **tgt)
        if any(v is None for v in s_est.values()):
            s_est = None
        flag_e = flag_t = None
        if self.ended:
            flag_e = flag_t = ("UÇUŞ BİTTİ", DIM)
        elif not self._fresh():
            flag_e = flag_t = ("VERİ GELMİYOR", ALERT)
        elif d["hil"] and d["link"] == LINK_DOWN and on:
            flag_e = ("KART YOK", ALERT)
        elif d["link"] == LINK_ALIGN and on:
            flag_e = ("HİZALAMA", WARN)
        elif not on:
            flag_e = ("OTOPİLOT KAPALI", WARN)
        f = d.get("fault", 0)
        note = ("ARIZA: " + ", ".join(fault_names(f))) if f else ""
        self.pfd_est.set_state(s_est, flag_e, note)
        self.pfd_true.set_state(s_true, flag_t)

    def draw(self):
        if not self.dirty or not self.buf["t"]:
            return
        self.dirty = False
        data = finish({k: np.asarray(v, dtype=float) for k, v in self.buf.items()})
        self.plots.set_data(data)
        t_end = data["t"][-1]
        win = (None, 60.0, 20.0)[self.window.currentIndex()]
        a = 0.0 if win is None else max(0.0, t_end - win)
        sure = (self.last or {}).get("sure") or 0
        b = max(t_end * 1.02, 1.0) if win is not None or not sure else max(sure, t_end)
        self.plots.set_xrange(a, b)
        self._update_text()

    def _update_text(self):
        d = self.last
        hil = d["hil"]
        if self.ended:
            if self.result_text:
                self._banner(*self.result_text)
            else:
                self._banner("UÇUŞ BİTTİ · kayıt Kayıtlar sekmesinde", theme.ACCENT)
        elif d["link"] == LINK_DOWN and d["engaged"]:
            self._banner("KART KOPUK · kumanda test tezgâhında", theme.DANGER)
        elif d["link"] == LINK_ALIGN and d["engaged"]:
            self._banner("KART GERİ GELDİ · filtre havada hizalanıyor", theme.WARN)
        elif d.get("kalkis_bekliyor"):
            self._banner("PİSTTE · KALK emri bekleniyor" if d.get("kontrol")
                         else "PİSTTE · filtre hizalandı, KALK emri bekleniyor", theme.WARN)
        elif d.get("to_phase") in (1, 2, 3, 4) and d.get("kontrol"):
            who = ("DRL kalkış ağı (kart mantığı + öğrenilmiş düzeltme)" if d["kontrol"] == "ag"
                   else "kartın kalkış mantığı (DRL tezgâhında)")
            self._banner(f"KALKIŞ · {TO_PHASE_NAMES[d['to_phase']]} · {who} uçağı pistten kaldırıyor", theme.OK)
        elif d.get("to_phase") in (1, 2, 3, 4):
            self._banner(f"KALKIŞ · {TO_PHASE_NAMES[d['to_phase']]} · kart uçağı pistten kaldırıyor"
                         + (" (HIL)" if hil else " (SIL)"), theme.OK if hil else theme.ACCENT)
        elif d.get("to_phase") == 6 and d.get("kontrol"):
            self._banner("KALKIŞ BAŞARISIZ · ayrıntı soldaki Olaylar'da", theme.DANGER)
        elif d.get("to_phase") == 6:
            self._banner("KALKIŞ İPTAL · yön kaçtı, gaz kesildi", theme.DANGER)
        elif not d["engaged"]:
            self._banner("HİZALAMA · filtre başlıyor, otopilot kapalı", theme.MUTED)
        elif d.get("kontrol") == "ag":
            self._banner(f"DRL AĞI UÇURUYOR · öğrenmiş sinir ağı, PC'de · türbülans {d.get('turbulans', '?')}",
                         theme.OK)
        elif d.get("kontrol") == "pid":
            self._banner(f"KASKAD PID · DRL ile aynı tezgâh (kıyas için) · türbülans {d.get('turbulans', '?')}",
                         theme.ACCENT)
        elif hil:
            self._banner("OTOPİLOT DEVREDE · uçağı STM32F411 kartı uçuruyor (HIL)", theme.OK)
        else:
            self._banner("OTOPİLOT DEVREDE · aynı C kodu PC'de (SIL)", theme.ACCENT)
        if d.get("fault") and not self.ended:
            self.banner.setText(self.banner.text() + "   ·   ARIZA: " + ", ".join(fault_names(d["fault"])))
        sure = d.get("sure") or 0
        parts = ["PC" if d.get("kontrol") else ("HIL" if hil else "SIL"), str(d.get("ucak", "?")),
                 f"senaryo {d.get('sc', '?')}",
                 f"t {d['t']:.0f} / {sure:.0f} s" if sure else f"t {d['t']:.0f} s"]
        if hil:
            parts.append(f"gidiş-dönüş {finite(d['rtt'], '{:.2f}')} ms · kart {finite(d['comp'], '{:.0f}')} µs · "
                         f"zaman aşımı {d['lost']}")
        if not d.get("kontrol"):
            parts.append(f"FG donması {d['fg_frozen'] * 0.01:.1f} s")
        self.status.setText("   ·   ".join(parts))
