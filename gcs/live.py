"""
Canlı sekme: köprünün localhost UDP 5600 yayınını dinler, uçuşu çizer, köprüye
emir yollar (UDP 5602: hedef adımı, arıza enjeksiyonu, uçuşu bitir).

Karar 9: yer istasyonu kartın seri portuna dokunmaz. Yalnız köprünün yayınını
dinler; emirler de köprüye gider, köprü onları senaryoya olay olarak ekler
(kayıt başlığına düşer, replay ve değerlendirme görür). Arıza köprünün sensör
modelinde bindirilir (Karar 2), kart habersizdir.
"""
import json
import socket
import time

import numpy as np
from PyQt6 import QtCore, QtWidgets

from gcs.common import (CMD_ADDR, LINK_ALIGN, LINK_DOWN, TELEM_PORT, FlightPlots, banner_style, finish, finite,
                        mono_font, section)

from bridge.scenario import FAULT_NAMES, fault_names  # noqa: E402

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

KEYS = ("t", "alt", "est_alt", "tgt_alt", "hdg", "est_hdg", "tgt_hdg", "roll", "est_roll", "roll_cmd",
        "pitch", "est_pitch", "ias", "est_ias", "tgt_spd", "ail", "ele", "thr", "link", "engaged", "fault")
STALE_S = 1.0


class LiveTab(QtWidgets.QWidget):
    log_line = QtCore.pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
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
        self.events = []     # (t, etiket) — emir ve arıza değişimleri

        # --- yerleşim ---
        lay = QtWidgets.QHBoxLayout(self)
        left = QtWidgets.QVBoxLayout()
        self.banner = QtWidgets.QLabel()
        self.banner.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        left.addWidget(self.banner)
        self.status = QtWidgets.QLabel()
        self.status.setFont(mono_font(9))
        self.status.setAlignment(QtCore.Qt.AlignmentFlag.AlignCenter)
        left.addWidget(self.status)
        self.plots = FlightPlots(interactive=False)
        left.addWidget(self.plots, 1)
        lay.addLayout(left, 1)

        side = QtWidgets.QVBoxLayout()
        self.cmd_buttons = []
        side.addWidget(self._info_box())
        side.addWidget(self._target_box())
        side.addWidget(self._fault_box())
        stop = QtWidgets.QPushButton("Uçuşu bitir (kayıt yazılır)")
        stop.setStyleSheet("background: #c62828; color: white; font-weight: bold; padding: 6px;")
        stop.clicked.connect(lambda: self.send({"cmd": "stop"}, "uçuşu bitir"))
        self.cmd_buttons.append(stop)
        side.addWidget(stop)
        view = section("Görünüm")
        vl = QtWidgets.QHBoxLayout(view)
        self.window = QtWidgets.QComboBox()
        self.window.addItems(["tüm uçuş", "son 60 s", "son 20 s"])
        self.window.currentIndexChanged.connect(lambda: setattr(self, "dirty", True))
        vl.addWidget(QtWidgets.QLabel("zaman penceresi"))
        vl.addWidget(self.window)
        side.addWidget(view)
        self.log = QtWidgets.QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setFont(mono_font(8))
        self.log.setMaximumBlockCount(500)
        side.addWidget(QtWidgets.QLabel("Olaylar"))
        side.addWidget(self.log, 1)
        sidew = QtWidgets.QWidget()
        sidew.setLayout(side)
        sidew.setFixedWidth(350)
        lay.addWidget(sidew)
        self.log_line.connect(self.log.appendPlainText)

        if self.bound:
            self._banner("telemetri bekleniyor — uçuşu Senaryolar sekmesinden ya da komut satırından başlat",
                         "#6b6b66")
        else:
            self._banner(f"UDP {TELEM_PORT} başka bir pencerede açık (demo_view / live_view?) — onu kapatıp "
                         f"yer istasyonunu yeniden aç", "#c62828")
        self._enable(False)

        self.rx = QtCore.QTimer(self)
        self.rx.timeout.connect(self.receive)
        self.rx.start(20)
        self.draw_t = QtCore.QTimer(self)
        self.draw_t.timeout.connect(self.draw)
        self.draw_t.start(100)

    # --- yan panel ---
    def _info_box(self):
        box = section("Uçuş")
        g = QtWidgets.QFormLayout(box)
        self.info = {}
        for key, name in (("mod", "mod"), ("ucak", "uçak"), ("sc", "senaryo"), ("t", "zaman"),
                          ("ap", "otopilot"), ("fault", "arıza"), ("card", "kart"), ("fg", "FG donması")):
            lab = QtWidgets.QLabel("—")
            lab.setFont(mono_font(9))
            g.addRow(name, lab)
            self.info[key] = lab
        return box

    def _spin(self, lo, hi, val, step, suffix):
        s = QtWidgets.QDoubleSpinBox()
        s.setRange(lo, hi)
        s.setValue(val)
        s.setSingleStep(step)
        s.setDecimals(0 if step >= 1 else 1)
        s.setSuffix(suffix)
        return s

    def _target_box(self):
        box = section("Hedef adımı (otopilota)")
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
        return box

    def _fault_box(self):
        """Tek satır: tür seç, değer/eksen ve süre ver, uygula. Alanlar türe göre görünür."""
        box = section("Arıza enjeksiyonu")
        g = QtWidgets.QGridLayout(box)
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
        self.f_hint.setStyleSheet("color: #6b6b66;")
        b = QtWidgets.QPushButton("uygula")
        b.setStyleSheet("font-weight: bold;")
        b.clicked.connect(self._send_fault)
        g.addWidget(self.f_type, 0, 0, 1, 3)
        g.addWidget(self.f_val, 1, 0)
        g.addWidget(self.f_axis, 1, 1)
        g.addWidget(self.f_dur, 1, 2)
        g.addWidget(self.f_hint, 2, 0, 1, 2)
        g.addWidget(b, 2, 2)
        self.cmd_buttons.append(b)
        self.f_type.currentIndexChanged.connect(self._fault_form)
        self._fault_form(0)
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
        for b in self.cmd_buttons:
            b.setEnabled(on)

    def _banner(self, text, bg):
        self.banner.setText(text)
        self.banner.setWordWrap(True)
        self.banner.setStyleSheet(banner_style(bg))

    # --- emir ---
    def send(self, msg, label):
        self.cmd.sendto(json.dumps(msg).encode(), CMD_ADDR)
        t = self.last["t"] if self.last else 0.0
        self.log_line.emit(f"t={t:6.1f} s  emir → köprü: {label}")
        if msg["cmd"] != "stop":
            self.events.append((t, label))
            self.plots.set_events(self.events)

    # --- alım ---
    def _reset(self):
        for v in self.buf.values():
            v.clear()
        self.events.clear()
        self.plots.set_events([])
        self.ended = False
        self.log_line.emit("— yeni uçuş —")

    def receive(self):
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
                self.dirty = True
                rec = d.get("toparlanma") or []
                self.log_line.emit("uçuş bitti" + (f" — kart kaybından {rec[-1]:.0f} s'de toparlandı" if rec else ""))
                continue
            if "est" not in d:      # chain_demo yayını
                continue
            if self.buf["t"] and d["t"] < self.buf["t"][-1]:
                self._reset()
            if self.ended:
                self.ended = False
            self._ingest(d)
            self.last_rx = time.monotonic()
            self.dirty = True
        fresh = self.last is not None and not self.ended and time.monotonic() - self.last_rx < STALE_S
        self._enable(fresh)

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
            if d["engaged"] and not prev["engaged"]:
                self.log_line.emit(f"t={d['t']:6.1f} s  otopilot devrede")
            if d["link"] != prev["link"] and d["engaged"]:
                self.log_line.emit(f"t={d['t']:6.1f} s  bağlantı: "
                                   f"{ {0: 'KART KOPUK', 1: 'tamam', 2: 'kart geri geldi, hizalama'}[d['link']] }")
        else:
            self.log_line.emit(f"telemetri geldi: {'HIL' if d['hil'] else 'SIL'}, {d.get('ucak', '?')}, "
                               f"senaryo {d.get('sc', '?')}")
        self.last = d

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
        self._update_text(data)

    def _update_text(self, data):
        d = self.last
        hil = d["hil"]
        if self.ended:
            self._banner("UÇUŞ BİTTİ — kayıt Kayıtlar sekmesinde", "#1c5cab")
        elif d["link"] == LINK_DOWN and d["engaged"]:
            self._banner("KART KOPUK — kumanda test tezgâhında", "#c62828")
        elif d["link"] == LINK_ALIGN and d["engaged"]:
            self._banner("KART GERİ GELDİ — filtre havada hizalanıyor", "#b26a00")
        elif not d["engaged"]:
            self._banner("HİZALAMA — filtre başlıyor, otopilot kapalı", "#6b6b66")
        elif hil:
            self._banner("OTOPİLOT DEVREDE — uçağı STM32F411 kartı uçuruyor (HIL)", "#0f7a4f")
        else:
            self._banner("OTOPİLOT DEVREDE — aynı C kodu PC'de (SIL)", "#1c5cab")
        if d.get("fault"):
            self.banner.setText(self.banner.text() + "   ·   ARIZA: " + ", ".join(fault_names(d["fault"])))

        i = self.info
        i["mod"].setText("HIL (kart)" if hil else "SIL (PC)")
        i["ucak"].setText(str(d.get("ucak", "?")))
        i["sc"].setText(str(d.get("sc", "?")))
        sure = d.get("sure") or 0
        i["t"].setText(f"{d['t']:.1f} / {sure:.0f} s" if sure else f"{d['t']:.1f} s")
        i["ap"].setText("devrede" if d["engaged"] else "kapalı")
        f = d.get("fault", 0)
        i["fault"].setText(", ".join(fault_names(f)) or "yok")
        i["fault"].setStyleSheet("color: #7a3fb8; font-weight: bold;" if f else "")
        if hil:
            i["card"].setText(f"RTT {finite(d['rtt'], '{:.2f}')} ms · {finite(d['comp'], '{:.0f}')} µs\n"
                              f"zaman aşımı {d['lost']}")
        else:
            i["card"].setText("— (SIL)")
        i["fg"].setText(f"{d['fg_frozen'] * 0.01:.1f} s · atlanan {d['skipped']}")
        e = data
        self.status.setText(
            f"irtifa {finite(e['alt'][-1])} m (hedef {finite(e['tgt_alt'][-1])})   "
            f"heading {finite(d['hdg'] % 360, '{:.0f}')}° (hedef {finite(d['tgt'][1] % 360, '{:.0f}')}°)   "
            f"hız {finite(e['ias'][-1])} m/s   yatış {finite(d['roll'], '{:+.1f}')}°   seed {d['seed']}")
