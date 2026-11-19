"""
Gimbal paneli — servoları elle konumlama ve yarı otomatik kalibrasyon
(gimbal ön denemesi, B aşaması, 2026-11-19).

Kartta IMU deneme firmware'i olmalı (servo emirleri onda):
    cd firmware && pio run -e blackpill_f411ce_imu -t upload

Bağlantı: alt servo (roll) sinyali A6, üst servo (pitch) A7; servoların
+ ucu pil yatağına, GND'leri hem pile hem karta (ortak GND).

Kalibrasyon neyi bulur:
  Sensör platforma yamuk (hatta yan yatık) takılı olabilir. İvmeölçer dururken
  yalnız yerçekimini görür; bu vektörün sensör eksenlerindeki yönünden üç şey
  çıkarılır:
    1) "Bu duruş yatay": platform yatayken yerçekiminin sensördeki yönü
       -> platformun "aşağı" ekseni (z).
    2) Roll servosu ±Δ µs oynatılır: yerçekimi vektörü sensörde bir eksen
       etrafında döner; o eksen platformun roll eksenidir (x). Dönen açı / 2Δ
       -> µs başına derece.
    3) Pitch servosu ±Δ: aynı şekilde pitch ekseni; x'e dikliğinden sapma
       gimbalin/montajın eğriliğini gösterir.
  Sonuç: sensör -> platform dönüşüm matrisi, iki servonun orta noktası, yönü
  ve µs/derece ölçeği. bridge/gimbal/kalibrasyon.yaml'a yazılır.

  "x" (ön) yönü roll servosunun darbesi artınca pozitif roll olacak şekilde
  tanımlanır; fiziksel olarak hangi tarafın "ön" sayıldığı bu yüzden servo
  yönüne bağlı. Sonra tek işaretle çevrilebilir.

Kullanım:
  python gimbal_panel.py
"""
import math
import os
import sys
import time
from collections import deque
from datetime import datetime

import numpy as np
import serial
import serial.tools.list_ports
import yaml
from PyQt6 import QtCore, QtWidgets
import pyqtgraph as pg

VID, PID = 0x0483, 0x5740
ACCEL_LSB_PER_G = 16384.0
GYRO_FS_CMD = b"2"                     # ±1000 °/s: SG90 ~600 °/s döner, 250'de doyardı
GYRO_LSB = 32.8
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
CAL_PATH = os.path.join(REPO, "bridge", "gimbal", "kalibrasyon.yaml")
LOG_DIR = os.path.join(REPO, "data", "gimbal")      # her ölçümün ham kaydı
AVG_N = 50                             # 0,5 s ortalama (100 Hz)
SETTLE_S = 1.5                         # servo gidip titreşimi sönsün
PLOT_S = 10.0


def find_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == VID and p.pid == PID:
            return p.device
    return None


def unit(v):
    v = np.asarray(v, dtype=float)
    return v / np.linalg.norm(v)


def angle_deg(a, b):
    return math.degrees(math.atan2(np.linalg.norm(np.cross(a, b)), float(np.dot(a, b))))


def platform_angles(R, a):
    """Sensörün ivme okuması (özgül kuvvet) -> platform roll/pitch, derece.
    Platform ekseni gövde gibi: x ön, y sağ, z aşağı. Dururken f = -g, yani
    yatayda f = [0, 0, -1] g."""
    f = R @ unit(a)
    roll = math.degrees(math.atan2(-f[1], -f[2]))
    pitch = math.degrees(math.atan2(f[0], math.hypot(f[1], f[2])))
    return roll, pitch


def compute_calibration(u0, r_plus, r_minus, p_plus, p_minus, delta_us):
    """Tüm girdiler ivmeölçer ortalaması (sensör ekseni). Bkz. modül başı."""
    u0, r_plus, r_minus, p_plus, p_minus = (unit(v) for v in (u0, r_plus, r_minus, p_plus, p_minus))
    z = -u0
    # Platform +α döndüğünde sensör yerçekimini -α döner: (+) -> (-) arası
    # sensörde +2α'lık dönüş, ekseni cross(+, -) yönünde.
    n_r = unit(np.cross(r_plus, r_minus))
    x = unit(n_r - np.dot(n_r, z) * z)
    y = np.cross(z, x)
    R = np.vstack([x, y, z])

    n_p = unit(np.cross(p_plus, p_minus))
    pitch_dir = 1 if np.dot(n_p, y) >= 0 else -1
    ang_r = angle_deg(r_plus, r_minus)
    ang_p = angle_deg(p_plus, p_minus)
    return {
        "R": R,
        "roll": {"us_per_deg": 2 * delta_us / ang_r, "dir": 1,
                 "plus_deg": angle_deg(u0, r_plus), "minus_deg": angle_deg(u0, r_minus)},
        "pitch": {"us_per_deg": 2 * delta_us / ang_p, "dir": pitch_dir,
                  "plus_deg": angle_deg(u0, p_plus), "minus_deg": angle_deg(u0, p_minus)},
        # Eksen dikliği: pitch ekseni platformun y'sinden ne kadar sapık
        "pitch_axis_err_deg": angle_deg(pitch_dir * n_p, y),
        # Roll ekseninin yataydan sapması (montaj/gimbal eğriliği)
        "roll_axis_tilt_deg": 90.0 - angle_deg(n_r, z),
        # Ara sonuç: her pozda platform açıları (çapraz bağlantı kontrolü)
        "check": {k: platform_angles(R, v) for k, v in
                  (("roll+", r_plus), ("roll-", r_minus), ("pitch+", p_plus), ("pitch-", p_minus))},
    }


class Panel(QtWidgets.QWidget):
    def __init__(self, ser):
        super().__init__()
        self.ser = ser
        self.rx = b""
        self.acc = deque(maxlen=AVG_N)
        self.t0 = time.time()
        self.hist_t = deque()
        self.hist_r = deque()
        self.hist_p = deque()
        self.status = "-"
        self.servo_ack = "-"
        self.enabled = False
        self.pending = False
        self.R = None
        self.cal = None
        self.u0 = None
        self.seq = []          # otomatik ölçüm adımları
        self.seq_res = {}
        self.seq_t = 0.0
        self.n_samples = 0

        self.setWindowTitle("Gimbal paneli")
        lay = QtWidgets.QVBoxLayout(self)

        self.lbl_status = QtWidgets.QLabel()
        lay.addWidget(self.lbl_status)

        # --- servolar ---
        grp = QtWidgets.QGroupBox("Servolar (darbe genişliği, µs)")
        g = QtWidgets.QGridLayout(grp)
        self.sliders, self.spins, self.active = [], [], []
        for row, name in enumerate(["Alt servo — roll (A6)", "Üst servo — pitch (A7)"]):
            g.addWidget(QtWidgets.QLabel(name), row, 0)
            sl = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
            sp = QtWidgets.QSpinBox()
            for w in (sl, sp):
                w.setRange(1000, 2000)
                w.setValue(1500)
            sl.valueChanged.connect(sp.setValue)
            sp.valueChanged.connect(sl.setValue)
            sp.valueChanged.connect(self.on_change)
            g.addWidget(sl, row, 1)
            g.addWidget(sp, row, 2)
            for col, d in enumerate((-10, -1, 1, 10)):
                b = QtWidgets.QPushButton(f"{d:+d}")
                b.setFixedWidth(40)
                b.clicked.connect(lambda _, s=sp, d=d: s.setValue(s.value() + d))
                g.addWidget(b, row, 3 + col)
            chk = QtWidgets.QCheckBox("aktif")
            chk.setChecked(True)
            chk.setToolTip("İşaretsizse bu servoya sinyal gitmez (gevşek kalır)")
            chk.toggled.connect(self.on_change)
            g.addWidget(chk, row, 7)
            self.sliders.append(sl)
            self.spins.append(sp)
            self.active.append(chk)

        h = QtWidgets.QHBoxLayout()
        self.btn_on = QtWidgets.QPushButton("Servoları aç")
        self.btn_on.clicked.connect(self.enable)
        btn_off = QtWidgets.QPushButton("Bırak (sinyali kes)")
        btn_off.clicked.connect(self.disable)
        btn_mid = QtWidgets.QPushButton("Kayıtlı ortaya git")
        btn_mid.clicked.connect(self.goto_center)
        self.chk_wide = QtWidgets.QCheckBox("Geniş aralık 600–2400 (uçlara dikkat)")
        self.chk_wide.toggled.connect(self.set_range)
        for w in (self.btn_on, btn_off, btn_mid, self.chk_wide):
            h.addWidget(w)
        g.addLayout(h, 2, 0, 1, 8)
        lay.addWidget(grp)

        # --- okuma ---
        self.lbl_read = QtWidgets.QLabel()
        self.lbl_read.setStyleSheet("font-family: Consolas, monospace; font-size: 13px;")
        lay.addWidget(self.lbl_read)

        self.plot = pg.PlotWidget()
        self.plot.setLabel("left", "derece")
        self.plot.setLabel("bottom", "s")
        self.plot.addLegend()
        self.plot.showGrid(x=True, y=True, alpha=0.3)
        self.c_r = self.plot.plot(pen=pg.mkPen("#e5534b", width=2), name="roll")
        self.c_p = self.plot.plot(pen=pg.mkPen("#4a90d9", width=2), name="pitch")
        self.plot.setMinimumHeight(220)
        lay.addWidget(self.plot)

        # --- kalibrasyon ---
        grp = QtWidgets.QGroupBox("Kalibrasyon")
        v = QtWidgets.QVBoxLayout(grp)
        v.addWidget(QtWidgets.QLabel(
            "1) Servoları açıp platformu gözle (ya da telefonun su terazisiyle) yatay getir, "
            "kıpırdatma, 'Bu duruş yatay'a bas.\n"
            "2) 'Eksenleri ölç': her servo orta ±Δ gidip gelir (~12 s). Gimbale dokunma."))
        h = QtWidgets.QHBoxLayout()
        b1 = QtWidgets.QPushButton("1) Bu duruş yatay")
        b1.clicked.connect(self.capture_level)
        h.addWidget(b1)
        h.addWidget(QtWidgets.QLabel("Δ (µs):"))
        self.sp_delta = QtWidgets.QSpinBox()
        self.sp_delta.setRange(50, 400)
        self.sp_delta.setValue(150)
        h.addWidget(self.sp_delta)
        self.b2 = QtWidgets.QPushButton("2) Eksenleri ölç")
        self.b2.clicked.connect(self.start_sequence)
        h.addWidget(self.b2)
        self.b_save = QtWidgets.QPushButton("Kaydet")
        self.b_save.clicked.connect(self.save)
        self.b_save.setEnabled(False)
        h.addWidget(self.b_save)
        v.addLayout(h)
        self.lbl_cal = QtWidgets.QLabel()
        self.lbl_cal.setStyleSheet("font-family: Consolas, monospace;")
        self.lbl_cal.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
        v.addWidget(self.lbl_cal)
        lay.addWidget(grp)

        self.load()
        self.ser.write(GYRO_FS_CMD)

        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(10)
        self.ui_timer = QtCore.QTimer(self)
        self.ui_timer.timeout.connect(self.refresh)
        self.ui_timer.start(100)

    # ---------- servo ----------
    def pulses(self):
        return self.spins[0].value(), self.spins[1].value()

    def set_pulses(self, a, b):
        self.spins[0].setValue(int(round(a)))
        self.spins[1].setValue(int(round(b)))

    def set_range(self, wide):
        lo, hi = (600, 2400) if wide else (1000, 2000)
        for w in self.sliders + self.spins:
            w.setRange(lo, hi)

    def on_change(self, _=None):
        if self.enabled:
            self.pending = True

    def enable(self):
        self.enabled = True
        self.pending = True

    def disable(self):
        self.enabled = False
        self.seq = []
        self.ser.write(b"X")

    def goto_center(self):
        if self.cal:
            self.set_pulses(self.cal["roll"]["center_us"], self.cal["pitch"]["center_us"])
        else:
            self.set_pulses(1500, 1500)

    # ---------- seri ----------
    def tick(self):
        if self.pending:
            a, b = self.pulses()
            a = a if self.active[0].isChecked() else 0   # 0 = sinyal yok, servo gevşek
            b = b if self.active[1].isChecked() else 0
            self.ser.write(f"P{a} {b}\n".encode())
            self.pending = False
        try:
            data = self.ser.read(self.ser.in_waiting or 1)
        except serial.SerialException as e:
            self.status = f"BAĞLANTI KOPTU: {e}"
            self.timer.stop()
            return
        self.rx += data
        *lines, self.rx = self.rx.split(b"\n")
        for raw in lines:
            line = raw.decode("ascii", "replace").strip()
            if line.startswith("# servo"):
                self.servo_ack = line[2:]
            elif line.startswith("# sayac"):
                pass          # durum satırının ikinci yarısı; ekranı ezmesin
            elif line.startswith("#"):
                self.status = line[2:]
            else:
                parts = line.split(",")
                if len(parts) != 8:
                    continue
                try:
                    v = [int(x) for x in parts]
                except ValueError:
                    continue
                a = np.array(v[1:4], dtype=float) / ACCEL_LSB_PER_G
                self.acc.append(a)
                self.n_samples += 1
                self.gyro = np.array(v[5:8], dtype=float) / GYRO_LSB
                if self.R is not None:
                    r, p = platform_angles(self.R, a)
                    t = time.time() - self.t0
                    self.hist_t.append(t)
                    self.hist_r.append(r)
                    self.hist_p.append(p)
                    while self.hist_t and self.hist_t[0] < t - PLOT_S:
                        self.hist_t.popleft()
                        self.hist_r.popleft()
                        self.hist_p.popleft()
        self.step_sequence()

    def mean_acc(self):
        return np.mean(np.array(self.acc), axis=0) if len(self.acc) >= AVG_N // 2 else None

    # ---------- kalibrasyon ----------
    def capture_level(self):
        m = self.mean_acc()
        if m is None:
            return
        self.u0 = m
        self.level_pulses = self.pulses()
        self.lbl_cal.setText(f"Yatay kaydedildi: darbe {self.level_pulses}, "
                             f"g sensörde [{m[0]:+.3f} {m[1]:+.3f} {m[2]:+.3f}]. Şimdi 2) ölç.")

    def start_sequence(self):
        if self.u0 is None:
            self.lbl_cal.setText("Önce 1) Bu duruş yatay.")
            return
        for c in self.active:     # kalibrasyon iki servoyu da kullanır
            c.setChecked(True)
        if not self.enabled:
            self.enable()
        cr, cp = self.level_pulses
        d = self.sp_delta.value()
        self.seq_delta = d
        self.seq = [("roll+", cr + d, cp), ("roll-", cr - d, cp), (None, cr, cp),
                    ("pitch+", cr, cp + d), ("pitch-", cr, cp - d), (None, cr, cp)]
        self.seq_res = {}
        self.set_range(True)
        self.chk_wide.setChecked(True)
        self.seq_begin_step()
        self.b2.setEnabled(False)

    def seq_begin_step(self):
        name, a, b = self.seq[0]
        self.set_pulses(a, b)
        self.seq_t = time.time()
        self.acc.clear()
        self.lbl_cal.setText(f"Ölçülüyor: {name or 'ortaya dönüş'} ...")

    def step_sequence(self):
        if not self.seq:
            return
        if time.time() - self.seq_t < SETTLE_S:
            self.acc.clear()   # gidiş sırasında örnek toplama
            return
        if len(self.acc) < AVG_N:
            return
        name = self.seq[0][0]
        if name:
            self.seq_res[name] = self.mean_acc()
        self.seq.pop(0)
        if self.seq:
            self.seq_begin_step()
        else:
            self.finish_sequence()

    def finish_sequence(self):
        self.b2.setEnabled(True)
        r = self.seq_res
        c = compute_calibration(self.u0, r["roll+"], r["roll-"], r["pitch+"], r["pitch-"], self.seq_delta)
        cr, cp = self.level_pulses
        self.cal = {
            "tarih": datetime.now().isoformat(timespec="seconds"),
            "delta_us": int(self.seq_delta),
            "R_sensor_to_platform": c["R"].round(6).tolist(),
            "roll": {"center_us": int(cr), "dir": c["roll"]["dir"],
                     "us_per_deg": round(c["roll"]["us_per_deg"], 3)},
            "pitch": {"center_us": int(cp), "dir": c["pitch"]["dir"],
                      "us_per_deg": round(c["pitch"]["us_per_deg"], 3)},
            "kontrol": {
                "roll_ekseni_yataydan_sapma_deg": round(c["roll_axis_tilt_deg"], 2),
                "pitch_ekseni_diklik_hatasi_deg": round(c["pitch_axis_err_deg"], 2),
                "roll_plus_minus_deg": [round(c["roll"]["plus_deg"], 2), round(c["roll"]["minus_deg"], 2)],
                "pitch_plus_minus_deg": [round(c["pitch"]["plus_deg"], 2), round(c["pitch"]["minus_deg"], 2)],
                "pozlarda_platform_roll_pitch_deg": {k: [round(x, 2) for x in v] for k, v in c["check"].items()},
            },
            "ham": {k: np.round(v, 5).tolist() for k, v in [("yatay", self.u0)] + list(r.items())},
        }
        self.R = c["R"]
        self.b_save.setEnabled(True)
        self.show_cal()
        # Her ölçüm, kaydedilsin ya da kaydedilmesin, data/gimbal/ altına ham
        # hâliyle yazılır (tekrarlanabilirlik raporu buradan hesaplanır).
        os.makedirs(LOG_DIR, exist_ok=True)
        path = os.path.join(LOG_DIR, f"kal_{datetime.now():%Y%m%d_%H%M%S}.yaml")
        with open(path, "w", encoding="utf-8") as f:
            yaml.safe_dump(self.cal, f, allow_unicode=True, sort_keys=False)
        self.lbl_cal.setText(self.lbl_cal.text() + f"\nÖlçüm kaydı: {path}")

    def show_cal(self):
        c = self.cal
        k = c["kontrol"]
        chk = "  ".join(f"{n}: r {v[0]:+.1f} p {v[1]:+.1f}" for n, v in k["pozlarda_platform_roll_pitch_deg"].items())
        self.lbl_cal.setText(
            f"roll : orta {c['roll']['center_us']} µs, {c['roll']['us_per_deg']:.2f} µs/°, yön {c['roll']['dir']:+d}, "
            f"+Δ/−Δ {k['roll_plus_minus_deg'][0]:.1f}° / {k['roll_plus_minus_deg'][1]:.1f}°\n"
            f"pitch: orta {c['pitch']['center_us']} µs, {c['pitch']['us_per_deg']:.2f} µs/°, yön {c['pitch']['dir']:+d}, "
            f"+Δ/−Δ {k['pitch_plus_minus_deg'][0]:.1f}° / {k['pitch_plus_minus_deg'][1]:.1f}°\n"
            f"roll ekseni yataydan {k['roll_ekseni_yataydan_sapma_deg']:+.2f}°, "
            f"pitch ekseni dikliği {k['pitch_ekseni_diklik_hatasi_deg']:.2f}°\n"
            f"pozlarda platform açıları: {chk}")

    def save(self):
        if not self.cal:
            return
        os.makedirs(os.path.dirname(CAL_PATH), exist_ok=True)
        with open(CAL_PATH, "w", encoding="utf-8") as f:
            f.write("# Gimbal kalibrasyonu — firmware/tools/gimbal_panel.py üretti.\n"
                    "# R: sensör ekseni -> platform (x ön, y sağ, z aşağı). Darbe = center_us\n"
                    "#    + dir * açı_deg * us_per_deg. 'ön' roll servosunun + yönüyle tanımlı.\n")
            yaml.safe_dump(self.cal, f, allow_unicode=True, sort_keys=False)
        self.lbl_cal.setText(self.lbl_cal.text() + f"\nKaydedildi: {CAL_PATH}")

    def load(self):
        if not os.path.exists(CAL_PATH):
            return
        with open(CAL_PATH, encoding="utf-8") as f:
            self.cal = yaml.safe_load(f)
        self.R = np.array(self.cal["R_sensor_to_platform"])
        self.set_pulses(self.cal["roll"]["center_us"], self.cal["pitch"]["center_us"])
        self.show_cal()
        self.b_save.setEnabled(True)

    # ---------- ekran ----------
    def refresh(self):
        en = "AÇIK" if self.enabled else "kapalı (servolar gevşek)"
        self.lbl_status.setText(f"Kart: {self.status}    |    Servo sinyali: {en}, kart: {self.servo_ack}")
        m = self.mean_acc()
        if m is None:
            self.lbl_read.setText("veri bekleniyor ...")
            return
        g = np.linalg.norm(m)
        raw_r = math.degrees(math.atan2(m[1], m[2]))
        raw_p = math.degrees(math.atan2(-m[0], math.hypot(m[1], m[2])))
        txt = (f"ham (sensör ekseni)   roll {raw_r:+7.2f}°  pitch {raw_p:+7.2f}°   |a| {g:.3f} g   "
               f"jiro {self.gyro[0]:+6.1f} {self.gyro[1]:+6.1f} {self.gyro[2]:+6.1f} °/s")
        if self.R is not None:
            r, p = platform_angles(self.R, m)
            txt += f"\nPLATFORM (0,5 s ort.) roll {r:+7.2f}°  pitch {p:+7.2f}°"
        elif self.u0 is not None:
            txt += f"\nyataydan toplam eğim {angle_deg(m, self.u0):6.2f}°"
        self.lbl_read.setText(txt)
        if self.hist_t:
            t = np.array(self.hist_t)
            self.c_r.setData(t, np.array(self.hist_r))
            self.c_p.setData(t, np.array(self.hist_p))

    def closeEvent(self, e):
        try:
            self.ser.write(b"X")
            self.ser.close()
        except serial.SerialException:
            pass
        super().closeEvent(e)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    if port is None:
        sys.exit("Kart bulunamadı (USB 0483:5740).")
    ser = serial.Serial(port, 115200, timeout=0)
    ser.reset_input_buffer()
    ser.write(b"?")
    app = QtWidgets.QApplication(sys.argv)
    w = Panel(ser)
    w.resize(1000, 760)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
