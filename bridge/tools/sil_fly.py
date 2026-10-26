"""
SIL uçuşu: FlightGear'daki uçağı PC'de koşan otopilot C kodu uçurur.

Her 100 Hz tikte:
  FlightGear durumu -> transform -> sensör hata modelleri (tek seed)
  -> otopilot C çekirdeği (autopilot/sil.py, ctypes) -> kumandalar FlightGear'a

SIL: kartın yerinde aynı C kodunun DLL'i var (Karar 5).
HIL (--hil): aynı C kodu STM32F411'de koşar; köprü sensör çerçevesini USB
üzerinden yollar, kart aktüatör + telemetri (kestirim) ile cevaplar. Senaryo,
kayıt ve grafik iki modda aynıdır; kayıt data/sil/ ya da data/hil/ altına.

Akış:
  1. (isteğe bağlı) motor telnet ile çalıştırılır (flightgear/engine_start.py)
  2. filtre hizalanırken (align_time) otopilot kapalı, uçak serbest
  3. devreye girer: hedefler o anki irtifa / heading, hız --hiz
  4. senaryo: --irtifa-adim saniyesinde +50 m, --heading-adim saniyesinde +30°
  5. arıza enjeksiyonu (isteğe bağlı): --ariza-bias / --ariza-gps saniyesinde,
     ya da uçuş sırasında pencerede b / g tuşu. Arıza köprünün sensör
     modelinde bindirilir; kart ve otopilot habersizdir.
       b: roll jiroskobuna ani bias (kalıcı, varsayılan +2 °/s, --ariza-bias-dps) — filtre bias'ı öğrenip toparlamalı
       g: 10 s GPS kaybı — otopilot GPS kullanmıyor, etkilenmemeli; QGC'de konum donar

Önce: flightgear/start_hil_havada.bat; FlightGear açıldıktan sonra ~20 s
bekle (açılıştaki arazi yükleme donmaları, DESIGN.md "FlightGear donmaları").

Kullanım:
  python bridge/tools/sil_fly.py                    # motoru çalıştırır, 160 s
  python bridge/tools/sil_fly.py --motor-yok --sure 60
  python bridge/tools/sil_fly.py --hil              # otopilot kartta
Bitirmek için pencerede q. Canlı grafik: python bridge/tools/live_view.py
Çıktı: data/sil/ altına kayıt (CSV, seed başlıkta) + grafik.
"""
import argparse
import csv
import gc
import json
import math
import msvcrt
import os
import signal
import socket
import sys
import time
from datetime import datetime

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)

import icd  # noqa: E402
from autopilot.sil import Autopilot, default_config, sensors_from_icd  # noqa: E402
from bridge.fg_link import FgLink  # noqa: E402
from bridge.sensors import TICK_HZ, SensorSuite  # noqa: E402
from bridge.tools.chain_demo import COLS as CHAIN_COLS, MCU_HZ, RHO0, TELEM_ADDR, wait_fg  # noqa: E402
from mavlink import MavPublisher  # noqa: E402
from bridge.transform import G0, truth_from_fg  # noqa: E402
from bridge.transform.kinematics import isa_altitude  # noqa: E402

PERIOD_S = 1.0 / TICK_HZ
# HIL: aktüatörden sonra telemetrinin gelmesi için en fazla bu kadar beklenir.
# Kart onu aktüatörün hemen ardından yollar (~0,1 ms); gelmezse kestirim o
# tik için boş kalır, kumanda etkilenmez.
TELEM_WAIT_S = 0.002
# FlightGear bu kadar süre yeni durum yollamazsa "dünya durdu" sayılır
# (DESIGN.md "FlightGear donmaları"; en uzunu 3,7 s ölçüldü). Normalde durumlar
# ~12 ms arayla gelir.
STALE_S = 0.05

# Zincir kaydıyla aynı sütunlar (replay ve yakın grafik araçları aynen çalışsın),
# sonuna otopilotun kestirimi, komutları ve hedefleri.
COLS = CHAIN_COLS + [
    "imu_t_us", "mag_t_us", "baro_t_us", "pitot_t_us", "gps_t_us", "valid",
    "est_roll", "est_pitch", "est_yaw", "est_alt", "est_vz", "est_airspeed",
    "est_bias_p", "est_bias_q", "est_bias_r",
    "ail", "ele", "rud", "thr", "roll_cmd", "pitch_cmd",
    "tgt_alt", "tgt_hdg", "tgt_spd", "engaged", "fault"]

# Arıza enjeksiyonu. MPU6050'nin açılış bias'ı ±20 °/s'ye kadar çıkabiliyor
# (veri sayfası); 2 °/s'lik ani kayma (ör. sıcaklık) gerçekçi. Kayıtlı uçuşta
# offline denendi: roll kestirim hatası ~20 s'de en fazla ~15°, filtre bias'ı
# ~60 s'de öğreniyor. Yaw ekseni seçilmedi: mag bilerek zayıf bağlı, aynı
# bias heading'i 30° kaydırıyor.
FAULT_BIAS = 1      # "fault" sütunu bit maskesi
FAULT_GPS = 2
GYRO_FAULT_DPS = 2.0   # varsayılan; --ariza-bias-dps ile değişir (roll ekseni)
GPS_LOST_S = 10.0


# Motor çalıştıktan sonra karışım bu değere sabitlenir. c172p.autostart()
# karışımı JSBSim'in auto-mixture değerine göre fakirleştiriyor; LTAC'ta bu
# 0,27 çıkıyor ve tam gazda motoru durduruyor (2026-10-26 provası: gaz 1,0'da
# hız 24 m/s). LTAC üstü ~5000-6500 ft'te tam gaz taraması: 0,27 ve 1,0
# duruyor, 0,4 ~2500, 0,6 ~2570, 0,8 ~2250 rpm. Autostart marşı 5 s devrede
# tutar; karışım marş bırakıldıktan sonra, autostart'ın kendi yazdığı
# özelliğe (current-engine/mixture) yazılır.
MIXTURE = 0.6
MIN_FULL_RPM = 1800


def start_engine():
    sys.path.insert(0, os.path.join(REPO, "flightgear"))
    import engine_start
    print("Motor calistiriliyor (telnet; simulasyon 25 s'yi gecene kadar bekler)...")
    s = engine_start.connect()
    engine_start.read_all(s, wait=1.0)
    engine_start.wait_until_ready(s)
    ok = False
    for attempt in range(1, 4):
        if engine_start.is_running(s):
            print("  motor calisiyor")
        else:
            # c172p'nin kendi otomatik marşı (Nasal/c172p.nas autostart): pil,
            # sigorta ve marşı uçağın kendi mantığıyla ayarlar; havada pervane
            # durmuşken elle ayarlanan SETUP yolu çalışmadı (2026-10-23).
            engine_start.cmd(s, "run nasal script=c172p.autostart()")
            time.sleep(7)  # autostart marşı 5 s tutar, sonra bırakır
            print(f"  autostart ({attempt}. deneme): "
                  + ("calisiyor" if engine_start.is_running(s) else "calismadi"))
        # Karışımı sabitle ve tam gazda dene: "running" tek başına yetmiyor,
        # motor rölantide çalışıp tam gazda durabiliyor. Gaz 1,0'da bırakılır;
        # otopilot devreye girince kendi gazını yollar.
        engine_start.cmd(s, f"set /controls/engines/current-engine/mixture {MIXTURE}")
        time.sleep(1)
        engine_start.cmd(s, "set /controls/engines/engine[0]/throttle 1.0")
        time.sleep(5)
        rpm = engine_start.value_of(engine_start.cmd(s, "get /engines/engine[0]/rpm")) or 0.0
        ok = engine_start.is_running(s) and rpm >= MIN_FULL_RPM
        print(f"  tam gaz denemesi: {rpm:.0f} rpm")
        if ok:
            break
    s.close()
    print("  motor calisiyor" if ok else "  MOTOR CALISMADI / GUC VERMIYOR — gaz etkisiz olacak, ucusu q ile bitir")
    return ok


class HilAutopilot:
    """Otopilotu kartta koşturur (HIL): sil.Autopilot ile aynı rol, ICD üzerinden.

    Her tikte sensör çerçevesi yollanır, kart aktüatörle ve hemen ardından
    telemetriyle (kestirim) cevaplar. Hedefler `command` çerçevesiyle, sensör
    çerçevesinin önüne eklenerek gider: değiştiğinde ve her 10 tikte bir (biri
    kaybolursa sonraki düzeltir).
    """
    CMD_EVERY = 10

    def __init__(self, port=None):
        from bridge.mcu_link import McuLink
        self.link = McuLink(port)
        self.cmd = icd.Command()
        self.cmd_dirty = True
        self.frame = b""
        self.seq = 0
        # kayıt sütunları: card_ok, rtt_ms, card_compute_us, card_rx_errors
        self.ok, self.rtt_ms, self.comp_us, self.rx_err = -1, -1.0, -1.0, -1
        self.card_engaged = False
        self.rtts, self.comps = [], []

    def set_targets(self, alt, heading, airspeed, engaged):
        new = icd.Command(alt=alt, heading=heading, airspeed=airspeed, engaged=int(engaged))
        if new != self.cmd:
            self.cmd, self.cmd_dirty = new, True

    def prepare(self, m, tick):
        """Tikten ÖNCE: çerçeve hazırlanır, tik anında yalnız yazma yapılır."""
        frame = icd.encode(m)
        if self.cmd_dirty or tick % self.CMD_EVERY == 0:
            frame = icd.encode(self.cmd) + frame
            self.cmd_dirty = False
        self.frame, self.seq = frame, m.seq

    def exchange(self):
        """Tik anında. (aktüatör|None, telemetri|None). Zaman aşımında çağıran
        son geçerli kumandayı korur (Karar 6)."""
        act, rtt = self.link.exchange_frame(self.frame, self.seq, PERIOD_S)
        if act is None:
            self.ok, self.rtt_ms, self.comp_us = 0, -1.0, -1.0
            return None, None
        self.ok = 1
        self.rtt_ms = rtt * 1e3
        self.comp_us = act.compute_cyc / MCU_HZ * 1e6
        self.rx_err = act.rx_errors
        self.card_engaged = bool(act.status & icd.ActuatorStatus.ENGAGED)
        self.rtts.append(self.rtt_ms)
        self.comps.append(self.comp_us)
        tm = self.link.wait_telemetry(self.seq, time.perf_counter() + TELEM_WAIT_S)
        return act, tm

    def close(self):
        self.link.close()


def est_values(e, roll_cmd, pitch_cmd):
    """Kayıt için kestirim + halka komutları; e sil.Autopilot çıktısı ya da
    kartın telemetrisi olabilir, None ise boş (NaN)."""
    if e is None:
        return [math.nan] * 11
    return [e.roll, e.pitch, e.yaw, e.alt, e.vz, e.airspeed, *e.gyro_bias, roll_cmd, pitch_cmd]


def main():
    ap_ = argparse.ArgumentParser()
    ap_.add_argument("--hil", action="store_true", help="otopilot kartta kossun (HIL); yoksa PC'de DLL (SIL)")
    ap_.add_argument("--port", help="kartin seri portu (verilmezse VID/PID ile bulunur)")
    ap_.add_argument("--sure", type=float, default=160.0, help="ucus suresi [s], 0 = q'ya kadar")
    ap_.add_argument("--seed", type=int, default=42)
    ap_.add_argument("--hiz", type=float, default=45.0, help="hedef gosterge hava hizi [m/s]")
    ap_.add_argument("--irtifa-adim", type=float, default=40.0, help="+50 m adiminin zamani [s], <0 kapali")
    ap_.add_argument("--heading-adim", type=float, default=100.0, help="+30 derece adiminin zamani [s], <0 kapali")
    ap_.add_argument("--ariza-bias", type=float, default=-1.0,
                     help="roll jiroskobuna bias zamani [s], <0 kapali (ucusta b tusu)")
    ap_.add_argument("--ariza-bias-dps", type=float, default=GYRO_FAULT_DPS,
                     help="roll jiroskobuna eklenecek bias [°/s]")
    ap_.add_argument("--ariza-gps", type=float, default=-1.0,
                     help="10 s GPS kaybinin baslangici [s], <0 kapali (ucusta g tusu)")
    ap_.add_argument("--motor-yok", action="store_true", help="motoru calistirma (zaten calisiyorsa)")
    ap_.add_argument("--mavlink-yok", action="store_true",
                     help="QGroundControl'e MAVLink yayinlama (varsayilan: UDP 14550'ye yayinlar)")
    args = ap_.parse_args()

    if not args.motor_yok:
        start_engine()

    suite = SensorSuite(args.seed)
    # Kart da aynı varsayılan ayarla açılır (firmware: ap_default_config).
    align_s = default_config().align_time + 1.0
    if args.hil:
        ap = HilAutopilot(args.port)
        print(f"kart: {ap.link.port} — otopilot KARTTA (HIL)")
    else:
        ap = Autopilot()
    telem = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # QGC dinlemiyorsa UDP paketleri sessizce kaybolur; zararı yok.
    mav = None if args.mavlink_yok else MavPublisher()
    mav_us = []
    rows = []
    skipped = 0
    stale_ticks = 0
    engaged = False
    tgt = [0.0, 0.0, args.hiz]
    alt_step_done = hdg_step_done = False
    bias_t, gps_t = args.ariza_bias, args.ariza_gps
    gyro_fault = np.radians([args.ariza_bias_dps, 0.0, 0.0])
    fault = 0
    fg = FgLink()
    try:
        st = wait_fg(fg)
        print(f"Ucus basliyor. seed={args.seed}. Ilk {align_s:.0f} s filtre hizalaniyor, otopilot kapali. "
              f"Bitirmek icin bu pencerede q. Ariza: b = gyro bias, g = GPS kaybi.")
        gc.disable()
        t0 = time.perf_counter()
        next_t = t0 + PERIOD_S
        tick = 0
        ctl = (0.0, 0.0, 0.0, 0.0)
        last_new = time.perf_counter()
        while args.sure <= 0 or tick * PERIOD_S < args.sure:
            now = time.perf_counter()
            if now > next_t:
                miss = math.floor((now - next_t) / PERIOD_S) + 1
                skipped += miss
                next_t += miss * PERIOD_S
                tick += miss
            t = tick * PERIOD_S

            new = fg.latest()
            if new is not None:
                st = new
                last_new = now
            elif now - last_new > STALE_S:
                # FG donmuş: sensör ilerlemez, otopilot adım atmaz (bayat veriyle
                # integralleri şişmesin), son kumanda korunur. Tik sayılır.
                while time.perf_counter() < next_t:
                    pass
                next_t += PERIOD_S
                if engaged:
                    fg.send_controls(*ctl)
                stale_ticks += 1
                tick += 1
                continue
            tr = truth_from_fg(st)
            new_fault = ((FAULT_BIAS if 0 <= bias_t <= t else 0)
                         | (FAULT_GPS if 0 <= gps_t <= t < gps_t + GPS_LOST_S else 0))
            if new_fault != fault:
                for bit, on_msg, off_msg in ((FAULT_BIAS, f"ARIZA: roll jiroskobuna {args.ariza_bias_dps:+.1f} °/s bias", None),
                                             (FAULT_GPS, "ARIZA: GPS kaybi (10 s)", "GPS geri geldi")):
                    if new_fault & bit and not fault & bit:
                        print(f"  t={t:6.1f} s  {on_msg}")
                    elif fault & bit and not new_fault & bit and off_msg:
                        print(f"  t={t:6.1f} s  {off_msg}")
                fault = new_fault
            suite.gyro_fault = gyro_fault if fault & FAULT_BIAS else np.zeros(3)
            suite.gps_lost = bool(fault & FAULT_GPS)
            m = suite.step(tr, tick)
            if args.hil:
                ap.prepare(m, tick)
            else:
                out = ap.step(sensors_from_icd(m), PERIOD_S)
                e, roll_cmd, pitch_cmd = out.est, out.roll_cmd, out.pitch_cmd
                cmd = (out.aileron, out.elevator, out.rudder, out.throttle)

            while time.perf_counter() < next_t:
                pass
            next_t += PERIOD_S

            if args.hil:
                act, e = ap.exchange()
                roll_cmd, pitch_cmd = (e.roll_cmd, e.pitch_cmd) if e is not None else (math.nan, math.nan)
                # Kart devrede değilse (command henüz ulaşmadı) yüzeyleri nötr
                # yollar; o kumandayı FG'ye iletmeyiz. Zaman aşımında da son
                # geçerli kumanda korunur (Karar 6).
                if act is not None and ap.card_engaged:
                    ctl = (act.aileron, act.elevator, act.rudder, act.throttle)
                if engaged:
                    fg.send_controls(*ctl)
            elif engaged:
                ctl = cmd
                fg.send_controls(*ctl)

            # Senaryo: hedefler ve devreye alma (kestirim yoksa — telemetri
            # kayıp — bu tik atlanır).
            if e is None:
                pass
            elif not engaged and t >= align_s:
                tgt = [e.alt, e.yaw, args.hiz]
                engaged = True
                print(f"  t={t:6.1f} s  otopilot devrede: irtifa {e.alt:.0f} m, heading {math.degrees(e.yaw):.0f}°, "
                      f"hiz {args.hiz:.0f} m/s")
            if e is not None and engaged and not alt_step_done and 0 <= args.irtifa_adim <= t:
                tgt[0] += 50.0
                alt_step_done = True
                print(f"  t={t:6.1f} s  irtifa adimi: hedef {tgt[0]:.0f} m")
            if e is not None and engaged and not hdg_step_done and 0 <= args.heading_adim <= t:
                tgt[1] = (tgt[1] + math.radians(30)) % (2 * math.pi)
                hdg_step_done = True
                print(f"  t={t:6.1f} s  heading adimi: hedef {math.degrees(tgt[1]):.0f}°")
            ap.set_targets(*tgt, engaged=engaged)

            card = (ap.ok, ap.rtt_ms, ap.comp_us, ap.rx_err) if args.hil else (-1, -1.0, -1.0, -1)
            est = est_values(e, roll_cmd, pitch_cmd)
            rows.append([tick, now - t0, st["t_sim"], *tr.gyro, *m.gyro, *tr.accel, *m.accel,
                         *tr.mag, *m.mag, tr.baro_pa, m.baro_pa, tr.pitot_pa, m.pitot_pa,
                         tr.lat_deg, tr.lon_deg, tr.alt_m, m.gps_lat_e7 * 1e-7, m.gps_lon_e7 * 1e-7, m.gps_alt_m,
                         *np.degrees(tr.euler), tr.airspeed, *card,
                         m.imu_t_us, m.mag_t_us, m.baro_t_us, m.pitot_t_us, m.gps_t_us, m.valid,
                         *est[:9], *ctl, *est[9:], *tgt, int(engaged), fault])

            if mav is not None:
                t_mav = time.perf_counter()
                rates = None if e is None else [m.gyro[i] - e.gyro_bias[i] for i in range(3)]
                mav.update(tick, e, rates, m, ctl[3], engaged)
                mav_us.append((time.perf_counter() - t_mav) * 1e6)

            if tick % 2 == 0:
                telem.sendto(json.dumps({
                    "t": t,
                    "p": [math.degrees(tr.gyro[0]), math.degrees(m.gyro[0])],
                    "az": [tr.accel[2] / G0, m.accel[2] / G0],
                    "alt": [tr.alt_m, isa_altitude(m.baro_pa), m.gps_alt_m, isa_altitude(tr.baro_pa)],
                    "ias": [tr.airspeed, math.sqrt(max(m.pitot_pa, 0.0) * 2 / RHO0)],
                    "roll": math.degrees(tr.euler[0]), "pitch": math.degrees(tr.euler[1]),
                    "ok": card[0], "rtt": card[1], "comp": card[2],
                    "lost": ap.link.timeouts if args.hil else 0, "skipped": skipped, "seed": args.seed,
                }).encode(), TELEM_ADDR)
            tick += 1
            if tick % 25 == 0 and msvcrt.kbhit():
                key = msvcrt.getwch().lower()
                if key == "q":
                    break
                if key == "b" and bias_t < 0:
                    bias_t = tick * PERIOD_S
                elif key == "g" and not fault & FAULT_GPS:
                    gps_t = tick * PERIOD_S
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        gc.enable()
        # Bırakırken yüzeyleri nötrle, gazı koru: uçak düz süzülsün.
        fg.send_controls(0.0, 0.0, 0.0, ctl[3])
        fg.close()
        if mav is not None:
            mav.close()
            if mav_us:
                u = np.array(mav_us)
                print(f"MAVLink yayini (tik basina): medyan {np.median(u):.0f} / max {u.max():.0f} us")
        if args.hil:
            ap.close()

    if rows:
        report(rows, args, skipped, stale_ticks, ap if args.hil else None)


def report(rows, args, skipped, stale_ticks, hil=None):
    mode = "hil" if hil else "sil"
    data_dir = os.path.join(REPO, "data", mode)
    os.makedirs(data_dir, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = os.path.join(data_dir, f"{mode}_seed{args.seed}_{stamp}")
    with open(base + ".csv", "w", newline="") as f:
        f.write(f"# seed={args.seed} tick_hz={TICK_HZ} mod={mode} hiz={args.hiz} "
                f"irtifa_adim={args.irtifa_adim} heading_adim={args.heading_adim} fg_donma_tik={stale_ticks} "
                f"ariza_bias_dps={args.ariza_bias_dps} gps_kayip_s={GPS_LOST_S} "
                f"params=bridge/sensors/params.yaml\n")
        w = csv.writer(f)
        w.writerow(COLS)
        w.writerows(rows)
    a = np.array(rows, dtype=float)
    print(f"\n{len(a)} tik, atlanan {skipped}, FlightGear donmasinda beklenen {stale_ticks} tik "
          f"({stale_ticks * PERIOD_S:.1f} s)")
    if hil:
        r, cu = np.array(hil.rtts), np.array(hil.comps)
        print(f"kart: cevap {len(r)}, zaman asimi {hil.link.timeouts}, gec gelen {hil.link.late}")
        if len(r):
            print(f"  gidis-donus medyan {np.median(r):.2f} / p99 {np.percentile(r, 99):.2f} / max {r.max():.2f} ms")
            print(f"  kart hesap (cerceve tamam -> aktuator hazir) medyan {np.median(cu):.1f} / "
                  f"max {cu.max():.1f} us")
    plot(a, args.seed, base + ".png", mode, args.ariza_bias_dps)
    print(f"kayit: {os.path.relpath(base, REPO)}.csv / .png")


def plot(a, seed, png_path, mode="sil", bias_dps=GYRO_FAULT_DPS):
    c = {k: i for i, k in enumerate(COLS)}
    t = a[:, c["tick"]] * PERIOD_S
    eng = a[:, c["engaged"]] > 0

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    TRUE_C, EST_C, TGT_C = "#c05621", "#2b6cb0", "#2f855a"
    fig, ax = plt.subplots(6, 1, figsize=(13, 19), sharex=True)

    def tgt_line(x, y):
        yy = np.where(eng, y, np.nan)
        x.plot(t, yy, color=TGT_C, lw=1.8, ls="--", label="hedef")

    x = ax[0]
    x.plot(t, isa_altitude(a[:, c["baro_true_pa"]]), color=TRUE_C, lw=2.2, label="gercek (basinc irtifasi)")
    x.plot(t, a[:, c["est_alt"]], color=EST_C, lw=1.0, label="otopilotun kestirimi")
    tgt_line(x, a[:, c["tgt_alt"]])
    x.set_ylabel("irtifa [m]")
    x.set_title("Irtifa tutma ve +50 m adimi")

    def wrap_gap(deg):
        # 0/360 geçişinde dikey çizgi çizilmesin: atlayan noktada çizgiyi kes.
        deg = np.mod(deg, 360.0)
        deg[1:][np.abs(np.diff(deg)) > 180.0] = np.nan
        return deg

    x = ax[1]
    x.plot(t, wrap_gap(a[:, c["heading"]]), color=TRUE_C, lw=2.2, label="gercek")
    x.plot(t, wrap_gap(np.degrees(a[:, c["est_yaw"]])), color=EST_C, lw=1.0, label="kestirim")
    tgt_line(x, wrap_gap(np.degrees(a[:, c["tgt_hdg"]])))
    x.set_ylabel("heading [°]")
    x.set_title("Heading tutma ve +30° adimi")

    x = ax[2]
    x.plot(t, a[:, c["airspeed"]], color=TRUE_C, lw=2.2, label="gercek")
    x.plot(t, a[:, c["est_airspeed"]], color=EST_C, lw=1.0, label="kestirim (pitot)")
    tgt_line(x, a[:, c["tgt_spd"]])
    x.set_ylabel("hava hizi [m/s]")
    x.set_title("Hava hizi tutma (gaz ile)")

    x = ax[3]
    x.plot(t, a[:, c["roll"]], color=TRUE_C, lw=2.2, label="gercek")
    x.plot(t, np.degrees(a[:, c["est_roll"]]), color=EST_C, lw=1.0, label="kestirim")
    tgt_line(x, np.degrees(a[:, c["roll_cmd"]]))
    x.set_ylabel("roll [°]")
    x.set_title("Roll (hedef = dis halkanin istedigi)")

    x = ax[4]
    x.plot(t, a[:, c["pitch"]], color=TRUE_C, lw=2.2, label="gercek")
    x.plot(t, np.degrees(a[:, c["est_pitch"]]), color=EST_C, lw=1.0, label="kestirim")
    tgt_line(x, np.degrees(a[:, c["pitch_cmd"]]))
    x.set_ylabel("pitch [°]")
    x.set_title("Pitch (hedef = dis halkanin istedigi)")

    x = ax[5]
    for k, col in (("ail", "#2b6cb0"), ("ele", "#c53030"), ("rud", "#805ad5"), ("thr", "#2f855a")):
        x.plot(t, a[:, c[k]], color=col, lw=1.0, label=k)
    x.set_ylabel("kumanda")
    x.set_xlabel("zaman [s]")
    x.set_title("Otopilotun kumandalari (aileron, elevator, rudder: -1..1; gaz 0..1)")

    # Arızalar: GPS kaybı süresi gölgeli bant, kalıcı gyro bias başladığı an çizgi.
    fault = a[:, c["fault"]].astype(int)
    for bit in (FAULT_GPS, FAULT_BIAS):
        on = np.r_[False, (fault & bit) > 0, False]
        edges = np.flatnonzero(np.diff(on.astype(int)))
        for i, (k0, k1) in enumerate(zip(edges[::2], edges[1::2])):
            for x in ax:
                first = i == 0 and x is ax[0]
                if bit == FAULT_GPS:
                    x.axvspan(t[k0], t[k1 - 1], color="#805ad5", alpha=0.15,
                              label="ariza: GPS kaybi" if first else None)
                else:
                    x.axvline(t[k0], color="#c53030", lw=1.4, ls="-.",
                              label=f"ariza: roll gyro {bias_dps:+.0f} °/s bias" if first else None)
    for x in ax:
        x.grid(alpha=0.3)
        x.legend(loc="best", fontsize=9)
        if eng.any():
            x.axvline(t[np.argmax(eng)], color="k", lw=0.8, ls=":")
    where = "STM32F411 kartta" if mode == "hil" else "PC'de"
    fig.suptitle(f"{mode.upper()} ucusu — otopilot C kodu FlightGear'daki ucagi ucuruyor ({where}), seed {seed}")
    fig.tight_layout(rect=(0, 0, 1, 0.985))  # suptitle ilk grafigin basligina binmesin
    fig.savefig(png_path, dpi=100)


if __name__ == "__main__":
    main()
