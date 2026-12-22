"""
SIL uçuşu: FlightGear'daki uçağı PC'de koşan otopilot C kodu uçurur.

Her 100 Hz tikte:
  FlightGear durumu -> transform -> sensör hata modelleri (tek seed)
  -> otopilot C çekirdeği (autopilot/sil.py, ctypes) -> kumandalar FlightGear'a

SIL: kartın yerinde aynı C kodunun DLL'i var.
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
  6. (HIL) kart kaybı: uçuşta kartın USB kablosu çekilebilir ya da reset tuşuna
     basılabilir. Köprü kopmayı görür, FAILSAFE_S sonra test tezgâhının
     "emniyet pilotu" kanatları düzler (aileron/rudder 0, elevator ve gaz son
     değerinde). Kart geri gelince köprü yeniden bağlanır; kart sıfırdan
     açıldığı için otopilot kapalı tutulur, filtre havada yeniden hizalanır
     (align_time), sonra otopilot KESİNTİDEN ÖNCEKİ hedeflerle yeniden devreye
     girer. Kayıtta "link" sütunu, sonunda kesinti/toparlanma süreleri.

Önce: flightgear/start_hil_havada.bat; FlightGear açıldıktan sonra ~20 s
bekle (açılıştaki arazi yükleme donmaları).

Kullanım:
  python bridge/tools/sil_fly.py                    # motoru çalıştırır, 160 s
  python bridge/tools/sil_fly.py --motor-yok --sure 60
  python bridge/tools/sil_fly.py --hil              # otopilot kartta
Bitirmek için pencerede q. Canlı grafik: python bridge/tools/live_view.py
Çıktı: data/sil/ altına kayıt (CSV, seed başlıkta) + grafik.
"""
import argparse
import collections
import csv
import ctypes
import dataclasses
import gc
import json
import math
import msvcrt
import os
import signal
import socket
import threading
import sys
import time
from datetime import datetime

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)

import aircraft  # noqa: E402
import icd  # noqa: E402
from autopilot.sil import MODE_NN, MODE_TAKEOFF, TO_PHASES, Autopilot, sensors_from_icd  # noqa: E402
from bridge import scenario as scn  # noqa: E402
from bridge.fg_link import FgLink  # noqa: E402
from bridge.sensors import TICK_HZ, SensorSuite  # noqa: E402
from bridge.tools.chain_demo import COLS as CHAIN_COLS, MCU_HZ, RHO0, TELEM_ADDR, wait_fg  # noqa: E402
from mavlink import MavPublisher  # noqa: E402
from bridge.transform import G0, truth_from_fg  # noqa: E402
from bridge.transform.kinematics import isa_altitude  # noqa: E402

PERIOD_S = 1.0 / TICK_HZ
GIMBAL_ADDR = ("127.0.0.1", 5601)   # --gimbal: bridge/tools/gimbal_taklit.py dinler
# Yer istasyonunun (gcs/) emirleri buraya gelir (JSON). Köprü dinler; yer istasyonu
# seri portu paylaşmaz. Emir senaryoya o anki zamanla olay olarak eklenir,
# böylece kayıt başlığındaki "olaylar"a düşer ve replay/değerlendirme onu görür.
CMD_ADDR = ("127.0.0.1", 5602)
# HIL: aktüatörden sonra telemetrinin gelmesi için en fazla bu kadar beklenir.
# Kart onu aktüatörün hemen ardından yollar (~0,1 ms); gelmezse kestirim o
# tik için boş kalır, kumanda etkilenmez.
TELEM_WAIT_S = 0.002
# FlightGear bu kadar süre yeni durum yollamazsa "dünya durdu" sayılır
# (arazi yükleme donmaları; en uzunu 3,7 s ölçüldü). Normalde durumlar
# ~12 ms arayla gelir.
STALE_S = 0.05

# Zincir kaydıyla aynı sütunlar (replay ve yakın grafik araçları aynen çalışsın),
# sonuna otopilotun kestirimi, komutları ve hedefleri.
COLS = CHAIN_COLS + [
    "imu_t_us", "mag_t_us", "baro_t_us", "pitot_t_us", "gps_t_us", "valid",
    "est_roll", "est_pitch", "est_yaw", "est_alt", "est_vz", "est_airspeed",
    "est_bias_p", "est_bias_q", "est_bias_r",
    "ail", "ele", "rud", "thr", "roll_cmd", "pitch_cmd",
    "tgt_alt", "tgt_hdg", "tgt_spd", "engaged", "fault", "link", "inj",
    # Zamanlama (hedef 4, analysis/zamanlama.py): kartın DWT'siyle paket periyodu
    # ve yalnız otopilot adımı [µs] (SIL'de ve cevapsız tikte -1); köprünün tiki
    # gerçekten başlattığı an [s, t0'dan] (çizelgedeki yeri (tick+1)/100 s) ve bu
    # satırdan hemen önce atlanan tik sayısı (köprü kendi deadline'ını kaçırdı).
    "card_period_us", "card_ap_us", "t_tick", "n_skip",
    # Kalkış fazı (autopilot.sil TO_PHASES; kalkış yoksa 0). "engaged" sütunu
    # mod: 0 kapalı, 1 seyir, 2 kalkış.
    "to_phase",
    # Sistem tanılama (excitation olayı): FG'ye giden kumandaya trimin üstüne
    # eklenen bilinen sinyal; olay yoksa 0.
    "exc_ail", "exc_ele", "exc_rud", "exc_thr"]

# Arıza enjeksiyonu. MPU6050'nin açılış bias'ı ±20 °/s'ye kadar çıkabiliyor
# (veri sayfası); 2 °/s'lik ani kayma (ör. sıcaklık) gerçekçi. Kayıtlı uçuşta
# offline denendi: roll kestirim hatası ~20 s'de en fazla ~15°, filtre bias'ı
# ~60 s'de öğreniyor. Yaw ekseni seçilmedi: mag bilerek zayıf bağlı, aynı
# bias heading'i 30° kaydırıyor.
from bridge.scenario import FAULT_BIAS, FAULT_GPS  # noqa: E402,F401  ("fault" sütunu bit maskesi)
GYRO_FAULT_DPS = 2.0   # varsayılan; --ariza-bias-dps ile değişir (roll ekseni)
GPS_LOST_S = 10.0
# Köprü ↔ kart arızaları. "inj" sütunu: o tikin paketine ne yapıldı.
INJ_NONE, INJ_DROP, INJ_CRC = 0, 1, 2
PKT_STREAM = 100            # paket kaybı/CRC rastgele akışı (sensörler 1–6)
MAX_DELAY_TICKS = 100       # packet_delay en fazla 1 s

# Kart kaybı (HIL). Son geçerli aktüatörden bu kadar süre sonra tezgâh
# kanatları düzler; daha kısa aksaklıklarda son kumanda korunur.
FAILSAFE_S = 0.5
RECONNECT_EVERY_S = 0.3   # kopukken kart bu aralıkla aranır
LINK_DOWN, LINK_OK, LINK_ALIGN = 0, 1, 2
# Toparlanma ölçütü (otopilotun kendi kestirimine göre, hedefe): bu kadar süre
# kesintisiz sağlanınca "toparlandı".
RECOVER_ALT_M, RECOVER_HDG_DEG, RECOVER_ROLL_DEG, RECOVER_HOLD_S = 3.0, 3.0, 5.0, 3.0


# Uçağa özel her şey (motor çalıştırma, hedef hız, tezgâhın kanat düzleyicisi,
# otopilot kazançları) aircraft/<ad>.yaml'da; main() --ucak ile yükler.
AC = None
# FlightGear'ın açılış yönü (flightgear/start_fg.py); tezgâh hazırlıkta bunu tutar.
START_HDG = math.radians(90.0)


class PreLevel(threading.Thread):
    """Otopilot devreye girene kadar kanatları düz, burnu hafif yukarı tutar.

    Otopilot değil, test tezgâhı. Bu olmadan motor hazırlığında uçak kumandasız
    gidiyordu: devreye girişte yatış 46°, hız 35 m/s, burun ~100° dönmüş
    (2026-11-04 provası). Gaz tam: motor tam gaz denemesi telnet'ten değil bu
    paketlerden gaz görür, FlightGear girişi tüm kumandaları birlikte yazar."""

    def __init__(self, fg):
        super().__init__(daemon=True)
        self.fg = fg
        self.running = True

    def run(self):
        while self.running:
            st = self.fg.latest()
            if st is not None:
                self.fg.send_controls(*level_cmd(truth_from_fg(st)))
            time.sleep(0.02)

    def stop(self):
        self.running = False
        self.join(timeout=1.0)


def level_cmd(tr):
    """(aileron, elevator, rudder, gaz): tezgâhın düzleyicisi (aircraft/<ad>.yaml bench).
    Kanatları düzler ve FG açılış yönünü (START_HDG) tutar: her uçuş aynı hâlden başlasın."""
    err = (START_HDG - tr.euler[2] + math.pi) % (2 * math.pi) - math.pi
    return AC.level_cmd(tr.euler[0], tr.euler[1], tr.gyro[0], tr.gyro[1], err)


RESET_CMD = b"run reset" + bytes([13, 10])
CONSOLE_TITLE = "HIL UCUS"


def fg_reset(view, on_ground=False):
    """FlightGear'ı yeniden açmadan başlangıç noktasına döndürür (fgcommand reset).

    Havada açılan uçak motorsuz süzülür ve birkaç dakikada yere iner
    (2026-11-04 provası: 5 dk bekleyince tekerlekler yerdeydi, uçuş hiç
    olmadı). Reset telnet bağlantısını koparır; hazır olana kadar yeniden
    bağlanılır. view: uçuşta görünüm numarası (2 = takip kamerası), geçiş donma
    yaptığı için kayıttan önce. on_ground: uçak pistte açılıyor (kalkış), yerden
    yükseklik beklenmez."""
    sys.path.insert(0, os.path.join(REPO, "flightgear"))
    import engine_start
    print("FlightGear sifirlaniyor...")
    s = engine_start.connect()
    engine_start.read_all(s, wait=0.5)
    # Yeni açılmışsa önce yüklenmesini bekle; yüklenirken reset de bağlantıyı koparıyor.
    engine_start.wait_until_ready(s, min_sim_seconds=5)
    s.sendall(RESET_CMD)
    s.close()
    time.sleep(3)
    # Reset telnet sunucusunu da yeniden başlatıyor: bağlantı kurulup birkaç saniye
    # sonra kopabiliyor (2026-11-04, ConnectionResetError). İki sağlıklı cevap iste.
    t0 = time.time()
    good = 0
    while good < 2:
        if time.time() - t0 > 90:
            raise RuntimeError("FlightGear reset sonrasi hazir olmadi")
        try:
            s = engine_start.connect()
            engine_start.read_all(s, wait=0.5)
            alt = engine_start.value_of(engine_start.cmd(s, "get /position/altitude-agl-ft")) or 0.0
            ready = "true" in engine_start.cmd(s, "get /sim/fdm-initialized") and (on_ground or alt > 500)
            if ready and good == 1 and view is not None:
                engine_start.cmd(s, f"set /sim/current-view/view-number {view}")
            s.close()
            good = good + 1 if ready else 0
        except OSError:
            good = 0
        time.sleep(1.5)
    # Reset'ten hemen sonra autostart tutmuyor (Nasal yeniden yükleniyor; ilk deneme
    # boşa gidip uçak ~200 m kaybediyordu, 2026-11-04).
    time.sleep(5)
    # Reset uçağın set dosyasını yeniden yükler: açılışta --prop ile verilen
    # uçağa özel ayarlar (ör. Rascal'ın iç görünüm kamerası) geri döner. Yeniden
    # yaz; görünüm ayarı görünüme geçerken kopyalandığı için aşağıdaki görünüm
    # seçiminden ÖNCE.
    props = (AC.fg.get("props") or {}) if AC is not None else {}
    if props or view is not None:
        # Reset görünümü geri alabiliyor; motor çalışmadan önce kesinleştir. Geçiş donma
        # yapıyor (dış model yükleniyor), uçuş başlamadan bitmiş olsun.
        s = engine_start.connect()
        engine_start.read_all(s, wait=0.3)
        for k, v in props.items():
            engine_start.cmd(s, f"set {k} {v}")
        if view is not None:
            engine_start.cmd(s, f"set /sim/current-view/view-number {view}")
            # Reset'ten sonra görünüm tanımı config'i yeniden okumuyor (2026-11-08:
            # view[0] config 0,45 yazıldı, görünüme geçince yine -0,15). Seçilen
            # görünümün ayarını açık görünüme doğrudan yaz. Elle başka görünüme
            # geçilirse uçağın kendi varsayılanı gelir (takip görünümü etkilenmez).
            time.sleep(0.5)
            pre = f"/sim/view[{view}]/config/"
            cur = {"default-field-of-view-deg": "field-of-view"}
            for k, v in props.items():
                if k.startswith(pre):
                    name = k[len(pre):]
                    engine_start.cmd(s, f"set /sim/current-view/{cur.get(name, name)} {v}")
        s.close()
        time.sleep(2)
    print(f"  hazir ({time.time() - t0:.0f} s)")


def check_fg_aircraft():
    """FlightGear'da açık uçak, --ucak ile aynı mı? Yanlış uçağın kazançlarıyla
    uçmak kayda geçerli gibi görünen ama anlamsız bir uçuş üretir."""
    sys.path.insert(0, os.path.join(REPO, "flightgear"))
    import engine_start
    s = engine_start.connect()
    engine_start.read_all(s, wait=0.3)
    # Yeni açılmış FG'de bağlantıdan sonraki ilk cevap boş gelebiliyor
    # (2026-11-19); boşsa birkaç kez yeniden sor.
    got = ""
    for _ in range(5):
        got = (engine_start.cmd(s, "get /sim/aircraft").split("'") + ["", "?"])[1]
        if got:
            break
        time.sleep(0.3)
    s.close()
    if got != AC.fg["aircraft"]:
        raise SystemExit(f"HATA: FlightGear'da acik ucak '{got}', --ucak {AC.name} '{AC.fg['aircraft']}' bekliyor. "
                         f"FlightGear'i dogru ucakla ac: flightgear/start_hil_havada.bat --ucak {AC.name}")


def firmware_aircraft():
    """firmware/platformio.ini'deki custom_aircraft (kartın derlendiği uçak)."""
    import configparser
    cp = configparser.ConfigParser(inline_comment_prefixes=(";",))
    cp.read(os.path.join(REPO, "firmware", "platformio.ini"), encoding="utf-8")
    return cp.get("env:blackpill_f411ce", "custom_aircraft").strip()


def minimize_console():
    """Gösteride uçuş konsolunu indirir. Konsol Windows Terminal'de olabildiği için
    GetConsoleWindow işe yaramıyor; pencere başlıkla bulunur (demo_ucus.bat koyar)."""
    user32 = ctypes.windll.user32
    found = []

    @ctypes.WINFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_void_p)
    def cb(h, _):
        buf = ctypes.create_unicode_buffer(256)
        user32.GetWindowTextW(h, buf, 256)
        if buf.value.startswith(CONSOLE_TITLE):
            found.append(h)
        return True

    user32.EnumWindows(cb, None)
    for h in found:
        user32.ShowWindow(ctypes.c_void_p(h), 6)   # SW_MINIMIZE


def start_engine():
    """Motoru çalıştırır ve tam gazda güç verdiğini doğrular (uçağa göre, AC.engine)."""
    sys.path.insert(0, os.path.join(REPO, "flightgear"))
    import engine_start
    eng = AC.engine
    print(f"Motor calistiriliyor ({AC.name}, {eng['start']}; simulasyon 25 s'yi gecene kadar bekler)...")
    s = engine_start.connect()
    engine_start.read_all(s, wait=1.0)
    engine_start.wait_until_ready(s)
    ok = False
    for attempt in range(1, 4):
        if eng["start"] == "c172p_autostart":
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
            # Karışımı sabitle (aircraft/c172p.yaml): autostart auto-mixture'a
            # bağlıyor, LTAC'ta tam gazda motoru boğuyor. Karışım marş bırakıldıktan
            # sonra autostart'ın kendi yazdığı özelliğe yazılır.
            engine_start.cmd(s, f"set /controls/engines/current-engine/mixture {eng['mixture']}")
            time.sleep(1)
        elif eng["start"] != "electric":
            raise SystemExit(f"bilinmeyen motor calistirma turu: {eng['start']}")
        # Tam gazda dene: "running" tek başına yetmiyor (c172p rölantide çalışıp
        # tam gazda durabiliyor). Elektrik motoru marşsız, gazla döner. Gaz 1,0'da
        # bırakılır; otopilot devreye girince kendi gazını yollar.
        engine_start.cmd(s, "set /controls/engines/engine[0]/throttle 1.0")
        time.sleep(5)
        rpm = engine_start.value_of(engine_start.cmd(s, "get /engines/engine[0]/rpm")) or 0.0
        ok = rpm >= eng["min_full_rpm"] and (eng["start"] == "electric" or engine_start.is_running(s))
        print(f"  tam gaz denemesi: {rpm:.0f} rpm")
        if ok:
            break
    s.close()
    print("  motor calisiyor" if ok else "  MOTOR CALISMADI / GUC VERMIYOR — gaz etkisiz olacak, ucusu q ile bitir")
    return ok


class CardLoss:
    """Kart kaybının durum makinesi (HIL'de gerçek kopma, SIL'de taklit).

    DOWN: kart yok, kumanda tezgâhtan (failsafe_ctl). ALIGN: kart geri geldi ama
    sıfırdan açıldı; otopilot kapalı tutulur, filtre hizalanır. OK: normal.
    """

    def __init__(self):
        self.state = LINK_OK
        self.last_ok_t = 0.0
        self.align_until = 0.0
        self.events = []   # kesinti başına sözlük: t_cut, t_back, t_engage, t_rec
        self.card_engaged = False
        self.cmd_dirty = True
        self.to_phase = 0   # kartın bildirdiği kalkış fazı

    def _went_down(self, t):
        self.state = LINK_DOWN
        self.card_engaged = False
        self.events.append({"t_cut": self.last_ok_t, "t_seen": t})
        print(f"  t={t:6.1f} s  KART KOPTU (son cevap t={self.last_ok_t:.2f} s) — "
              f"{FAILSAFE_S:.1f} s sonra kumanda tezgahta, kart araniyor")

    def _came_back(self, t, align_s, where):
        self.state = LINK_ALIGN
        self.align_until = t + align_s
        self.cmd_dirty = True
        self.events[-1]["t_back"] = t
        print(f"  t={t:6.1f} s  kart geri geldi ({where}), "
              f"kesinti {t - self.events[-1]['t_cut']:.1f} s — filtre {align_s:.0f} s hizalaniyor")

    def _maybe_engage(self, t, answered):
        if self.state == LINK_ALIGN and t >= self.align_until and answered:
            self.state = LINK_OK
            self.cmd_dirty = True
            if self.events:
                self.events[-1]["t_engage"] = t

    def failsafe(self, t):
        """Kart FAILSAFE_S'den uzun süredir kumanda vermiyor (kopuk, askıda ya da
        yeniden hizalanıyor)."""
        return self.state != LINK_OK or t - self.last_ok_t > FAILSAFE_S


class SilCard(CardLoss):
    """SIL'de kart kaybı taklidi (--kopma-sim). Kopukken otopilot adım atmaz;
    pencere bitince yeni bir ap_init ile sıfırdan açılır — kartın reset'teki
    hâli. Kablo çekmeden senaryoyu tekrar tekrar denemek için."""

    def __init__(self, windows):
        super().__init__()
        self.ap = Autopilot(AC.ap_config())
        self.windows = windows   # [(başlangıç, süre)]
        self.engaged_sent = False

    def _in_window(self, t):
        return any(t0 <= t < t0 + d for t0, d in self.windows)

    def service(self, t, align_s):
        if self.state != LINK_DOWN and self._in_window(t):
            self._went_down(t)
        elif self.state == LINK_DOWN and not self._in_window(t):
            self.ap = Autopilot(AC.ap_config())   # kart sıfırdan açıldı
            self.engaged_sent = False
            self._came_back(t, align_s, "SIL taklidi")
        self._maybe_engage(t, self.state != LINK_DOWN)

    def set_targets(self, alt, heading, airspeed, engaged, ctl0=(0.0, 0.0, 0.0, 0.0)):
        # engaged: mod (0 kapalı, 1 seyir, 2 kalkış); bool da olur.
        self.engaged_sent = int(engaged) if engaged and self.state == LINK_OK else 0
        self.ap.set_targets(alt, heading, airspeed, engaged=self.engaged_sent, ctl0=ctl0)

    def step(self, s, dt, t):
        if self.state == LINK_DOWN:
            return None
        out = self.ap.step(s, dt)
        self.last_ok_t = t
        self.card_engaged = bool(self.engaged_sent)
        self.to_phase = out.to_phase
        return out


class HilAutopilot(CardLoss):
    """Otopilotu kartta koşturur (HIL): sil.Autopilot ile aynı rol, ICD üzerinden.

    Her tikte sensör çerçevesi yollanır, kart aktüatörle ve hemen ardından
    telemetriyle (kestirim) cevaplar. Hedefler `command` çerçevesiyle, sensör
    çerçevesinin önüne eklenerek gider: değiştiğinde ve her 10 tikte bir (biri
    kaybolursa sonraki düzeltir).
    """
    CMD_EVERY = 10

    def __init__(self, port=None):
        super().__init__()
        from bridge.mcu_link import McuLink
        self.link = McuLink(port)
        self.cmd = icd.Command()
        self.frame = b""
        self.seq = 0
        # kayıt sütunları: card_ok, rtt_ms, card_compute_us, card_rx_errors
        self.ok, self.rtt_ms, self.comp_us, self.rx_err = -1, -1.0, -1.0, -1
        self.period_us, self.ap_us = -1.0, -1.0
        self.rtts, self.comps = [], []
        self.next_try = 0.0

    def service(self, t, align_s):
        """Her tikte: kopukken kartı arar; geri gelince yeniden hizalama başlar.
        Durum değişince ekrana yazar."""
        if self.state != LINK_DOWN and not self.link.connected:
            self._went_down(t)
        if self.state == LINK_DOWN and t >= self.next_try:
            self.next_try = t + RECONNECT_EVERY_S
            if self.link.reconnect():
                self._came_back(t, align_s, self.link.port)
        self._maybe_engage(t, self.ok == 1)

    def set_targets(self, alt, heading, airspeed, engaged, ctl0=(0.0, 0.0, 0.0, 0.0)):
        # Yeniden hizalanırken kart kapalı tutulur: sıfırdan açılmış filtreyle uçmasın.
        engaged = int(engaged) if engaged and self.state == LINK_OK else 0
        new = icd.Command(alt=alt, heading=heading, airspeed=airspeed, engaged=engaged)
        # ctl0 her tik değişir ama kart onu yalnız devreye giriş anında okur:
        # yalnız hedef/devreye alma değişince çerçeve "kirli" sayılır; giden her
        # çerçeve o anki kumandayı taşır (devreye alan çerçeve dahil).
        if new != dataclasses.replace(self.cmd, ctl0=new.ctl0):
            self.cmd_dirty = True
        self.cmd = dataclasses.replace(new, ctl0=tuple(float(x) for x in ctl0))

    def prepare(self, m, tick, corrupt=False):
        """Tikten ÖNCE: çerçeve hazırlanır, tik anında yalnız yazma yapılır.
        corrupt: sensör çerçevesinin son payload baytı bozulur (crc_error arızası);
        kart CRC hatası sayıp reddeder, cevap vermez, köprüde zaman aşımı olur."""
        frame = icd.encode(m)
        if corrupt:
            frame = frame[:-3] + bytes([frame[-3] ^ 0xFF]) + frame[-2:]
        if self.cmd_dirty or tick % self.CMD_EVERY == 0:
            frame = icd.encode(self.cmd) + frame
            self.cmd_dirty = False
        self.frame, self.seq = frame, m.seq

    def skip(self):
        """packet_loss: bu tikin paketi yollanmaz; kart o tik adım atmaz (paket = tik)."""
        self.ok, self.rtt_ms, self.comp_us, self.period_us, self.ap_us = 0, -1.0, -1.0, -1.0, -1.0
        return None, None

    def exchange(self, t):
        """Tik anında. (aktüatör|None, telemetri|None). Zaman aşımında çağıran
        son geçerli kumandayı korur."""
        if not self.link.connected:
            self.ok, self.rtt_ms, self.comp_us, self.period_us, self.ap_us = 0, -1.0, -1.0, -1.0, -1.0
            return None, None
        act, rtt = self.link.exchange_frame(self.frame, self.seq, PERIOD_S)
        if act is None:
            self.ok, self.rtt_ms, self.comp_us, self.period_us, self.ap_us = 0, -1.0, -1.0, -1.0, -1.0
            return None, None
        self.ok = 1
        self.rtt_ms = rtt * 1e3
        self.comp_us = act.compute_cyc / MCU_HZ * 1e6
        self.period_us = act.period_cyc / MCU_HZ * 1e6
        self.ap_us = act.ap_cyc / MCU_HZ * 1e6
        self.rx_err = act.rx_errors
        self.card_engaged = bool(act.status & icd.ActuatorStatus.ENGAGED)
        self.to_phase = (act.status >> 1) & 7
        self.last_ok_t = t
        self.rtts.append(self.rtt_ms)
        self.comps.append(self.comp_us)
        tm = self.link.wait_telemetry(self.seq, time.perf_counter() + TELEM_WAIT_S)
        return act, tm

    def close(self):
        self.link.close()


def set_high_priority():
    """Köprü sürecini Windows'ta HIGH_PRIORITY_CLASS'a alır (serbest koşum).
    REALTIME bilerek kullanılmaz: busy-wait eden süreç USB/girdi kesmelerini
    işleyen sistem iş parçacıklarını aç bırakabilir. Döner: "high" ya da "normal"."""
    if sys.platform != "win32":
        return "normal"
    import ctypes
    k = ctypes.windll.kernel32
    k.GetCurrentProcess.restype = ctypes.c_void_p
    ok = k.SetPriorityClass(ctypes.c_void_p(k.GetCurrentProcess()), 0x00000080)
    return "high" if ok else "normal"


def hdg_err_deg(est_yaw, tgt_yaw):
    return math.degrees((est_yaw - tgt_yaw + math.pi) % (2 * math.pi) - math.pi)


def recovered(e, tgt):
    """Otopilot kendi kestirimine göre hedefte ve kanatlar düz mü."""
    return (abs(e.alt - tgt[0]) < RECOVER_ALT_M and abs(hdg_err_deg(e.yaw, tgt[1])) < RECOVER_HDG_DEG
            and abs(math.degrees(e.roll)) < RECOVER_ROLL_DEG)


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
    ap_.add_argument("--ucak", default=aircraft.DEFAULT, choices=aircraft.names(),
                     help="ucak ayari: aircraft/<ad>.yaml (HIL'de firmware ayni ucakla derlenmis olmali)")
    ap_.add_argument("--hiz", type=float, default=None, help="hedef gosterge hava hizi [m/s] (varsayilan: ucak dosyasi)")
    ap_.add_argument("--irtifa-adim", type=float, default=40.0, help="+50 m adiminin zamani [s], <0 kapali")
    ap_.add_argument("--heading-adim", type=float, default=100.0, help="+30 derece adiminin zamani [s], <0 kapali")
    ap_.add_argument("--ariza-bias", type=float, default=-1.0,
                     help="roll jiroskobuna bias zamani [s], <0 kapali (ucusta b tusu)")
    ap_.add_argument("--ariza-bias-dps", type=float, default=GYRO_FAULT_DPS,
                     help="roll jiroskobuna eklenecek bias [°/s]")
    ap_.add_argument("--ariza-gps", type=float, default=-1.0,
                     help="10 s GPS kaybinin baslangici [s], <0 kapali (ucusta g tusu)")
    ap_.add_argument("--senaryo", help="senaryo dosyasi (tests/senaryolar/*.yaml): seed, sure ve olaylar oradan; "
                     "--irtifa-adim/--heading-adim/--ariza-* yok sayilir")
    ap_.add_argument("--hatirlat", default="",
                     help="HIL kart kaybi provasi: bu saniyelerde bip + 'SIMDI KABLOYU CEK' (or. 75,150)")
    ap_.add_argument("--kopma-sim", default="",
                     help="SIL: kart kaybi taklidi, baslangic:sure saniye (or. 70:5,150:1)")
    ap_.add_argument("--kopma-davranis", choices=("duz", "spiral"), default="duz",
                     help="kart yokken tezgah: duz = kanatlari duzler, spiral = aileron sabit, ucak spirale girer")
    ap_.add_argument("--spiral-ail", type=float, default=None,
                     help="spiral davranisinda sabit aileron (-1..1) (varsayilan: ucak dosyasi)")
    ap_.add_argument("--fg-reset", action="store_true",
                     help="ucustan once FlightGear'i baslangica dondur (yeniden acmadan)")
    ap_.add_argument("--gorunum", type=int, default=None, help="--fg-reset ile: FlightGear gorunum numarasi (2 = takip)")
    ap_.add_argument("--hazirlikta-duzle", action="store_true",
                     help="otopilot devreye girene kadar tezgah kanatlari duz tutar")
    ap_.add_argument("--konsol-kucult", action="store_true",
                     help="ucus baslayinca bu konsolu simge durumuna al (gosteri; q icin geri ac)")
    ap_.add_argument("--motor-yok", action="store_true", help="motoru calistirma (zaten calisiyorsa)")
    ap_.add_argument("--oncelik-normal", action="store_true",
                     help="kopru sureci normal oncelikte kossun (varsayilan HIGH; zamanlama karsilastirmasi icin)")
    ap_.add_argument("--mavlink-yok", action="store_true",
                     help="QGroundControl'e MAVLink yayinlama (varsayilan: UDP 14550'ye yayinlar)")
    ap_.add_argument("--kontrol", choices=["pid", "ag"], default="pid",
                     help="seyir kontrolcusu: pid (kaskad) ya da ag (pekistirmeli ogrenmeyle egitilmis sinir agi, "
                          "ayni kestirimle; control/nn_cruise.c)")
    ap_.add_argument("--kalkis", action="store_true",
                     help="pistten otonom kalkis: FG pistte acik olmali (start_fg.py --pist 03R); FG sifirlanir, "
                          "motor calistirilmaz, hizalamadan sonra kart kalkis moduna alinir, bitince seyre gecer")
    ap_.add_argument("--kalkis-emir", action="store_true",
                     help="--kalkis ile: hizalamadan sonra pistte bekle, kalkis yer istasyonunun KALK emriyle "
                          "(UDP 5602, {\"cmd\": \"takeoff\"})")
    ap_.add_argument("--kalkis-yukseklik", type=float, default=60.0,
                     help="kalkistan sonra seyir irtifasi: pistin bu kadar ustu [m]")
    ap_.add_argument("--gimbal", action="store_true",
                     help="canli telemetriyi UDP 5601'e de yolla (bridge/tools/gimbal_taklit.py gercek "
                          "tutumu gimbale verir; kart IMU firmware'inde olmali, yani yalniz SIL)")
    args = ap_.parse_args()
    if args.gimbal and args.hil:
        sys.exit("--gimbal yalniz SIL'de: kart ya otopilotu ya gimbali kosturur (ikisi birden bahar isi).")
    if args.kalkis:
        # Pistte telnet'ten gaz vermek (motor denemesi) pervane darbesiyle uçağı
        # fırlatır; tezgâhın düzleyicisi yerde anlamsız. Varsayılan adımlar kapalı.
        args.motor_yok = True
        args.hazirlikta_duzle = False
        args.fg_reset = True
        args.takeoff_req = not args.kalkis_emir
        if not args.senaryo:
            args.irtifa_adim = args.heading_adim = -1.0
    global AC
    AC = aircraft.load(args.ucak)
    if args.hiz is None:
        args.hiz = AC.flight["airspeed"]
    if args.spiral_ail is None:
        args.spiral_ail = AC.bench["spiral_ail"]
    print(f"ucak: {AC.name} (aircraft/{AC.name}.yaml), hedef hiz {args.hiz:.0f} m/s")
    if args.senaryo:
        sc = scn.load(args.senaryo)
        args.seed, args.sure = sc.seed, sc.duration
        print(f"senaryo: {sc.name} ({os.path.relpath(os.path.abspath(args.senaryo), REPO)}), "
              f"seed {sc.seed}, {sc.duration:.0f} s, {len(sc.events)} olay")
    else:
        sc = scn.from_args(args, GPS_LOST_S)
    args.senaryo_obj = sc
    bev = sc.bias_label()
    if bev is not None:
        args.ariza_bias_dps = bev.value   # grafik etiketi
    if args.hil:
        # Kart kazançlarını kendi derlemesinden alır; köprü uçağı ona söyleyemez.
        # Kartın gerçekten ne yüklü olduğunu bilemeyiz ama derleme ayarı farklıysa
        # neredeyse kesin yanlış uçağın kazançlarıyla uçuluyor.
        fw = firmware_aircraft()
        if fw != AC.name:
            raise SystemExit(f"HATA: firmware/platformio.ini custom_aircraft = {fw}, ucus --ucak {AC.name}. "
                             f"Birini degistir (firmware'i yeniden derleyip yukle).")

    check_fg_aircraft()
    fg = FgLink()
    if args.fg_reset:
        fg_reset(args.gorunum, on_ground=args.kalkis)
    level = None
    if args.hazirlikta_duzle:
        level = PreLevel(fg)
        level.start()
    if not args.motor_yok:
        start_engine()

    suite = SensorSuite(args.seed)
    # Kart da aynı ayarla açılır (firmware: ap_default_config + aircraft_config).
    align_s = AC.ap_config().align_time + 1.0
    if args.hil:
        ap = HilAutopilot(args.port)
        print(f"kart: {ap.link.port} — otopilot KARTTA (HIL)")
    else:
        windows = [tuple(float(v) for v in w.split(":")) for w in args.kopma_sim.split(",") if w.strip()]
        ap = SilCard(windows)
    if args.kopma_davranis == "spiral":
        print(f"Kart yokken tezgah ucagi spirale sokar (aileron {args.spiral_ail:+.2f} sabit).")
    telem = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        cmd_sock.bind(CMD_ADDR)
        cmd_sock.setblocking(False)
    except OSError:     # başka bir köprü açık; emirsiz devam
        print(f"UYARI: yer istasyonu emir portu {CMD_ADDR[1]} kullanimda, emir alinmayacak")
        cmd_sock.close()
        cmd_sock = None
    # QGC dinlemiyorsa UDP paketleri sessizce kaybolur; zararı yok.
    mav = None if args.mavlink_yok else MavPublisher()
    mav_us = []
    rows = []
    skipped = 0
    stale_ticks = 0
    engaged = False
    tgt = [0.0, 0.0, args.hiz]
    fault = 0
    # Paket kaybı / bozuk CRC seçimi kendi akışından: her tikte iki
    # sayı çekilir, arıza olsun olmasın, ki dizisi arızadan bağımsız kalsın.
    pkt_rng = np.random.default_rng([args.seed, PKT_STREAM])
    cmd_hist = collections.deque(maxlen=MAX_DELAY_TICKS + 1)   # packet_delay: kartın son kumandaları
    stuck_val = {}          # actuator_stuck: yüzey -> kilitlendiği değer
    exc_hold = {}           # excitation: yüzey -> açık döngüde tutulan trim
    exc_add = [0.0] * 4     # excitation: bu tik trime eklenen (kayıt: exc_*)
    warn_t = 0.0
    reminders = sorted(float(x) for x in args.hatirlat.split(",") if x.strip())
    try:
        if level is not None:
            level.stop()
        st = wait_fg(fg)
        if args.kalkis:
            gs = math.hypot(st["v_north_fps"], st["v_east_fps"]) * 0.3048
            if gs > 0.5 or st["altitude_ft"] < 0:
                raise SystemExit(f"HATA: ucak pistte durmuyor (yer hizi {gs:.1f} m/s). FG'yi --pist ile ac.")
        print(f"Ucus basliyor. seed={args.seed}. Ilk {align_s:.0f} s filtre hizalaniyor, otopilot kapali. "
              f"Bitirmek icin bu pencerede q. Ariza: b = gyro bias, g = GPS kaybi.")
        if args.konsol_kucult:
            minimize_console()
        gc.disable()
        args.oncelik = "normal" if args.oncelik_normal else set_high_priority()
        t0 = time.perf_counter()
        next_t = t0 + PERIOD_S
        tick = 0
        ctl = (0.0, 0.0, 0.0, 0.0)
        last_new = time.perf_counter()
        last_phase = 0
        waiting_said = False
        # Pistin gerçek irtifası (ekrana yükseklik yazmak için; kart bunu bilmez).
        alt_rwy = truth_from_fg(st).alt_m if args.kalkis else None
        while args.sure <= 0 or tick * PERIOD_S < args.sure:
            now = time.perf_counter()
            n_skip = 0
            if now > next_t:
                miss = math.floor((now - next_t) / PERIOD_S) + 1
                skipped += miss
                n_skip = miss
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
            flt = sc.faults(t)
            if flt.mask != fault:
                report_fault_change(t, fault, flt, ctl)
                fault = flt.mask
            suite.gyro_fault = flt.gyro_bias
            suite.gps_lost = flt.gps_lost
            suite.imu_frozen = flt.imu_frozen
            suite.gyro_limit = flt.gyro_limit
            m = suite.step(tr, tick)
            # Köprü ↔ kart arızası: bu tikin paketi hiç gitmez (kayıp) ya da bozuk gider (CRC).
            u_loss, u_crc = pkt_rng.random(2)
            inj = INJ_NONE
            if u_loss * 100.0 < flt.loss_pct:
                inj = INJ_DROP
            elif u_crc * 100.0 < flt.crc_pct:
                inj = INJ_CRC
            if args.hil:
                ap.service(t, align_s)
                ap.prepare(m, tick, corrupt=inj == INJ_CRC)
            else:
                ap.service(t, align_s)
                # SIL'de CRC yok: bozuk çerçeve kartta reddedilirdi, burada kayıpla aynı.
                out = None if inj else ap.step(sensors_from_icd(m), PERIOD_S, t)
                if out is None:
                    e, roll_cmd, pitch_cmd, cmd = None, math.nan, math.nan, None
                else:
                    e, roll_cmd, pitch_cmd = out.est, out.roll_cmd, out.pitch_cmd
                    cmd = (out.aileron, out.elevator, out.rudder, out.throttle) if ap.card_engaged else None

            while time.perf_counter() < next_t:
                pass
            t_tick = time.perf_counter() - t0
            next_t += PERIOD_S

            if args.hil:
                act, e = ap.skip() if inj == INJ_DROP else ap.exchange(t)
                roll_cmd, pitch_cmd = (e.roll_cmd, e.pitch_cmd) if e is not None else (math.nan, math.nan)
                # Kart devrede değilse (command henüz ulaşmadı) yüzeyleri nötr
                # yollar; o kumandayı FG'ye iletmeyiz. Zaman aşımında da son
                # geçerli kumanda korunur.
                cmd = None
                if act is not None and ap.card_engaged:
                    cmd = (act.aileron, act.elevator, act.rudder, act.throttle)
            # packet_delay: kartın kumandası FG'ye N tik geç ulaşır (taşıma gecikmesi).
            # Kumandasız tikler (None) de sıraya girer: gecikmeli hat onları da taşır.
            cmd_hist.append(cmd)
            if flt.delay_ms > 0:
                n = min(int(round(flt.delay_ms / (PERIOD_S * 1e3))), MAX_DELAY_TICKS)
                cmd = cmd_hist[-1 - n] if len(cmd_hist) > n else None
            if cmd is not None:
                ctl = cmd
            elif engaged and ap.failsafe(t):
                # Kart yok: kumanda tezgâhta (otopilotun değil). duz: emniyet
                # pilotu kanatları düzler; spiral: kontrolsüz uçağın kötü hâli,
                # aileron sabit. Elevator ve gaz son değerinde.
                ail = args.spiral_ail if args.kopma_davranis == "spiral" else 0.0
                ctl = (ail, ctl[1], 0.0, ctl[3])
            # actuator_stuck: yüzey kilitlendiği andaki değerde kalır. Kayıttaki ail/ele/rud/thr
            # FG'ye gidendir (yüzeyin gerçek hâli); kartın o yüzey için istediği görünmez.
            for i in list(stuck_val):
                if i not in flt.stuck:
                    del stuck_val[i]
            if flt.stuck:
                c = list(ctl)
                for i in flt.stuck:
                    c[i] = stuck_val.setdefault(i, ctl[i])
                ctl = tuple(c)
            # excitation (sistem tanılama): yüzey başladığı andaki değerde açık
            # döngüde tutulur, üstüne bilinen sinyal eklenir. Kayıttaki ail/ele/...
            # FG'ye giden toplamdır; exc_* eklenen kısım.
            exc_now = sc.excitation(t) if engaged else {}
            for i in list(exc_hold):
                if i not in exc_now:
                    del exc_hold[i]
                    print(f"  t={t:6.1f} s  tanilama sinyali bitti: {list(scn.SURFACES)[i]}, otopilot geri aldi")
            exc_add = [0.0] * 4
            if exc_now:
                c = list(ctl)
                for i, u in exc_now.items():
                    if i not in exc_hold:
                        exc_hold[i] = ctl[i]
                        print(f"  t={t:6.1f} s  tanilama sinyali: {list(scn.SURFACES)[i]} trimde {ctl[i]:+.3f}, acik dongu")
                    lo = 0.0 if i == scn.SURFACES["throttle"] else -1.0
                    c[i] = min(max(exc_hold[i] + u, lo), 1.0)
                    exc_add[i] = c[i] - exc_hold[i]
                ctl = tuple(c)
            if engaged:
                fg.send_controls(*ctl)
            elif level is not None:
                # Tezgâhın kumandası da `ctl`e yazılır: devreye girişte karta
                # "uçağa şu an giden kumanda" olarak gider (sarsıntısız devralma)
                # ve kayıttaki ail/ele/rud/thr FG'ye gideni gösterir.
                ctl = level_cmd(tr)
                fg.send_controls(*ctl)

            # Senaryo: hedefler ve devreye alma (kestirim yoksa — telemetri
            # kayıp — bu tik atlanır).
            if e is None:
                pass
            elif not engaged and t >= align_s and args.kalkis and not args.takeoff_req:
                if not waiting_said:
                    waiting_said = True
                    print(f"  t={t:6.1f} s  filtre hizalandi, ucak pistte: KALK emri bekleniyor (yer istasyonu)")
            elif not engaged and t >= align_s and args.kalkis:
                # Kalkış: kart pist yönünü ve irtifasını bu anki kestiriminden
                # yakalar; buradaki hedefler kalkıştan sonraki seyir içindir.
                tgt = [e.alt + args.kalkis_yukseklik, e.yaw, args.hiz]
                engaged = MODE_TAKEOFF
                print(f"  t={t:6.1f} s  KALKIS emri: pist yonu {math.degrees(e.yaw):.0f}° (kestirim), "
                      f"sonra seyir: pistin {args.kalkis_yukseklik:.0f} m ustu, {args.hiz:.0f} m/s")
            elif not engaged and t >= align_s:
                tgt = [e.alt, e.yaw, args.hiz]
                engaged = MODE_NN if args.kontrol == "ag" else True
                print(f"  t={t:6.1f} s  otopilot devrede ({'sinir agi' if args.kontrol == 'ag' else 'kaskad PID'}): irtifa {e.alt:.0f} m, heading {math.degrees(e.yaw):.0f}°, "
                      f"hiz {args.hiz:.0f} m/s")
            if ap.to_phase != last_phase:
                print(f"  t={t:6.1f} s  kalkis fazi: {TO_PHASES[ap.to_phase]}  (hava hizi {tr.airspeed:.1f} m/s, "
                      f"pistten {tr.alt_m - alt_rwy:.1f} m)" if alt_rwy is not None else "")
                last_phase = ap.to_phase
            if e is not None and engaged:
                sc.apply_targets(t, tgt, spd_range=AC.flight.get("airspeed_range"))
            # Motor koruması: devredeyken gaz tamda ve hız düşükse motor güç
            # vermiyor (LTAC karışım tuzağı); prova geçersiz olur. 5 s'de bir uyarır.
            taking_off = ap.to_phase not in (0, 5)
            if engaged and not taking_off and ctl[3] > 0.95 and tr.airspeed < AC.flight["low_speed_warn"] and t >= warn_t:
                warn_t = t + 5.0
                print(f"\n  !!!!! t={t:6.1f} s  MOTOR GUC VERMIYOR: gaz {ctl[3]:.2f}, hiz {tr.airspeed:.1f} m/s "
                      f"— provayi durdur (q), FG'yi yeniden ac !!!!!\n")
            # ctl: bu tikte FG'ye giden kumanda (devralmada integral önyüklemesi).
            ap.set_targets(*tgt, engaged=engaged, ctl0=ctl)

            # Kart kaybından toparlanma (ekrana; aynı ölçüt raporda kayıttan).
            if ap.events and "t_engage" in ap.events[-1] and "t_rec" not in ap.events[-1]:
                ev = ap.events[-1]
                if e is not None and ap.card_engaged and recovered(e, tgt):
                    ev.setdefault("t_hold", t)
                    if t - ev["t_hold"] >= RECOVER_HOLD_S:
                        ev["t_rec"] = ev["t_hold"]
                        print(f"  t={t:6.1f} s  TOPARLANDI: devreye giristen {ev['t_rec'] - ev['t_engage']:.1f} s, "
                              f"kopmadan {ev['t_rec'] - ev['t_cut']:.1f} s sonra")
                else:
                    ev.pop("t_hold", None)
                if "t_engage" in ev and not ev.get("said"):
                    ev["said"] = True
                    print(f"  t={t:6.1f} s  otopilot yeniden devrede (kesintiden onceki hedeflerle: "
                          f"irtifa {tgt[0]:.0f} m, heading {math.degrees(tgt[1]):.0f}°)")

            card = (ap.ok, ap.rtt_ms, ap.comp_us, ap.rx_err) if args.hil else (-1, -1.0, -1.0, -1)
            est = est_values(e, roll_cmd, pitch_cmd)
            rows.append([tick, now - t0, st["t_sim"], *tr.gyro, *m.gyro, *tr.accel, *m.accel,
                         *tr.mag, *m.mag, tr.baro_pa, m.baro_pa, tr.pitot_pa, m.pitot_pa,
                         tr.lat_deg, tr.lon_deg, tr.alt_m, m.gps_lat_e7 * 1e-7, m.gps_lon_e7 * 1e-7, m.gps_alt_m,
                         *np.degrees(tr.euler), tr.airspeed, *card,
                         m.imu_t_us, m.mag_t_us, m.baro_t_us, m.pitot_t_us, m.gps_t_us, m.valid,
                         *est[:9], *ctl, *est[9:], *tgt, int(engaged), fault,
                         ap.state, inj,
                         *((ap.period_us, ap.ap_us) if args.hil else (-1.0, -1.0)), t_tick, n_skip,
                         ap.to_phase, *exc_add])

            if mav is not None:
                t_mav = time.perf_counter()
                rates = None if e is None else [m.gyro[i] - e.gyro_bias[i] for i in range(3)]
                mav.update(tick, e, rates, m, ctl[3], engaged and ap.state == LINK_OK)
                mav_us.append((time.perf_counter() - t_mav) * 1e6)

            if tick % 2 == 0:
                payload = json.dumps({
                    "t": t,
                    "p": [math.degrees(tr.gyro[0]), math.degrees(m.gyro[0])],
                    "az": [tr.accel[2] / G0, m.accel[2] / G0],
                    "alt": [tr.alt_m, isa_altitude(m.baro_pa), m.gps_alt_m, isa_altitude(tr.baro_pa)],
                    "ias": [tr.airspeed, math.sqrt(max(m.pitot_pa, 0.0) * 2 / RHO0)],
                    "roll": math.degrees(tr.euler[0]), "pitch": math.degrees(tr.euler[1]),
                    "ok": card[0], "rtt": card[1], "comp": card[2],
                    "lost": ap.link.timeouts if args.hil else 0, "link": ap.state, "skipped": skipped, "seed": args.seed,
                    # demo_view: gerçek ↔ kestirim ↔ hedef, kumanda (SI; açılar derece)
                    "hdg": math.degrees(tr.euler[2]),
                    "est": [math.degrees(est[0]), math.degrees(est[1]), math.degrees(est[2]), est[3], est[5]],
                    "roll_cmd": math.degrees(est[9]),
                    "tgt": [tgt[0], math.degrees(tgt[1]), tgt[2]],
                    "ctl": list(ctl), "engaged": bool(engaged), "hil": bool(args.hil),
                    "fg_frozen": stale_ticks, "kablo": reminders[0] if reminders else None,
                    # gcs/: senaryo adı, süre, arıza maskesi, uçak
                    "sc": sc.name, "sure": args.sure, "fault": fault, "ucak": AC.name,
                    "to_phase": ap.to_phase,
                    # Pistte hizalanmış, KALK emri bekliyor (yer istasyonu düğmeyi açar).
                    "kalkis_bekliyor": bool(args.kalkis and not engaged and t >= align_s),
                }).encode()
                telem.sendto(payload, TELEM_ADDR)
                if args.gimbal:
                    telem.sendto(payload, GIMBAL_ADDR)
            if reminders and t >= reminders[0]:
                reminders.pop(0)
                import winsound
                winsound.MessageBeep()  # bloklamaz
                print(f"\n  ===== t={t:6.1f} s  SIMDI: KABLOYU CEK (birkac s sonra geri tak) "
                      f"ya da RESET tusuna bas =====\n")
            tick += 1
            if cmd_sock is not None and tick % 5 == 0 and gcs_commands(cmd_sock, sc, t, args):
                print(f"  t={t:6.1f} s  yer istasyonu: ucusu bitir")
                break
            if tick % 25 == 0 and msvcrt.kbhit():
                key = msvcrt.getwch().lower()
                if key == "q":
                    break
                if key == "b" and sc.bias_label() is None:
                    sc.events.append(scn.Event(tick * PERIOD_S, "gyro_bias", args.ariza_bias_dps, "roll"))
                elif key == "g" and not fault & FAULT_GPS:
                    sc.events.append(scn.Event(tick * PERIOD_S, "gps_loss", duration=GPS_LOST_S))
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        gc.enable()
        # Canlı pencereye "uçuş bitti". Süre aşımıyla anlaşılmaz: FG donmasında da yayın kesiliyor.
        recs = [ev["t_rec"] - ev["t_cut"] for ev in ap.events if "t_rec" in ev]
        telem.sendto(json.dumps({"bitti": True, "toparlanma": recs}).encode(), TELEM_ADDR)
        if args.gimbal:
            telem.sendto(json.dumps({"bitti": True}).encode(), GIMBAL_ADDR)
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
        report(rows, args, skipped, stale_ticks, ap if args.hil else None, ap.events)


def report_fault_change(t, old, flt, ctl):
    """Arıza başlayınca/bitince ekrana (kosucu ve yer istasyonu günlüğü)."""
    for bit, name in scn.FAULT_NAMES.items():
        if flt.mask & bit and not old & bit:
            detail = {
                scn.FAULT_BIAS: ", ".join(f"{n} {math.degrees(v):+.1f} °/s"
                                          for n, v in zip(scn.AXES, flt.gyro_bias) if v),
                scn.FAULT_SATURATION: f"±{math.degrees(flt.gyro_limit):.0f} °/s",
                scn.FAULT_STUCK: ", ".join(f"{n} {ctl[i]:+.3f}" for n, i in scn.SURFACES.items() if i in flt.stuck),
                scn.FAULT_PKT_LOSS: f"%{flt.loss_pct:g}",
                scn.FAULT_PKT_DELAY: f"{flt.delay_ms:g} ms",
                scn.FAULT_CRC: f"%{flt.crc_pct:g}",
            }.get(bit, "")
            print(f"  t={t:6.1f} s  ARIZA: {name} {detail}".rstrip())
        elif old & bit and not flt.mask & bit:
            print(f"  t={t:6.1f} s  ariza bitti: {name}")


def gcs_commands(sock, sc, t, args):
    """Yer istasyonundan gelen emirleri senaryoya olay olarak ekler. "stop" gelirse True.

    {"cmd": "altitude_step" | "heading_step" | "airspeed_step", "value": x}
    {"cmd": "gyro_bias", "value": °/s, "axis": "roll"}   {"cmd": "gps_loss", "duration": s}
    {"cmd": "stop"}   {"cmd": "takeoff"} (--kalkis --kalkis-emir: pistte bekleyen uçağı kaldırır)
    """
    while True:
        try:
            raw = sock.recv(1024)
        except (BlockingIOError, ConnectionResetError):
            return False
        try:
            d = json.loads(raw)
            k = d["cmd"]
            if k == "stop":
                return True
            if k == "takeoff":
                if getattr(args, "kalkis", False) and not args.takeoff_req:
                    args.takeoff_req = True
                    print(f"  t={t:6.1f} s  yer istasyonu emri: KALK")
                else:
                    print(f"  t={t:6.1f} s  yer istasyonu: KALK emri yok sayildi (pistte bekleyen ucak yok)")
                continue
            if k in scn.TARGET_EVENTS:
                ev = scn.Event(t, k, float(d["value"]))
            elif k == "gyro_bias":
                ev = scn.Event(t, k, float(d.get("value", args.ariza_bias_dps)), d.get("axis", "roll"))
            elif k == "gps_loss":
                ev = scn.Event(t, k, duration=float(d.get("duration", GPS_LOST_S)))
            elif k in scn.FAULT_EVENTS:
                axis = d.get("axis", "aileron" if k == "actuator_stuck" else "roll")
                ev = scn.Event(t, k, float(d.get("value", 0.0)), axis, float(d.get("duration", 0.0)))
            else:
                raise ValueError(k)
        except (ValueError, KeyError, TypeError) as exc:
            print(f"  t={t:6.1f} s  yer istasyonu: gecersiz emir ({exc})")
            continue
        sc.events.append(ev)
        what = {"gps_loss": f"{ev.duration:g} s", "gyro_bias": f"{ev.value:+g} °/s {ev.axis}",
                "imu_freeze": f"{ev.duration:g} s", "actuator_stuck": f"{ev.axis} {ev.duration:g} s",
                }.get(k, f"{ev.value:g}" + (f", {ev.duration:g} s" if ev.duration else ""))
        print(f"  t={t:6.1f} s  yer istasyonu emri: {k} {what}")


def report(rows, args, skipped, stale_ticks, hil=None, events=()):
    mode = "hil" if hil else "sil"
    data_dir = os.path.join(REPO, "data", mode)
    os.makedirs(data_dir, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base = os.path.join(data_dir, f"{mode}_seed{args.seed}_{stamp}")
    with open(base + ".csv", "w", newline="") as f:
        sc = args.senaryo_obj
        olaylar = json.dumps([{k: v for k, v in vars(ev).items() if k != "done"} for ev in sc.events],
                             separators=(",", ":"))
        f.write(f"# seed={args.seed} tick_hz={TICK_HZ} mod={mode} ucak={args.ucak} hiz={args.hiz} "
                f"senaryo={sc.name} kontrol={args.kontrol} olaylar={olaylar} fg_donma_tik={stale_ticks} oncelik={getattr(args, 'oncelik', 'normal')} "
                f"params=bridge/sensors/params.yaml\n")
        w = csv.writer(f)
        w.writerow(COLS)
        w.writerows(rows)
    a = np.array(rows, dtype=float)
    inj = a[:, COLS.index("inj")]
    if inj.any():
        print(f"\nkopru->kart arizasi: yollanmayan paket {int((inj == INJ_DROP).sum())}, "
              f"bozuk CRC'li paket {int((inj == INJ_CRC).sum())}")
    print(f"\n{len(a)} tik, atlanan {skipped}, FlightGear donmasinda beklenen {stale_ticks} tik "
          f"({stale_ticks * PERIOD_S:.1f} s)")
    if hil:
        r, cu = np.array(hil.rtts), np.array(hil.comps)
        print(f"kart: cevap {len(r)}, zaman asimi {hil.link.timeouts}, gec gelen {hil.link.late}")
        if len(r):
            print(f"  gidis-donus medyan {np.median(r):.2f} / p99 {np.percentile(r, 99):.2f} / max {r.max():.2f} ms")
            print(f"  kart hesap (cerceve tamam -> aktuator hazir) medyan {np.median(cu):.1f} / "
                  f"max {cu.max():.1f} us")
    if events:
        outage_report(a, events, base + "_kesinti.txt")
    plot(a, args.seed, base + ".png", mode, args.ariza_bias_dps)
    print(f"kayit: {os.path.relpath(base, REPO)}.csv / .png")


def outage_report(a, events, path):
    """Kart kaybı başına: kesinti, yeniden hizalama, toparlanma süreleri ve
    kesinti boyunca GERÇEK durumun (FlightGear) hedeften en büyük sapması."""
    c = {k: i for i, k in enumerate(COLS)}
    t = a[:, c["tick"]] * PERIOD_S
    true_alt = isa_altitude(a[:, c["baro_true_pa"]])
    lines = [f"Kart kaybi: {len(events)} olay. Toparlanma olcutu (kestirime gore, hedefe): "
             f"|irtifa| < {RECOVER_ALT_M} m, |heading| < {RECOVER_HDG_DEG}°, |roll| < {RECOVER_ROLL_DEG}°, "
             f"{RECOVER_HOLD_S} s kesintisiz. Emniyet pilotu {FAILSAFE_S} s sonra."]
    for i, ev in enumerate(events, 1):
        t_cut = ev["t_cut"]
        t_end = ev.get("t_rec", ev.get("t_engage", t[-1]))
        w = (t >= t_cut) & (t <= t_end)
        # Hedef kestirim çerçevesinde (basınç irtifası); gerçek basınç irtifasıyla
        # kıyaslamak aynı çerçeve. Heading için gerçek-hedef farkına ~5° mag artığı da girer.
        tgt_alt = a[w, c["tgt_alt"]]
        d_alt = true_alt[w] - tgt_alt
        hdg = np.array([hdg_err_deg(math.radians(h), g) for h, g in zip(a[w, c["heading"]], a[w, c["tgt_hdg"]])])
        roll = a[w, c["roll"]]

        def fmt(k, ref):
            return f"{ev[k] - ref:5.1f} s" if k in ev else "  yok"
        lines.append(
            f"  {i}. kopma t={t_cut:.1f} s | kart geri: +{fmt('t_back', t_cut)} | yeniden devrede: +{fmt('t_engage', t_cut)}"
            f" | toparlandi: +{fmt('t_rec', t_cut)}"
            + (f" (devreden {ev['t_rec'] - ev['t_engage']:.1f} s)" if "t_rec" in ev else ""))
        if "t_engage" in ev:
            we = (t >= ev["t_engage"]) & (t <= t_end)
            if we.any() and (np.ptp(a[we, c["tgt_alt"]]) > 0 or np.ptp(a[we, c["tgt_hdg"]]) > 0):
                lines.append("     DIKKAT: toparlanma penceresine senaryo adimi dustu; sure ve sapma "
                             "kart kaybindan degil adimdan da geliyor")
        if w.any():
            lines.append(f"     kopmadan toparlanmaya gercek sapma: irtifa {d_alt.min():+.1f}…{d_alt.max():+.1f} m, "
                         f"heading en fazla {np.abs(hdg).max():.1f}°, yatis {roll.min():+.1f}…{roll.max():+.1f}°")
        if "t_engage" in ev:
            # Devralma anındaki hâl ve dalıştan çıkış: devralmadan sonraki en alçak
            # nokta (kontrol geri geldikten sonra irtifa kaybının durduğu an).
            k = int(np.argmax(t >= ev["t_engage"]))
            we = (t >= ev["t_engage"]) & (t <= ev.get("t_rec", t[-1]))
            j = np.flatnonzero(we)[np.argmin(true_alt[we])]
            lines.append(
                f"     devralma aninda gercek: yatis {a[k, c['roll']]:+.1f}°, burun {a[k, c['pitch']]:+.1f}°, "
                f"irtifa {true_alt[k] - a[k, c['tgt_alt']]:+.1f} m, hiz {a[k, c['airspeed']]:.1f} m/s | "
                f"kestirim hatasi yatis {math.degrees(a[k, c['est_roll']]) - a[k, c['roll']]:+.1f}°, "
                f"burun {math.degrees(a[k, c['est_pitch']]) - a[k, c['pitch']]:+.1f}°")
            lines.append(f"     dalistan cikis: en alcak nokta hedefin {true_alt[j] - a[j, c['tgt_alt']]:+.1f} m, "
                         f"devralmadan {t[j] - ev['t_engage']:.1f} s sonra")
    txt = "\n".join(lines)
    print(txt)
    with open(path, "w", encoding="utf-8") as f:
        f.write(txt + "\n")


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
    # Diğer arıza türleri: her biri kendi renginde bant.
    others = [(scn.FAULT_IMU_FREEZE, "#2b6cb0"), (scn.FAULT_SATURATION, "#319795"), (scn.FAULT_STUCK, "#dd6b20"),
              (scn.FAULT_PKT_LOSS, "#718096"), (scn.FAULT_PKT_DELAY, "#b7791f"), (scn.FAULT_CRC, "#9b2c2c")]
    for bit, color in others:
        on = np.r_[False, (fault & bit) > 0, False]
        edges = np.flatnonzero(np.diff(on.astype(int)))
        for i, (k0, k1) in enumerate(zip(edges[::2], edges[1::2])):
            for x in ax:
                x.axvspan(t[k0], t[k1 - 1], color=color, alpha=0.12,
                          label=f"ariza: {scn.FAULT_NAMES[bit]}" if i == 0 and x is ax[0] else None)
    # Kart kaybı: kopuk (kırmızı) ve yeniden hizalama (sarı) bantları.
    link = a[:, c["link"]].astype(int)
    for state, color, name in ((LINK_DOWN, "#e53e3e", "kart kopuk"), (LINK_ALIGN, "#d69e2e", "kart yeniden hizalaniyor")):
        on = np.r_[False, link == state, False]
        edges = np.flatnonzero(np.diff(on.astype(int)))
        for i, (k0, k1) in enumerate(zip(edges[::2], edges[1::2])):
            for x in ax:
                x.axvspan(t[k0], t[k1 - 1], color=color, alpha=0.18,
                          label=name if i == 0 and x is ax[0] else None)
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
