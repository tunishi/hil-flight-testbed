"""
QGroundControl'e MAVLink telemetri yayını.

QGC varsayılan olarak UDP 14550'yi dinler ve oradan gelen araca kendiliğinden
bağlanır; ayar gerekmez. QGC'nin seri port otomatik bağlantısı kapatılmalı
(Application Settings > General > AutoConnect: yalnız UDP): kart 0483:5740
olarak görünür, QGC portu kaparsa köprü açamaz (Karar 9: yer istasyonu kartın
portunu paylaşmaz).

Bu projede QGC yalnız izleme ekranıdır (Karar 9); komutlar köprüden ve yer
istasyonundan gelir. Yine de QGC bağlanınca araca standart sorular sorar ve
cevap alamazsa hata penceresi açar. poll() bunların en küçük cevaplarını verir:
  PARAM_REQUEST_LIST/READ   -> tek parametre (SYSID_THISMAV)
  AUTOPILOT_VERSION isteği  -> sürüm mesajı (MAVLink 2 yeteneği) + ACK
  MISSION_REQUEST_LIST      -> 0 öge (görev, geofence, rally)
  diğer COMMAND_LONG        -> ACK UNSUPPORTED (komut kabul edilmez)

Mesajlar ve oranları (100 Hz tikten bölmeyle):
  HEARTBEAT            1 Hz   sabit kanat; otopilot devredeyken "armed"
  ATTITUDE            25 Hz   yapay ufuk — kartın tutum kestirimi
  VFR_HUD             10 Hz   hava hızı, irtifa, tırmanış — kestirim
  GLOBAL_POSITION_INT 10 Hz   harita — konum GPS SENSÖRÜNÜN ham çıktısı
  GPS_RAW_INT          5 Hz   GPS durumu

Konum kestirim değildir: tamamlayıcı filtre yatay konum kestirmez (Karar 3);
haritadaki iz GPS modelinin hatalarını (gecikme, yavaş kayma) olduğu gibi
taşır. Tutum, irtifa, dikey hız ve hava hızı kartın (SIL'de DLL'in) kendi
kestirimidir.
"""
import math
import socket

from pymavlink.dialects.v20 import common as mav

QGC_ADDR = ("127.0.0.1", 14550)
TICK_HZ = 100

# Oran bölenleri (tik)
EVERY_HEARTBEAT = 100
EVERY_ATTITUDE = 4
EVERY_HUD = 10
EVERY_POSITION = 10
EVERY_GPS = 20


class MavPublisher:
    """update() her tikte çağrılır; hangi mesajın gideceğine tik sayısından karar verir."""

    def __init__(self, addr=QGC_ADDR, sysid=1, compid=1, sink=None):
        # sink: test için bayt toplayan bir fonksiyon; verilmezse UDP.
        self.addr = addr
        self.sock = None
        if not sink:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setblocking(False)
        self.sink = sink
        self.mav = mav.MAVLink(self, srcSystem=sysid, srcComponent=compid)
        self.rx = mav.MAVLink(None)   # QGC'den gelenleri çözmek için ayrı çözücü
        self.home_alt = None
        self.home_set = False
        self.rx_counts = {}           # QGC'den gelen mesaj türleri (teşhis için)

    # pymavlink, MAVLink nesnesine verilen "dosyanın" write() metodunu çağırır.
    def write(self, buf):
        if self.sink:
            self.sink(bytes(buf))
        else:
            self.sock.sendto(buf, self.addr)

    def close(self):
        if self.sock:
            self.sock.close()

    def update(self, tick, est, rates, gps, throttle, engaged):
        """
        tick     : köprünün tik sayacı (100 Hz)
        est      : roll, pitch, yaw, alt, vz, airspeed alanları olan kestirim
                   (kartın telemetrisi ya da DLL çıktısı); None ise yalnız heartbeat
        rates    : bias'tan arındırılmış açısal hız p, q, r [rad/s]
        gps      : icd.Sensor (gps_lat_e7, gps_lon_e7, gps_alt_m, gps_vel_ned, gps_fix)
        throttle : 0..1
        engaged  : otopilot devrede mi
        """
        t_ms = int(tick * 1000 / TICK_HZ) & 0xFFFFFFFF
        self.poll()
        if tick % EVERY_HEARTBEAT == 0:
            self._heartbeat(engaged)
        if est is None:
            return
        # Göreli irtifanın sıfırı: otopilotun devreye girdiği an (QGC'de +50 m
        # adımı +50 olarak okunsun). Devreye girmeden önce o anki irtifa.
        if self.home_alt is None or (engaged and not self.home_set):
            self.home_alt = est.alt
            self.home_set = engaged
        yaw = est.yaw % (2 * math.pi)
        hdg_deg = math.degrees(yaw)
        vn, ve, vd = gps.gps_vel_ned
        gs = math.hypot(vn, ve)

        if tick % EVERY_ATTITUDE == 0:
            # MAVLink yaw'ı -pi..pi ister
            self.mav.attitude_send(t_ms, est.roll, est.pitch, yaw if yaw <= math.pi else yaw - 2 * math.pi,
                                   rates[0], rates[1], rates[2])
        if tick % EVERY_HUD == 0:
            self.mav.vfr_hud_send(est.airspeed, gs, int(round(hdg_deg)) % 360,
                                  int(round(throttle * 100)), est.alt, est.vz)
        if tick % EVERY_POSITION == 0:
            self.mav.global_position_int_send(
                t_ms, gps.gps_lat_e7, gps.gps_lon_e7,
                int(gps.gps_alt_m * 1000),                    # MSL [mm], GPS
                int((est.alt - self.home_alt) * 1000),        # devreye alma yerine göre [mm], baro kestirimi
                int(vn * 100), int(ve * 100), int(vd * 100),  # [cm/s]
                int(hdg_deg * 100) % 36000)
        if tick % EVERY_GPS == 0:
            cog = int(math.degrees(math.atan2(ve, vn)) % 360 * 100) if gs > 0.5 else 0xFFFF
            fix = mav.GPS_FIX_TYPE_3D_FIX if gps.gps_fix >= 3 else mav.GPS_FIX_TYPE_NO_FIX
            # eph/epv ve uydu sayısı modellenmiyor: MAVLink'in "bilinmiyor" değerleri
            self.mav.gps_raw_int_send(t_ms * 1000, fix, gps.gps_lat_e7, gps.gps_lon_e7,
                                      int(gps.gps_alt_m * 1000), 0xFFFF, 0xFFFF, int(gs * 100), cog, 255)

    def poll(self):
        """QGC'den gelen istekleri bloklamadan okur ve cevaplar. Gönderilen ilk
        paketten sonra soket bir porta bağlıdır; QGC cevaplarını oraya yollar."""
        if self.sock is None:
            return
        while True:
            try:
                data = self.sock.recv(4096)
            except (BlockingIOError, ConnectionResetError, OSError):
                # Windows: karşıda dinleyen yoksa recv ConnectionResetError atar.
                return
            for msg in self.rx.parse_buffer(data) or []:
                self.handle(msg)

    def handle(self, msg):
        t = msg.get_type()
        self.rx_counts[t] = self.rx_counts.get(t, 0) + 1
        if t == "COMMAND_LONG":
            key = f"COMMAND_LONG:{msg.command}"
            if msg.command == mav.MAV_CMD_REQUEST_MESSAGE:
                key += f":{int(msg.param1)}"
            self.rx_counts[key] = self.rx_counts.get(key, 0) + 1
        sysid, compid = msg.get_srcSystem(), msg.get_srcComponent()
        if t in ("PARAM_REQUEST_LIST", "PARAM_REQUEST_READ"):
            self.mav.param_value_send(b"SYSID_THISMAV", float(self.mav.srcSystem),
                                      mav.MAV_PARAM_TYPE_REAL32, 1, 0)
        elif t == "MISSION_REQUEST_LIST":
            self.mav.mission_count_send(sysid, compid, 0, msg.mission_type)
        elif t == "COMMAND_LONG":
            wants_version = (msg.command == mav.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES
                             or (msg.command == mav.MAV_CMD_REQUEST_MESSAGE
                                 and int(msg.param1) == mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION))
            if wants_version:
                self.mav.autopilot_version_send(mav.MAV_PROTOCOL_CAPABILITY_MAVLINK2, 0, 0, 0, 0,
                                                [0] * 8, [0] * 8, [0] * 8, 0x0483, 0x5740, 0)
                result = mav.MAV_RESULT_ACCEPTED
            else:
                result = mav.MAV_RESULT_UNSUPPORTED
            self.mav.command_ack_send(msg.command, result)

    def _heartbeat(self, engaged):
        base = mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        if engaged:
            base |= (mav.MAV_MODE_FLAG_SAFETY_ARMED | mav.MAV_MODE_FLAG_STABILIZE_ENABLED
                     | mav.MAV_MODE_FLAG_GUIDED_ENABLED)
        status = mav.MAV_STATE_ACTIVE if engaged else mav.MAV_STATE_STANDBY
        self.mav.heartbeat_send(mav.MAV_TYPE_FIXED_WING, mav.MAV_AUTOPILOT_GENERIC, base, 0, status)
