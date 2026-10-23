"""
MAVLink yayıncısının testleri: üretilen baytlar pymavlink'in kendi çözücüsüyle
geri okunur — QGC'nin göreceği şey budur.
"""
import math
from types import SimpleNamespace

from pymavlink.dialects.v20 import common as mav

from mavlink import MavPublisher


def est(**kw):
    d = dict(roll=0.1, pitch=-0.05, yaw=math.radians(350), alt=1400.0, vz=1.5, airspeed=45.0)
    d.update(kw)
    return SimpleNamespace(**d)


GPS = SimpleNamespace(gps_lat_e7=435_000_000, gps_lon_e7=70_000_000, gps_alt_m=1440.0,
                      gps_vel_ned=(30.0, 30.0, -1.5), gps_fix=3)


def run(ticks, **kw):
    out = bytearray()
    pub = MavPublisher(sink=out.extend)
    for tick in range(ticks):
        pub.update(tick, kw.get("e", est()), (0.01, 0.02, 0.03), GPS, 0.8, kw.get("engaged", True))
    parser = mav.MAVLink(None)
    msgs = parser.parse_buffer(bytes(out)) or []
    by = {}
    for m in msgs:
        by.setdefault(m.get_type(), []).append(m)
    return by


def test_oranlar_bir_saniyede():
    by = run(100)
    assert len(by["HEARTBEAT"]) == 1
    assert len(by["ATTITUDE"]) == 25
    assert len(by["VFR_HUD"]) == 10
    assert len(by["GLOBAL_POSITION_INT"]) == 10
    assert len(by["GPS_RAW_INT"]) == 5


def test_heartbeat_sabit_kanat_ve_armed():
    hb = run(1)["HEARTBEAT"][0]
    assert hb.type == mav.MAV_TYPE_FIXED_WING
    assert hb.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED
    hb = run(1, engaged=False)["HEARTBEAT"][0]
    assert not hb.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED


def test_attitude_yaw_eksi_pi_arti_pi():
    a = run(1)["ATTITUDE"][0]
    assert abs(a.roll - 0.1) < 1e-6
    assert abs(a.yaw - math.radians(-10)) < 1e-5


def test_konum_ve_hud():
    by = run(1)
    p = by["GLOBAL_POSITION_INT"][0]
    assert p.lat == 435_000_000 and p.lon == 70_000_000
    assert p.alt == 1_440_000 and p.relative_alt == 0
    assert p.hdg == 35000
    h = by["VFR_HUD"][0]
    assert h.heading == 350 and h.throttle == 80
    assert abs(h.groundspeed - math.hypot(30, 30)) < 1e-4


def test_goreli_irtifa_devreye_girdigi_andan():
    out = bytearray()
    pub = MavPublisher(sink=out.extend)
    pub.update(0, est(alt=1440.0), (0, 0, 0), GPS, 0.8, engaged=False)   # dalışta, kapalı
    pub.update(10, est(alt=1390.0), (0, 0, 0), GPS, 0.8, engaged=True)   # devreye girdi
    pub.update(20, est(alt=1440.0), (0, 0, 0), GPS, 0.8, engaged=True)   # +50 m
    pos = [m for m in mav.MAVLink(None).parse_buffer(bytes(out)) if m.get_type() == "GLOBAL_POSITION_INT"]
    assert [p.relative_alt for p in pos] == [0, 0, 50_000]


def test_kestirim_yoksa_yalniz_heartbeat():
    by = run(10, e=None)
    assert set(by) == {"HEARTBEAT"}


# --- QGC'nin bağlanınca sorduklarına cevaplar (mavlink/qgc_check.py ile gözlenenler) ---

def answer(make_request):
    """QGC gibi davranan bir göndericiden istek üretir, yayıncıya verir, cevabı çözer."""
    qgc = mav.MAVLink(None, srcSystem=255, srcComponent=190)
    req = make_request(qgc)
    msg = mav.MAVLink(None).parse_buffer(req.pack(qgc))[0]
    out = bytearray()
    MavPublisher(sink=out.extend).handle(msg)
    return mav.MAVLink(None).parse_buffer(bytes(out)) or []


def test_parametre_listesine_tek_parametre():
    r = answer(lambda q: q.param_request_list_encode(1, 1))
    assert [m.get_type() for m in r] == ["PARAM_VALUE"]
    assert r[0].param_count == 1 and r[0].param_index == 0


def test_gorev_listesi_bos():
    for kind in (mav.MAV_MISSION_TYPE_MISSION, mav.MAV_MISSION_TYPE_FENCE, mav.MAV_MISSION_TYPE_RALLY):
        r = answer(lambda q: q.mission_request_list_encode(1, 1, kind))
        assert [m.get_type() for m in r] == ["MISSION_COUNT"]
        assert r[0].count == 0 and r[0].mission_type == kind and r[0].target_system == 255


def test_surum_istegi_kabul():
    r = answer(lambda q: q.command_long_encode(1, 1, mav.MAV_CMD_REQUEST_MESSAGE, 0,
                                               mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0))
    assert [m.get_type() for m in r] == ["AUTOPILOT_VERSION", "COMMAND_ACK"]
    assert r[0].capabilities & mav.MAV_PROTOCOL_CAPABILITY_MAVLINK2
    assert r[1].result == mav.MAV_RESULT_ACCEPTED


def test_diger_komutlar_desteklenmiyor():
    # QGC yalnız izleme ekranı: ör. arm komutu kabul edilmez (Karar 9)
    r = answer(lambda q: q.command_long_encode(1, 1, mav.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0))
    assert [m.get_type() for m in r] == ["COMMAND_ACK"]
    assert r[0].command == mav.MAV_CMD_COMPONENT_ARM_DISARM
    assert r[0].result == mav.MAV_RESULT_UNSUPPORTED
