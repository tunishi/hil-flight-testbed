"""ICD çerçeveleme ve üretilmiş mesajların testleri."""
import random
import struct

import pytest

import icd
from icd.frame import OVERHEAD, encode_raw


def test_crc16_ccitt_false_standart_vektor():
    # CRC-16/CCITT-FALSE'un yayımlanmış kontrol değeri.
    assert icd.crc16(b"123456789") == 0x29B1


def test_boyutlar_icd_ile_ayni():
    assert icd.Sensor.SIZE == 98
    assert icd.Actuator.SIZE == 31
    assert struct.calcsize(icd.Sensor.FORMAT) == icd.Sensor.SIZE


def ornek_sensor(seq=7):
    return icd.Sensor(
        seq=seq, t_us=123456, imu_t_us=123456, mag_t_us=120000, baro_t_us=100000,
        pitot_t_us=100000, gps_t_us=0,
        gyro=(0.01, -0.02, 0.5), accel=(0.1, 0.2, -9.81), mag=(20.0, 1.5, 43.0),
        baro_pa=95000.0, pitot_pa=380.0, gps_lat_e7=437000000, gps_lon_e7=36000000,
        gps_alt_m=500.0, gps_vel_ned=(25.0, 0.0, -1.0),
        valid=int(icd.SensorValid.GYRO | icd.SensorValid.ACCEL), gps_fix=3,
    )


def test_pack_unpack_gidis_donus():
    s = ornek_sensor()
    s2 = icd.Sensor.unpack(s.pack())
    assert s2.seq == s.seq and s2.gps_lat_e7 == s.gps_lat_e7 and s2.gps_fix == 3
    # float32'ye yuvarlanma beklenir
    assert s2.gyro == pytest.approx(s.gyro, rel=1e-6)
    assert s2.baro_pa == pytest.approx(95000.0)


def test_cerceve_yapisi():
    frame = icd.encode(ornek_sensor())
    assert frame[:2] == b"\xaa\x55"
    assert frame[2] == icd.Sensor.MSG_ID
    assert frame[3] == icd.Sensor.SIZE
    assert len(frame) == icd.Sensor.SIZE + OVERHEAD
    crc = struct.unpack("<H", frame[-2:])[0]
    assert crc == icd.crc16(frame[2:-2])


def test_parca_parca_gelen_akis():
    # USB 64 baytlık parçalar halinde getirir; çözücü bölünmeyi umursamamalı.
    frames = b"".join(icd.encode(ornek_sensor(i)) for i in range(20))
    p = icd.Parser()
    got = []
    rng = random.Random(1)
    i = 0
    while i < len(frames):
        n = rng.randint(1, 64)
        got += p.feed_messages(frames[i:i + n])
        i += n
    assert [m.seq for m in got] == list(range(20))
    assert p.crc_errors == 0


def test_cop_bayt_sonrasi_yeniden_sync():
    p = icd.Parser()
    junk = bytes([0x00, 0xAA, 0x13, 0xAA, 0xAA])  # yarım sync'ler dahil
    got = p.feed_messages(junk + icd.encode(ornek_sensor(42)))
    assert [m.seq for m in got] == [42]


def test_bozuk_crc_atlanir_ve_sayilir():
    good = icd.encode(ornek_sensor(1))
    bad = bytearray(icd.encode(ornek_sensor(2)))
    bad[10] ^= 0x01  # payload'da tek bit
    p = icd.Parser()
    got = p.feed_messages(good + bytes(bad) + icd.encode(ornek_sensor(3)))
    assert [m.seq for m in got] == [1, 3]
    assert p.crc_errors == 1


def test_asiri_uzun_len_reddedilir():
    p = icd.Parser()
    got = p.feed(b"\xaa\x55\x01\xff" + icd.encode(ornek_sensor(5)))
    assert len(got) == 1
    assert p.len_errors == 1


def test_bilinmeyen_id_sayilir():
    p = icd.Parser()
    assert p.feed_messages(encode_raw(0x7F, b"\x01\x02")) == []
    assert p.unknown_ids == 1
