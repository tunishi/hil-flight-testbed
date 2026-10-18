"""bridge/transform testleri: sonucu analitik olarak bilinen uçuş durumları."""
import math

import numpy as np
import pytest

from bridge.transform import G0, dcm_body_from_ned, mag_body, specific_force
from bridge.transform.kinematics import MAG_NED_UT, isa_pressure


def test_duz_ucus_1g_yukari():
    # Sabit hızla düz uçuş: ivme yok, ivmeölçer yalnız "yukarı itilmeyi" görür.
    f = specific_force([50, 0, 0], [0, 0, 0], [0, 0, 0], 0.0, 0.0)
    assert f == pytest.approx([0, 0, -G0])


def test_yatmis_ama_hareketsiz():
    # 30° yatık, hareketsiz: yerçekiminin gövdedeki izdüşümü.
    phi = math.radians(30)
    f = specific_force([0, 0, 0], [0, 0, 0], [0, 0, 0], phi, 0.0)
    assert f == pytest.approx([0, -G0 * math.sin(phi), -G0 * math.cos(phi)])


def test_burun_yukari_hareketsiz():
    theta = math.radians(10)
    f = specific_force([0, 0, 0], [0, 0, 0], [0, 0, 0], 0.0, theta)
    assert f == pytest.approx([G0 * math.sin(theta), 0, -G0 * math.cos(theta)])


@pytest.mark.parametrize("bank_deg", [15, 30, 45, 60])
def test_koordineli_donus(bank_deg):
    # Koordineli seviye dönüşte yolcu yana kaymaz (f_y = 0) ve koltuğa
    # 1/cos(phi) g ile bastırılır. Dönüş hızı Omega = g tan(phi) / V,
    # gövde eksenine q = Omega sin(phi), r = Omega cos(phi) olarak düşer.
    phi = math.radians(bank_deg)
    V = 50.0
    om = G0 * math.tan(phi) / V
    pqr = [0.0, om * math.sin(phi), om * math.cos(phi)]
    f = specific_force([V, 0, 0], [0, 0, 0], pqr, phi, 0.0)
    assert f[0] == pytest.approx(0, abs=1e-9)
    assert f[1] == pytest.approx(0, abs=1e-9)
    assert f[2] == pytest.approx(-G0 / math.cos(phi))


def test_serbest_dusus_sifir():
    # Aşağı doğru g ile hızlanan cisim (NED z = gövde z, düz duruş): f = 0.
    f = specific_force([0, 0, 0], [0, 0, G0], [0, 0, 0], 0.0, 0.0)
    assert f == pytest.approx([0, 0, 0])


def test_dcm_dik_ve_determinant_bir():
    C = dcm_body_from_ned(0.3, -0.2, 2.0)
    assert C @ C.T == pytest.approx(np.eye(3))
    assert np.linalg.det(C) == pytest.approx(1.0)


def test_manyetometre_kuzeye_ve_doguya_bakarken():
    # Kuzeye bakan düz uçak: gövde = NED.
    assert mag_body(0, 0, 0) == pytest.approx(MAG_NED_UT)
    # Doğuya bakan (yaw 90°): burun = doğu, sağ kanat = güney.
    n, e, d = MAG_NED_UT
    assert mag_body(0, 0, math.pi / 2) == pytest.approx([e, -n, d])


def test_isa_deniz_seviyesi_ve_1000m():
    assert isa_pressure(0.0) == pytest.approx(101325.0)
    assert isa_pressure(1000.0) == pytest.approx(89874.6, rel=1e-4)
