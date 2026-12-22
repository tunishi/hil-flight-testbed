"""
Deterministik replay regresyonu: gerçek bir SIL kalkış uçuşunun ham sensör
akışı çekirdekten yeniden geçirilir; kestirim ve yüzey komutları uçuşta
kaydedilenlerle her tikte bit bit aynı olmalı.

Uçuş pistte hizalanma, kalkış durum makinesinin bütün fazları (gaz rampası,
koşu, dönme, tırmanış) ve seyre devri kapsar. Kıyas float32 eşitliğidir:
derleyici bayrağı, işlem sırası ya da istemeden değişen bir kazanç tek bir
bitlik fark yaratır ve test kırılır.

Bit bit eşitlik aynı matematik kütüphanesini ister (sinf/atan2f). Veri
Windows + MinGW-w64 UCRT gcc ile üretildi; başka platformda test atlanır.
Veriyi yeniden üretmek: autopilot/tests/replay_fixture_uret.py
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(__file__))
from replay_fixture_uret import OUT, OUT_DEFAULT, run  # noqa: E402

pytestmark = pytest.mark.skipif(sys.platform != "win32",
                                reason="bit bit esitlik ayni libm ister (veri Windows UCRT ile uretildi)")


def test_kalkis_ucusu_bit_bit():
    f = np.load(OUT_DEFAULT)
    data = {k: f[k] for k in f.files}
    got = run(data, str(data["ucak"]), float(data["dt"]))
    exp = data["expected"]
    assert got.shape == exp.shape and len(exp) > 6000
    for j, name in enumerate(OUT):
        diff = np.flatnonzero(got[:, j] != exp[:, j])
        assert diff.size == 0, (f"{name}: {diff.size} tikte fark, ilki tik {diff[0]} "
                                f"(beklenen {exp[diff[0], j]!r}, gelen {got[diff[0], j]!r})")


def test_kalkis_fazlari_kapsaniyor():
    """Veri gerçekten kalkıştan seyre geçişi içeriyor mu (kapsam kontrolü)."""
    f = np.load(OUT_DEFAULT)
    eng = f["engaged"]
    assert (eng == 0).any() and (eng == 2).any(), "hizalama ve kalkis modu olmali"
    thr = f["expected"][:, OUT.index("thr")]
    assert thr.max() > 0.9, "tam gaz kosusu olmali"
