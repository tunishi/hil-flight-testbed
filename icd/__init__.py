"""
ICD paketi. İçe aktarılırken üretilmiş kod eskiyse (messages.yaml daha yeniyse)
yeniden üretilir; böylece YAML değişip üretimin unutulması mümkün olmaz.
"""
import os as _os

_here = _os.path.dirname(_os.path.abspath(__file__))
_yaml = _os.path.join(_here, "messages.yaml")
_gen = _os.path.join(_here, "generated", "messages.py")
_gen_script = _os.path.join(_here, "generate.py")

if (not _os.path.exists(_gen)
        or _os.path.getmtime(_gen) < max(_os.path.getmtime(_yaml), _os.path.getmtime(_gen_script))):
    from . import generate as _generate
    _generate.main()

from .generated.messages import *  # noqa: E402,F401,F403
from .frame import Parser, crc16, encode  # noqa: E402,F401
