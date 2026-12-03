"""
MAVLink telemetri (QGroundControl için): köprü tarafında, yalnız Python.

Kart MAVLink üretmez; köprü kartın telemetry mesajını (kestirim) ve sensör
akışını MAVLink'e çevirip localhost UDP'den yayınlar. Böylece kartın çevrim
süresi ölçümü MAVLink yükünden temiz kalır.
"""
from .publisher import QGC_ADDR, MavPublisher  # noqa: F401
