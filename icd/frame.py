"""
ICD çerçeveleme: [0xAA][0x55][MSG_ID][LEN][PAYLOAD...][CRC16 lo][CRC16 hi]

C karşılığı icd/c/icd_frame.c ile aynı davranır; ikisi aynı test vektörleriyle
doğrulanır (icd/tests/).
"""
import struct

from .generated.messages import BY_ID, SYNC

CRC_INIT = 0xFFFF
OVERHEAD = 6  # sync 2 + id 1 + len 1 + crc 2
MAX_PAYLOAD = max(c.SIZE for c in BY_ID.values())


def _make_table():
    table = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) if c & 0x8000 else (c << 1)
            c &= 0xFFFF
        table.append(c)
    return table


_CRC_TABLE = _make_table()  # icd/c/icd_frame.c'deki crc_table ile aynı


def crc16(data: bytes, crc: int = CRC_INIT) -> int:
    """CRC16 CCITT-FALSE (poly 0x1021, init 0xFFFF), tablo ile bayt başına bir adım."""
    t = _CRC_TABLE
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ t[(crc >> 8) ^ b]
    return crc


def encode_raw(msg_id: int, payload: bytes) -> bytes:
    if len(payload) > 255:
        raise ValueError("payload 255 bayttan uzun olamaz")
    body = bytes((msg_id, len(payload))) + payload
    return SYNC + body + struct.pack("<H", crc16(body))


def encode(msg) -> bytes:
    """Üretilmiş bir mesaj nesnesini (Sensor, Actuator, ...) çerçeveler."""
    return encode_raw(msg.MSG_ID, msg.pack())


class Parser:
    """Bayt akışından çerçeve çıkarır. C'deki icd_parser_t ile aynı durum makinesi."""

    def __init__(self):
        self.crc_errors = 0
        self.len_errors = 0
        self.unknown_ids = 0
        self._buf = bytearray()

    def feed(self, data: bytes):
        """Gelen baytları ekler; tamamlanan geçerli çerçeveleri (msg_id, payload) listesi olarak döndürür."""
        self._buf += data
        out = []
        buf = self._buf
        while True:
            i = buf.find(SYNC)
            if i < 0:
                # Sonda yarım bir sync (0xAA) kalmış olabilir; onu sakla.
                del buf[:-1 if buf[-1:] == SYNC[:1] else len(buf)]
                break
            del buf[:i]
            if len(buf) < 4:
                break
            msg_id, length = buf[2], buf[3]
            if length > MAX_PAYLOAD:
                self.len_errors += 1
                del buf[:2]
                continue
            total = length + OVERHEAD
            if len(buf) < total:
                break
            frame = bytes(buf[:total])
            del buf[:total]
            (crc_rx,) = struct.unpack("<H", frame[-2:])
            if crc16(frame[2:-2]) != crc_rx:
                self.crc_errors += 1
                continue
            out.append((msg_id, frame[4:-2]))
        return out

    def feed_messages(self, data: bytes):
        """feed() gibi, ama çerçeveleri mesaj nesnesine çevirir. Bilinmeyen id ya da boyu tutmayan payload sayılır ve atlanır."""
        msgs = []
        for msg_id, payload in self.feed(data):
            cls = BY_ID.get(msg_id)
            if cls is None or len(payload) != cls.SIZE:
                self.unknown_ids += 1
                continue
            msgs.append(cls.unpack(payload))
        return msgs
