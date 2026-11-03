"""
Köprü <-> kart bağlantısı (USB CDC sanal seri port, ICD çerçeveleri).

Kart USB'de VID:PID 0483:5740 ile görünür (firmware/src/usbd_desc.c). Baud
ayarı USB'de anlamsızdır; pyserial bir değer istediği için verilir.

Zaman aşımı davranışı (DESIGN.md Karar 6): exchange() cevabı en geç verilen
süreye kadar bekler; gelmezse None döner ve çağıran son geçerli komutu korur.
Geç gelen cevap bir sonraki exchange() sırasında seq'inden tanınır, atılır ve
`late` sayacına yazılır.

Kopma (kablo çekildi, kart resetlendi): USB aygıtı kaybolunca pyserial
okuma/yazmada hata verir. Bağlantı kapatılır, `connected` False olur,
exchange() beklemeden None döner (`disconnects` sayılır, `timeouts`a girmez).
Çağıran reconnect() ile kartı VID/PID'den yeniden arar; Windows aynı ya da
farklı COM numarası verebilir.
"""
import time

import serial
import serial.tools.list_ports

import icd

VID, PID = 0x0483, 0x5740
ACTUATOR_FRAME = icd.Actuator.SIZE + icd.frame.OVERHEAD


def find_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == VID and p.pid == PID:
            return p.device
    return None


# Yazma en fazla bu kadar bekler. Normalde <1 ms; kart askıda (ör. ST-Link ile
# durduruldu) ve Windows'un tamponu doluysa yazma sonsuza kadar bloklamasın.
WRITE_TIMEOUT_S = 0.02
LINK_ERRORS = (serial.SerialException, OSError)


class McuLink:
    def __init__(self, port=None):
        self.fixed_port = port  # elle verildiyse yeniden bağlanmada da o
        port = port or find_port()
        if port is None:
            raise RuntimeError("Kart bulunamadi (USB VID 0483 PID 5740). USB-C veri kablosu takili mi?")
        self.timeouts = 0
        self.late = 0
        self.disconnects = 0
        self.reconnects = 0
        self.ser = None
        self._open(port)

    def _open(self, port):
        self.port = port
        self.ser = serial.Serial(port, 921600, timeout=0, write_timeout=WRITE_TIMEOUT_S)
        self.ser.reset_input_buffer()
        self.parser = icd.Parser()
        self._want = None
        self._act = None
        self._telem = None

    @property
    def connected(self):
        return self.ser is not None

    def _drop(self):
        """Aygıt kayboldu: portu bırak (Windows'ta kapatılmayan port yeniden
        takılınca açılamaz)."""
        try:
            self.ser.close()
        except LINK_ERRORS:
            pass
        self.ser = None
        self.disconnects += 1

    def reconnect(self):
        """Kartı yeniden arar ve açar. Başarılıysa True. Aygıt yeni göründüğünde
        port birkaç yüz ms açılamayabilir (PermissionError); çağıran tekrar dener."""
        if self.connected:
            return True
        port = self.fixed_port or find_port()
        if port is None:
            return False
        try:
            self._open(port)
        except LINK_ERRORS:
            self.ser = None
            return False
        self.reconnects += 1
        return True

    def close(self):
        if self.ser is not None:
            self.ser.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def send(self, msg):
        self.send_raw(icd.encode(msg))

    def send_raw(self, frame: bytes):
        if not self.connected:
            return
        try:
            self.ser.write(frame)
        except serial.SerialTimeoutException:
            pass
        except LINK_ERRORS:
            self._drop()

    def _poll(self):
        """Gelen baytları çözer. Bir okumada aktüatör ve telemetri birlikte
        gelebilir (kart telemetriyi aktüatörün hemen ardından yollar); ikisi de
        saklanır, hiçbiri atılmaz. Kopmada False."""
        try:
            n = self.ser.in_waiting
            data = self.ser.read(n if n else 1)  # timeout=0: bloklamaz
        except LINK_ERRORS:
            self._drop()
            return False
        for m in self.parser.feed_messages(data):
            if isinstance(m, icd.Actuator):
                if m.seq == self._want:
                    self._act = m
                else:
                    self.late += 1  # önceki bir tikin geç gelen cevabı
            elif isinstance(m, icd.Telemetry):
                self._telem = m
        return True

    def wait_actuator(self, seq, deadline):
        """seq'e ait aktüatör paketini perf_counter zamanı `deadline`'a kadar bekler."""
        self._want, self._act = seq, None
        while True:
            if not self._poll():
                return None
            if self._act is not None:
                return self._act
            if time.perf_counter() >= deadline:
                self.timeouts += 1
                return None

    def wait_telemetry(self, seq, deadline):
        """Aktüatörün ardından gelen telemetriyi bekler (otopilot firmware'i).
        Gelmezse None; kayıtta o tikin kestirimi boş kalır, kumandayı etkilemez."""
        while self.connected:
            if self._telem is not None and self._telem.seq == seq:
                return self._telem
            if time.perf_counter() >= deadline:
                return None
            self._poll()
        return None

    def exchange(self, sensor, timeout_s):
        """Sensör paketini yollar, cevabını timeout_s içinde bekler. (cevap|None, gidiş-dönüş s)"""
        return self.exchange_frame(icd.encode(sensor), sensor.seq, timeout_s)

    def exchange_frame(self, frame: bytes, seq: int, timeout_s):
        """exchange() gibi, ama çerçeve önceden kodlanmış. Tik anında yalnız yazma
        yapılsın diye: kodlama süresi gidiş-dönüşe ve periyot jitter'ına girmez."""
        t0 = time.perf_counter()
        if not self.connected:
            return None, 0.0
        try:
            self.ser.write(frame)
        except serial.SerialTimeoutException:
            pass  # kart askıda; cevap gelmeyecek, aşağıda zaman aşımı sayılır
        except LINK_ERRORS:
            self._drop()
            return None, time.perf_counter() - t0
        act = self.wait_actuator(seq, t0 + timeout_s)
        return act, time.perf_counter() - t0
