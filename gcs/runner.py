"""
Uçuş süreçlerini yer istasyonundan başlatır ve durdurur.

Bir koşu sıralı adımlardan oluşur, her adım bir Python alt sürecidir:
  1. hazırlık (isteğe bağlı): bridge/tools/demo_hazirla.py — FlightGear ve QGC'yi
     açar, pencereleri dizer, HIL'de kartı arar (yoksa koşu durur)
  2. uçuş: bridge/tools/sil_fly.py (serbest uçuş) ya da tests/kosucu.py (senaryo)

Yer istasyonu yine kartın seri portuna dokunmaz: kartla konuşan
sil_fly.py'dir, burası yalnız onu başlatır. Durdurmak köprüye "bitir" emridir
(kayıt yazılır); köprü cevap vermezse 15 s sonra süreç ağacı kapatılır.

Senaryolar sekmesi ve Uçuş sekmesi aynı nesneyi paylaşır: aynı anda tek koşu.
"""
import json
import os
import re
import socket
import subprocess
import sys

from PyQt6 import QtCore

from gcs.common import CMD_ADDR, ROOT

PREP = os.path.join(ROOT, "bridge", "tools", "demo_hazirla.py")
SIL_FLY = os.path.join(ROOT, "bridge", "tools", "sil_fly.py")
KOSUCU = os.path.join(ROOT, "tests", "kosucu.py")
# Öğrenmeli kontrolcü (ayrı çalışma, depoda yok): varsa Uçuş sekmesinde seçilebilir.
DRL_FLY = os.path.join(ROOT, "drl", "gcs_drl.py")
DRL_AVAILABLE = os.path.exists(DRL_FLY)
TURBULENCE = ("sakin", "hafif", "orta", "şiddetli")


RUNWAY = "03R"


def prep_step(ucak, hil, pist=None):
    """pist: FlightGear o pistin başında, yerde açılmalı (kalkış); None: havada."""
    args = [PREP, "--ucak", ucak, "--gcs"]
    if hil:
        args.append("--kart-sart")
    if pist:
        args += ["--pist", pist]
    return ("hazırlık", args)


def takeoff_step(ucak, hil, sure):
    """Pistten kalkış: köprü uçağı pistte hizalar, yer istasyonunun KALK emrini bekler."""
    args = [SIL_FLY, "--ucak", ucak, "--sure", f"{sure:g}", "--kalkis", "--kalkis-emir", "--gorunum", "2"]
    if hil:
        args.append("--hil")
    return ("uçuş", args)


def free_flight_step(ucak, hil, sure, kontrol="pid"):
    """kontrol: "pid" (kaskad) ya da "ag" (kartın C kodundaki sinir ağı, aynı kestirim)."""
    args = [SIL_FLY, "--ucak", ucak, "--sure", f"{sure:g}", "--irtifa-adim", "-1", "--heading-adim", "-1",
            "--fg-reset", "--gorunum", "2", "--hazirlikta-duzle", "--kontrol", kontrol]
    if hil:
        args.append("--hil")
    return ("uçuş", args)


def drl_step(kontrol, seviye, sure, kalkis=False, yan_ruzgar=0.0):
    """kontrol: "ag" (öğrenmiş ağ) ya da "pid" (aynı tezgâhta kaskad PID). FG yalnız çizer.
    kalkis: uçak pistte açılır, KALK emriyle kalkar (ag: kalkış ağı, pid: kartın kalkış mantığı)."""
    args = [DRL_FLY, "--kontrol", kontrol, "--seviye", str(seviye), "--sure", f"{sure:g}"]
    if kalkis:
        args += ["--kalkis", "--yan-ruzgar", f"{yan_ruzgar:g}"]
    return ("uçuş", args)


def scenario_step(ucak, hil, names, mavlink=True, kontrol="pid"):
    args = [KOSUCU, "--ucak", ucak, "--kontrol", kontrol]
    if hil:
        args.append("--hil")
    if mavlink:
        args.append("--mavlink")
    return ("uçuş", args + list(names))


class FlightRunner(QtCore.QObject):
    output = QtCore.pyqtSignal(str)            # alt sürecin her satırı
    phase_changed = QtCore.pyqtSignal(str)     # "hazırlık" / "uçuş" / "" (boşta)
    finished = QtCore.pyqtSignal(int, str)     # çıkış kodu, kampanya klasörü ("" yoksa)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.proc = None
        self.steps = []
        self.phase = ""
        self.label = ""
        self.abort = False
        self.out_dir = ""

    @property
    def busy(self):
        return self.proc is not None

    def start(self, steps, label):
        if self.busy:
            return False
        self.steps = list(steps)
        self.label = label
        self.abort = False
        self.out_dir = ""
        self.output.emit(f"== {label}")
        self._next()
        return True

    def _next(self):
        name, args = self.steps.pop(0)
        self.phase = name
        self.output.emit("$ python " + " ".join(os.path.relpath(a, ROOT) if os.path.isabs(a) else a for a in args))
        p = QtCore.QProcess(self)
        env = QtCore.QProcessEnvironment.systemEnvironment()
        env.insert("PYTHONIOENCODING", "utf-8")
        env.insert("PYTHONUNBUFFERED", "1")
        p.setProcessEnvironment(env)
        p.setWorkingDirectory(ROOT)
        p.setProcessChannelMode(QtCore.QProcess.ProcessChannelMode.MergedChannels)
        p.readyReadStandardOutput.connect(self._read)
        p.finished.connect(self._done)
        self.proc = p
        self.phase_changed.emit(name)
        p.start(sys.executable, ["-u", *args])

    def _read(self):
        if self.proc is None:
            return
        text = bytes(self.proc.readAllStandardOutput()).decode("utf-8", errors="replace")
        for line in text.splitlines():
            self.output.emit(line)
            m = re.search(r"Sonuc: (data[\\/]kampanya[\\/]\S+)", line)
            if m:
                self.out_dir = os.path.join(ROOT, m.group(1))
            if self.abort and line.startswith("=== ["):
                self._kill()      # durdurulmuş kampanya bir sonraki senaryoya geçmesin

    def _done(self, code, _status):
        self._read()
        self.proc = None
        if code == 0 and self.steps and not self.abort:
            self._next()
            return
        if code != 0 and self.phase == "hazırlık" and not self.abort:
            self.output.emit("== hazırlık başarısız, uçuş başlatılmadı")
        self.steps = []
        self.phase = ""
        self.phase_changed.emit("")
        self.output.emit(f"== bitti (çıkış {code})")
        self.finished.emit(code, self.out_dir if self.out_dir and os.path.exists(
            os.path.join(self.out_dir, "sonuc.csv")) else "")

    def stop(self):
        """Uçuştaysa köprüye bitir emri (kayıt yazılır); hazırlıktaysa hemen kapat."""
        if not self.busy:
            return
        self.abort = True
        self.steps = []
        if self.phase == "hazırlık":
            self._kill()
            return
        socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(json.dumps({"cmd": "stop"}).encode(), CMD_ADDR)
        self.output.emit("== durdur: köprüye bitir emri yollandı (kayıt yazılıyor)")
        # Köprü henüz uçuşa başlamadıysa (FG bekleniyor vb.) emir boşa gider; 15 s sonra zorla kapat.
        proc = self.proc
        QtCore.QTimer.singleShot(15000, lambda: self.proc is proc and proc is not None and self._kill())

    def _kill(self):
        if self.proc is None:
            return
        subprocess.run(["taskkill", "/PID", str(self.proc.processId()), "/T", "/F"], capture_output=True)
        self.output.emit("== süreç durduruldu")
