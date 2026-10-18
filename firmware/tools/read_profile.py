"""
Kart çalışırken g_prof dizisini (firmware/include/profile.h) ST-Link üzerinden okur.

OpenOCD hedefe bağlanır, belleği okur ve çıkar; işlemci durdurulmaz. Cortex-M'nin
hata ayıklama portu (AHB-AP) çekirdek koşarken de belleğe erişebilir.
Adres ELF dosyasındaki sembolden bulunur, yani firmware değişince elle güncellemek
gerekmez (ama karttaki firmware ile .pio'daki ELF aynı derleme olmalı).

Kullanım:  python read_profile.py [-n 5]   (n: kaç kez, 1 s arayla)
"""
import argparse
import os
import re
import subprocess
import time

HOME = os.path.expanduser("~")
PIO = os.path.join(HOME, ".platformio", "packages")
NM = os.path.join(PIO, "toolchain-gccarmnoneeabi", "bin", "arm-none-eabi-nm.exe")
OPENOCD = os.path.join(PIO, "tool-openocd", "bin", "openocd.exe")
OPENOCD_SCRIPTS = os.path.join(PIO, "tool-openocd", "openocd", "scripts")
ELF = os.path.join(os.path.dirname(__file__), "..", ".pio", "build", "blackpill_f411ce", "firmware.elf")
MCU_HZ = 96_000_000

LABELS = [
    "USB kesmesi toplam",
    "kesme girisi -> paket damgasi",
    "paket damgasi -> kesme cikisi",
    "damga -> ana dongu okudu",
    "damga -> cerceve cozuldu",
    "damga -> aktuator dolduruldu",
    "damga -> aktuator kodlandi",
]


def symbol_addr(name):
    out = subprocess.check_output([NM, ELF], text=True)
    m = re.search(rf"^([0-9a-f]+) \w {name}$", out, re.M)
    if not m:
        raise SystemExit(f"{name} ELF'te bulunamadi")
    return int(m.group(1), 16)


def read_words(addr, count):
    cmd = [OPENOCD, "-s", OPENOCD_SCRIPTS, "-f", "interface/stlink.cfg", "-f", "target/stm32f4x.cfg",
           "-c", "init", "-c", f"mdw 0x{addr:08x} {count}", "-c", "shutdown"]
    p = subprocess.run(cmd, capture_output=True, text=True)
    words = []
    for line in (p.stdout + p.stderr).splitlines():
        m = re.match(r"^0x[0-9a-f]+:\s+((?:[0-9a-f]{8}\s*)+)$", line.strip())
        if m:
            words += [int(w, 16) for w in m.group(1).split()]
    if len(words) < count:
        raise SystemExit("OpenOCD okuyamadi:\n" + p.stderr[-1500:])
    return words[:count]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=1)
    args = ap.parse_args()
    addr = symbol_addr("g_prof")
    for i in range(args.n):
        w = read_words(addr, 10)
        print(f"\n[{i + 1}] islenen cerceve: {w[7]}   toplam USB kesmesi: {w[9]}"
              f"   isleme sirasinda giren kesme: {w[8]}")
        for label, cyc in zip(LABELS, w[:7]):
            print(f"  {label:<32} {cyc:7d} cevrim  {cyc / MCU_HZ * 1e6:8.2f} us")
        if i + 1 < args.n:
            time.sleep(1)


if __name__ == "__main__":
    main()
