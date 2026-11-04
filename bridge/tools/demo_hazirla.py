"""
Gösteri hazırlığı: tek komutla FlightGear, QGroundControl ve canlı grafik
penceresini açar, ekrana dizer, kartı kontrol eder. Uçuşu başlatmaz; sonunda
komutu yazar (flightgear\\demo_ucus.bat).

Düzen: sol üst FlightGear, sol alt QGroundControl, sağ üst canlı grafik, sağ alt
uçuş terminali (demo_ucus.bat başlığı "HIL UCUS"; olaylar burada akar).

QGC her seferinde yeniden başlatılır: yayın kesilince aracı "Comms Lost"ta
tutuyor ve aynı sysid'li yeni yayını kabul etmiyor (DESIGN.md, QGC tuzakları).
QGC AutoConnect ayarında yalnız UDP açık olmalı, yoksa kartın COM portunu kapar.

Kullanım:
  python bridge/tools/demo_hazirla.py            # eksikleri açar, QGC'yi yeniler
  python bridge/tools/demo_hazirla.py --dizme    # yalnız pencereleri yeniden dizer
"""
import argparse
import ctypes
import ctypes.wintypes as wt
import os
import socket
import subprocess
import sys
import time

import serial.tools.list_ports

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
QGC = r"C:\Program Files\QGroundControl\bin\QGroundControl.exe"
FG_BAT = os.path.join(ROOT, "flightgear", "start_hil_havada.bat")
FG_TELNET = 5500
VIEW_TITLE = "canlı uçuş"     # demo_view.py'nin başlığı; uçuş konsolunun başlığı da "HIL" ile başlıyor
user32 = ctypes.windll.user32


def windows():
    """Görünür pencereler: [(hwnd, başlık)]."""
    out = []

    @ctypes.WINFUNCTYPE(ctypes.c_bool, wt.HWND, wt.LPARAM)
    def cb(h, _):
        if user32.IsWindowVisible(h):
            n = user32.GetWindowTextLengthW(h)
            if n:
                buf = ctypes.create_unicode_buffer(n + 1)
                user32.GetWindowTextW(h, buf, n + 1)
                out.append((h, buf.value))
        return True

    user32.EnumWindows(cb, 0)
    return out


def find(pred):
    for h, title in windows():
        if pred(title):
            return h
    return None


def fg_win():
    return find(lambda t: t == "FlightGear")


def qgc_win():
    return find(lambda t: "QGroundControl" in t)


def view_win():
    return find(lambda t: VIEW_TITLE in t)


def console_win():
    return find(lambda t: t.startswith("HIL UCUS"))


def running(exe):
    r = subprocess.run(["tasklist", "/FI", f"IMAGENAME eq {exe}", "/NH"], capture_output=True, text=True)
    return exe.lower() in r.stdout.lower()


def wait_win(fn, what, timeout):
    t0 = time.time()
    while time.time() - t0 < timeout:
        h = fn()
        if h:
            return h
        time.sleep(0.5)
    print(f"  UYARI: {what} penceresi {timeout} s icinde gorunmedi")
    return None


def arrange():
    user32.SetProcessDPIAware()
    w, h = user32.GetSystemMetrics(0), user32.GetSystemMetrics(1)
    bar = 48                       # görev çubuğu payı
    left = w // 2
    usable = h - bar
    top_h = usable * 11 // 20      # sol: FlightGear üstte biraz büyük
    view_h = usable * 7 // 10      # sağ: grafik büyük, terminal altta
    layout = ((fg_win(), 0, 0, left, top_h), (qgc_win(), 0, top_h, left, usable - top_h),
              (view_win(), left, 0, w - left, view_h),
              (console_win(), left, view_h, w - left, usable - view_h))   # son: q için odak terminalde
    for hw, x, y, cw, ch in layout:
        if hw:
            user32.ShowWindow(hw, 9)           # SW_RESTORE
            user32.MoveWindow(hw, x, y, cw, ch, True)
            user32.SwitchToThisWindow(hw, True)   # öne getir: Gezgin/terminal üstüne binmesin
            time.sleep(0.2)
    print(f"  pencereler dizildi ({w}x{h})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dizme", action="store_true", help="yalniz pencereleri diz")
    args = ap.parse_args()
    if args.dizme:
        arrange()
        return

    ports = [p for p in serial.tools.list_ports.comports() if p.vid == 0x0483 and p.pid == 0x5740]
    print(f"  kart: {ports[0].device} bulundu" if ports else
          "  !!!!! KART YOK: USB kablosunu tak, firmware otopilot derlemesi olmali")

    if running("fgfs.exe"):
        print("  FlightGear zaten acik (motor autostart ucus betiginde)")
    else:
        print("  FlightGear aciliyor...")
        # Konsolu simge durumunda: açık kalırsa grafiklerin üstüne biniyor.
        si = subprocess.STARTUPINFO()
        si.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        si.wShowWindow = 7       # SW_SHOWMINNOACTIVE
        subprocess.Popen(["cmd", "/c", FG_BAT], cwd=os.path.dirname(FG_BAT), startupinfo=si,
                         creationflags=subprocess.CREATE_NEW_CONSOLE, stdin=subprocess.DEVNULL,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if running("QGroundControl.exe"):
        print("  QGroundControl yeniden baslatiliyor (Comms Lost tuzagi)")
        subprocess.run(["taskkill", "/IM", "QGroundControl.exe", "/F"], capture_output=True)
        time.sleep(2)
    subprocess.Popen([QGC], cwd=os.path.dirname(QGC), stdin=subprocess.DEVNULL,
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if not view_win():
        subprocess.Popen([sys.executable, os.path.join(ROOT, "bridge", "tools", "demo_view.py")], cwd=ROOT, stdin=subprocess.DEVNULL,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    wait_win(fg_win, "FlightGear", 120)
    wait_win(qgc_win, "QGroundControl", 60)
    wait_win(view_win, "canli grafik", 30)
    time.sleep(3)
    arrange()

    t0 = time.time()
    while time.time() - t0 < 180:
        try:
            socket.create_connection(("127.0.0.1", FG_TELNET), timeout=1).close()
            print("  FlightGear telnet hazir")
            break
        except OSError:
            time.sleep(1)
    else:
        print("  !!!!! FlightGear telnet'i acilmadi")
    print("\n  Hazir olunca: flightgear\\demo_ucus.bat")


if __name__ == "__main__":
    main()
