"""
Gösteri hazırlığı: tek komutla FlightGear, QGroundControl ve canlı grafik
penceresini (ya da --gcs ile yer istasyonunu) açar, ekrana dizer, kartı kontrol
eder. Uçuşu başlatmaz; onu çağıran bat başlatır (flightgear\\gosteri.bat,
flightgear\\demo_ucus.bat).

Düzen: sol üst FlightGear, sol alt QGroundControl, sağ üst canlı grafik, sağ alt
uçuş terminali (bat başlığı "HIL UCUS"; olaylar burada akar). --gcs ile sağda
tüm yükseklikte yer istasyonu; terminal hazırlık boyunca onun alt kısmında,
uçuş başlayınca sil_fly.py --konsol-kucult ile iner.

QGC her seferinde yeniden başlatılır: yayın kesilince aracı "Comms Lost"ta
tutuyor ve aynı sysid'li yeni yayını kabul etmiyor.
QGC AutoConnect ayarında yalnız UDP açık olmalı, yoksa kartın COM portunu kapar.

Kullanım:
  python bridge/tools/demo_hazirla.py --ucak rascal110         # eksikleri açar, QGC'yi yeniler
  python bridge/tools/demo_hazirla.py --ucak rascal110 --gcs   # canlı grafik yerine yer istasyonu
  python bridge/tools/demo_hazirla.py --dizme [--gcs]          # yalnız pencereleri yeniden dizer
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
FG_START = os.path.join(ROOT, "flightgear", "start_fg.py")
GCS_APP = os.path.join(ROOT, "gcs", "app.py")
GCS_TITLE = "HIL Yer İstasyonu"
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


def gcs_win():
    return find(lambda t: t == GCS_TITLE)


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


def work_area():
    """Görev çubuğu hariç kullanılabilir alan (sol, üst, genişlik, yükseklik); çubuk hangi kenarda olursa olsun."""
    r = wt.RECT()
    user32.SystemParametersInfoW(0x0030, 0, ctypes.byref(r), 0)      # SPI_GETWORKAREA
    return r.left, r.top, r.right - r.left, r.bottom - r.top


def arrange(gcs=False):
    user32.SetProcessDPIAware()
    x0, y0, w, usable = work_area()
    if gcs:
        # Yer istasyonu yan paneliyle geniş: sağda %55, tüm yükseklik. Terminal
        # hazırlıkta onun altına biner (motor/hizalama mesajları), uçuşta iner.
        left = w * 9 // 20
        top_h = usable // 2
        con_h = usable // 4
        layout = ((fg_win(), 0, 0, left, top_h), (qgc_win(), 0, top_h, left, usable - top_h),
                  (gcs_win(), left, 0, w - left, usable),
                  (console_win(), left, usable - con_h, w - left, con_h))
    else:
        left = w // 2
        top_h = usable * 11 // 20      # sol: FlightGear üstte biraz büyük
        view_h = usable * 7 // 10      # sağ: grafik büyük, terminal altta
        layout = ((fg_win(), 0, 0, left, top_h), (qgc_win(), 0, top_h, left, usable - top_h),
                  (view_win(), left, 0, w - left, view_h),
                  (console_win(), left, view_h, w - left, usable - view_h))   # son: q için odak terminalde
    layout = tuple((hw, x0 + x, y0 + y, cw, ch) for hw, x, y, cw, ch in layout)
    for hw, x, y, cw, ch in layout:
        if hw:
            user32.ShowWindow(hw, 9)           # SW_RESTORE
            user32.MoveWindow(hw, x, y, cw, ch, True)
            user32.SwitchToThisWindow(hw, True)   # öne getir: Gezgin/terminal üstüne binmesin
            time.sleep(0.2)
    print(f"  pencereler dizildi (kullanilabilir alan {w}x{usable}, sol ust {x0},{y0})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dizme", action="store_true", help="yalniz pencereleri diz")
    ap.add_argument("--ucak", default="rascal110", help="FlightGear kapaliysa bu ucakla acilir")
    ap.add_argument("--gcs", action="store_true", help="canli grafik yerine yer istasyonu (gcs/app.py)")
    ap.add_argument("--kart-sart", action="store_true", help="kart yoksa hicbir sey acmadan cik (kod 1)")
    ap.add_argument("--pist", help="FlightGear bu pistin basinda yerde acik olmali (kalkis); verilmezse havada")
    args = ap.parse_args()
    if args.dizme:
        arrange(args.gcs)
        return

    ports = [p for p in serial.tools.list_ports.comports() if p.vid == 0x0483 and p.pid == 0x5740]
    print(f"  kart: {ports[0].device} bulundu" if ports else
          "  !!!!! KART YOK: USB kablosunu tak, firmware otopilot derlemesi olmali")
    if not ports and args.kart_sart:
        sys.exit(1)

    if running("fgfs.exe") and fg_draw_only():
        # Öğrenmeli kontrolcü tezgâhının FG'si (fdm=null, yalnız çizer): uçuş dinamiği yok, kapatılır.
        print("  FlightGear cizim modunda acik (fdm=null), normal modda yeniden aciliyor")
        subprocess.run(["taskkill", "/IM", "fgfs.exe", "/F"], capture_output=True)
        time.sleep(5)
    if running("fgfs.exe") and fg_on_ground() is not None and fg_on_ground() != bool(args.pist):
        # Açık FG yanlış yerde açılmış (havada açılmışken kalkış istendi ya da tersi);
        # reset açılış yerine döndürür, yerini değiştirmez: kapatıp doğru yerde aç.
        print(f"  FlightGear {'havada' if args.pist else 'pistte'} acik, "
              f"{'pistte' if args.pist else 'havada'} yeniden aciliyor")
        subprocess.run(["taskkill", "/IM", "fgfs.exe", "/F"], capture_output=True)
        time.sleep(5)
    if running("fgfs.exe"):
        print("  FlightGear zaten acik (motor autostart ucus betiginde)")
    else:
        print(f"  FlightGear aciliyor ({args.ucak})...")
        # Konsolu simge durumunda: açık kalırsa grafiklerin üstüne biniyor.
        si = subprocess.STARTUPINFO()
        si.dwFlags |= subprocess.STARTF_USESHOWWINDOW
        si.wShowWindow = 7       # SW_SHOWMINNOACTIVE
        fg_args = [sys.executable, FG_START, "--ucak", args.ucak] + (["--pist", args.pist] if args.pist else [])
        subprocess.Popen(fg_args, cwd=ROOT, startupinfo=si,
                         creationflags=subprocess.CREATE_NEW_CONSOLE, stdin=subprocess.DEVNULL,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if running("QGroundControl.exe"):
        print("  QGroundControl yeniden baslatiliyor (Comms Lost tuzagi)")
        subprocess.run(["taskkill", "/IM", "QGroundControl.exe", "/F"], capture_output=True)
        time.sleep(2)
    subprocess.Popen([QGC], cwd=os.path.dirname(QGC), stdin=subprocess.DEVNULL,
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if args.gcs:
        # İkisi de UDP 5600'ü dinler; açık canlı grafik yer istasyonunu sağır bırakır.
        hv = view_win()
        if hv:
            print("  canli grafik penceresi kapatiliyor (UDP 5600 yer istasyonuna)")
            user32.PostMessageW(hv, 0x0010, 0, 0)     # WM_CLOSE
            time.sleep(1.5)
        if not gcs_win():
            subprocess.Popen([sys.executable, GCS_APP], cwd=ROOT, stdin=subprocess.DEVNULL,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    elif not view_win():
        subprocess.Popen([sys.executable, os.path.join(ROOT, "bridge", "tools", "demo_view.py")], cwd=ROOT, stdin=subprocess.DEVNULL,
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    wait_win(fg_win, "FlightGear", 120)
    wait_win(qgc_win, "QGroundControl", 60)
    if args.gcs:
        wait_win(gcs_win, "yer istasyonu", 30)
    else:
        wait_win(view_win, "canli grafik", 30)
    time.sleep(3)
    arrange(args.gcs)

    # Telnet portu FG açılırken simülasyon hazır olmadan cevap veriyor; sil_fly'ın
    # --fg-reset'i o anda düşüyordu (2026-12-01). Sahnenin yüklendiğini bekle.
    t0 = time.time()
    while time.time() - t0 < 240:
        if scenery_loaded():
            print(f"  FlightGear hazir (sahne yuklu, {time.time() - t0:.0f} s)")
            break
        time.sleep(1)
    else:
        print("  !!!!! FlightGear 240 s icinde hazir olmadi")
        sys.exit(1)
    print("  hazirlik bitti, ucus basliyor")


def fg_draw_only():
    """FG yalnız çizim modunda mı (öğrenmeli kontrolcü tezgâhı telnet'i 5502'de açar)?"""
    try:
        with socket.create_connection(("127.0.0.1", 5502), timeout=1):
            return True
    except OSError:
        return False


def fg_on_ground():
    """Açık FG pistte mi açılmış (/sim/presets/onground)? Telnet cevap vermezse None."""
    try:
        with socket.create_connection(("127.0.0.1", FG_TELNET), timeout=2) as s:
            s.sendall(b"get /sim/presets/onground\r\n")
            buf = b""
            t0 = time.time()
            while b"\n" not in buf and time.time() - t0 < 2:
                buf += s.recv(256)
        return b"true" in buf.lower()
    except OSError:
        return None


def scenery_loaded():
    """FG telnet'inden /sim/sceneryloaded (açılış bitti mi)."""
    try:
        with socket.create_connection(("127.0.0.1", FG_TELNET), timeout=2) as s:
            s.sendall(b"get /sim/sceneryloaded\r\n")
            buf = b""
            t0 = time.time()
            while b"\n" not in buf and time.time() - t0 < 2:
                buf += s.recv(256)
        return b"true" in buf.lower()
    except OSError:
        return False


if __name__ == "__main__":
    main()
