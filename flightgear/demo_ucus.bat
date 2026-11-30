@echo off
title HIL UCUS
REM ============================================================
REM  Komisyon gosterisi (5 Kasim, c172p): tek ucus, bastan sona (~4 dk). Kart ucurur.
REM  Kartta c172p firmware'i olmali (platformio.ini custom_aircraft = c172p).
REM  Guncel gosteri (Rascal + yer istasyonu): gosteri.bat
REM  Eksik pencereleri acar, QGC'yi yeniler, FlightGear'i baslangica dondurur;
REM  Ekran: FlightGear, QGC, canli grafik, bu terminal. Canli grafikte "kablo" sayaci var;
REM  sure dolunca bant turuncu olur, kablo cikinca kac saniyedir kopuk oldugunu sayar.
REM    6. s  hizalama biter, otopilot devrede
REM   35. s  +50 m irtifa adimi
REM   70. s  +30 derece heading adimi
REM  110. s  bip, sayac 0: USB kablosunu CEK, ~5 say, GERI TAK
REM          kart yokken tezgah aileronu sabit tutar, ucak spirale girer
REM          kart gelince filtre dalista hizalanir (6 s), otopilot kurtarir
REM  225. s  bitis, kayit data\hil\ altina
REM
REM  Kablo 5 s'den uzun cikarilmis kalirsa spiral kurtarilamaz bolgeye girebilir.
REM  Erken bitirmek: bu pencerede q.
REM ============================================================
cd /d "%~dp0.."
python bridge\tools\demo_hazirla.py --ucak c172p
python bridge\tools\sil_fly.py --hil --ucak c172p --sure 225 --irtifa-adim 35 --heading-adim 70 --kopma-davranis spiral --spiral-ail 0.12 --hatirlat 110 --fg-reset --gorunum 2 --hazirlikta-duzle %*
pause
