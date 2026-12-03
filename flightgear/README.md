# FlightGear ↔ Python UDP bağlantısı

FlightGear'ın generic protocol'ü üzerinden iki yönlü UDP: durum verisi Python'a gelir, kontrol
komutu FlightGear'a gider. Kaynak: FlightGear'ın `docs-mini/README.protocol` dosyası ve resmi
generic protocol dokümantasyonu.

## Dosyalar

| Dosya | Ne işe yarar |
|---|---|
| `hil_state_out.xml` | FlightGear'ın Python'a UDP ile yolladığı alanlar (tutum, açısal hız, gövde eksenli hız, konum, hava hızı) |
| `hil_ctrl_in.xml` | Python'dan FlightGear'a giden kontrol alanları (aileron, elevator, rudder, throttle) |
| `start_flightgear.bat` | FlightGear'ı havada, bu iki protokolle başlatan komut satırı |
| `udp_bridge_test.py` | Durumu dinleyip ekrana basan, sabit aileron komutu gönderen minimal test betiği |

## Kurulum

### 1. `fgfs.exe` yolu

`start_flightgear.bat` içindeki `FGFS_EXE` varsayılan olarak
`C:\Program Files\FlightGear 2024.1\bin\fgfs.exe`. Farklıysa düzelt.

FGData (uçaklar, Protocol klasörü) ayrı indirildiyse `bin\`'in yanında `data\` klasörü olmaz;
gerçek `FG_ROOT`'u `fgfs.exe --version` çıktısından bul. Örnek:

```
%USERPROFILE%\FlightGear\Downloads\fgdata_2024_1
```

### 2. Protokol dosyalarını kopyala

`hil_state_out.xml` ve `hil_ctrl_in.xml`'i `FG_ROOT\Protocol\` içine kopyala. Kontrol:

```powershell
Get-ChildItem "$env:USERPROFILE\FlightGear\Downloads\fgdata_2024_1\Protocol\hil_*"
```

### 3. FlightGear'ı tek başına başlat (Python olmadan)

`start_flightgear.bat`'a çift tıkla; açılan konsol penceresini kapatma, hata mesajları oraya
yazılır.

- FlightGear penceresi açılır, uçak havada, düz uçuşta.
- Konsolda `hil_state_out` / `hil_ctrl_in` için "not found" / "failed to load" hatası olmamalı.
  Varsa dosya adları `.xml` hariç `--generic=` satırındaki isimle birebir aynı olmalı.

### 4. Python betiğini çalıştır

FlightGear açıkken, ayrı bir terminalde:

```powershell
cd <repo>\flightgear
python udp_bridge_test.py
```

- Terminalde saniyede 5 satır sayı akar (`t=`, `roll=`, `pitch=`, ...).
- Uçak sağa yatmaya başlar (aileron sabit basılı tutulur, kendiliğinden düzelmez).

İkisi birden görülürse veri gidiyor, komut geliyor, uçak tepki veriyor demektir.

### 5. Durdurma

Python tarafında `Ctrl+C` ("Durduruldu. Toplam N paket alındı", N > 0). FlightGear penceresini
kapat (veya konsolda `q`).

## Sorun giderme

| Belirti | Muhtemel sebep | Çözüm |
|---|---|---|
| Python'da "2 saniyedir paket gelmedi" hiç kesilmiyor | FlightGear protokolü yüklememiş | Adım 3'teki konsol hatasına bak; `not well-formed` diyorsa XML yorumlarında (`<!-- ... -->`) `--` geçmiş olabilir, XML'de yasak |
| Sayılar akıyor ama uçak yatmıyor | Aileron değeri property tree'ye ulaşmıyor | FlightGear → Debug → Browse Internal Properties → `/controls/flight/aileron` değişiyor mu bak |
| Windows Güvenlik Duvarı uyarısı | Python UDP dinliyor | "İzin ver" (özel ağlar); localhost için bile ilk seferde sorabilir |
| "Address already in use" | Önceki bir `fgfs.exe` portu tutuyor | Görev Yöneticisi'nden eski `fgfs.exe`'yi kapat |
| Sayılar akıyor ama hepsi `0.00` | `<type>float</type>` eksik | Her chunk'ta `<type>float</type>` olmalı; varsayılan `int` ondalığı siler |
| Uçak (yalnız .bat ile) tırmanıp yalpalayıp düşüyor | Motor kapalı/rölantide başlıyor, itki yok | `start_flightgear.bat` motoru açık başlatan `--prop:` satırlarını içerir (`running=true`, `throttle=0.7`, `mixture=1`) |

## Notlar

- Bu test betiği 5 Hz'de koşar (göz ile izlenebilsin diye); asıl köprü 100 Hz'dir.
- Birimler FlightGear'ın native birimleridir (derece, ft, knot). SI/rad dönüşümü ve gövde
  ekseninde özgül ivme `bridge/transform/`'dadır.
