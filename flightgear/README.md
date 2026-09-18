# FlightGear ↔ Python UDP doğrulaması

Bu klasör tek bir şeyi kanıtlamak için var: FlightGear'dan durum verisi
Python'a geliyor, Python'dan kontrol komutu FlightGear'a gidiyor ve uçak
gerçekten hareket ediyor. Sensör modeli, gürültü, ICD, otopilot — hiçbiri
yok. Sonraki adımlarda bu dosyalar `bridge/`'e taşınıp genişletilecek.

Kaynak: FlightGear'ın kendi `docs-mini/README.protocol` dosyası ve
resmi generic protocol dokümantasyonu.

## Dosyalar

| Dosya | Ne işe yarar |
|---|---|
| `hil_state_out.xml` | FlightGear'ın Python'a UDP ile yollayacağı alanları tanımlar (tutum, açısal hız, gövde eksenli hız, konum, hava hızı) |
| `hil_ctrl_in.xml` | Python'dan FlightGear'a giden kontrol alanlarını tanımlar (aileron, elevator, rudder, throttle) |
| `start_flightgear.bat` | FlightGear'ı havada, bu iki protokolle başlatan komut satırı |
| `udp_bridge_test.py` | Durumu dinleyip ekrana basan, sabit aileron komutu gönderen minimal betik |

## Kurulum — adım adım

### 1. `fgfs.exe` yolu — bu kurulumda zaten doğru

`start_flightgear.bat` içindeki `FGFS_EXE` şu an
`C:\Program Files\FlightGear 2024.1\bin\fgfs.exe` — bu makinede
kontrol ettim, doğru, dokunmana gerek yok.

**Önemli ayrıntı:** `bin\`'in yanında `data\` klasörü **yok** — bu
kurulumda FGData (uçak, senaryo, Protocol örnekleri) ayrı indirilmiş ve
gerçek `FG_ROOT` şurada:

```
%USERPROFILE%\FlightGear\Downloads\fgdata_2024_1
```

Bunu `fgfs.exe --version` çıktısından doğruladım — tahmin değil.

### 2. Protokol dosyaları — zaten kopyalandı

`hil_state_out.xml` ve `hil_ctrl_in.xml` şu an
`%USERPROFILE%\FlightGear\Downloads\fgdata_2024_1\Protocol\` içinde
(gerçek `FG_ROOT`, Program Files değil). Kullanıcı klasörü altında
olduğu için yönetici izni gerekmedi.

**Doğrulama** (istersen kendin de bak):

```powershell
Get-ChildItem "%USERPROFILE%\FlightGear\Downloads\fgdata_2024_1\Protocol\hil_*"
```

İki dosyayı da listelemeli. O klasörde `aura-imu.xml`, `nmea.xml` gibi
FlightGear'ın kendi örnek protokol dosyalarını da göreceksin — orası
doğru yer.

### 3. FlightGear'ı tek başına başlat (Python olmadan)

`start_flightgear.bat`'a çift tıkla. Açılan siyah konsol penceresini
kapatma — hata mesajları oraya yazılır.

**Doğrulama:**
- FlightGear penceresi açılıyor, uçak (Cessna 172) havada, gündüz, düz uçuşta.
- Konsol penceresinde `hil_state_out` veya `hil_ctrl_in` ile ilgili
  "not found" / "failed to load" gibi bir hata YOK.
- Varsa: adım 2'yi kontrol et — dosya adları `.xml` uzantısı hariç
  `--generic=` satırındaki isimle birebir aynı olmalı
  (`hil_state_out`, `hil_ctrl_in`).

Bu adımda uçak sabit uçar, hiçbir şey olmaz — bu normal, henüz Python
bağlanmadı.

### 4. Python betiğini çalıştır

FlightGear açık ve uçarken, ayrı bir terminalde:

```powershell
cd <repo>\flightgear
python udp_bridge_test.py
```

**Doğrulama — iki şeyi aynı anda göreceksin:**
- Terminalde saniyede 5 satır akan sayılar (`t=`, `roll=`, `pitch=`, ...).
- FlightGear penceresinde uçağın **sağa doğru yatmaya başladığı**
  (roll açısı sürekli artıyor, çünkü aileron sabit basılı tutuluyor —
  kendiliğinden düzelmez, bu bilerek böyle).

Bu ikisi birden görülürse kabul kriteri sağlanmış demektir: veri
gidiyor, komut geliyor, uçak tepki veriyor.

### 5. Durdurma

Python tarafında `Ctrl+C`. FlightGear penceresini kapat (veya konsolda
`q`). `Ctrl+C` sonrası terminalde "Durduruldu. Toplam N paket alındı"
yazmalı, N sıfırdan büyük olmalı.

## Bir şey ters giderse

| Belirti | Muhtemel sebep | Çözüm |
|---|---|---|
| Python'da "2 saniyedir paket gelmedi" hiç kesilmiyor | FlightGear protokolü yüklememiş | Adım 3'teki konsol hatasına bak, `not well-formed` diyorsa XML yorumlarında (`<!-- ... -->`) `--` geçmiş olabilir — XML'de yasak, tek tire kullan |
| Python çalışıyor, sayılar akıyor, ama uçak yatmıyor | Aileron değeri property tree'ye ulaşmıyor olabilir | FlightGear menüsü → Debug → Browse Internal Properties → `/controls/flight/aileron` ara, değişiyor mu bak |
| Windows Güvenlik Duvarı uyarısı çıktı | Python UDP dinlemeye çalışıyor | "İzin ver" (özel ağlar) seç — localhost trafiği için bile ilk seferde sorabiliyor |
| "Address already in use" hatası | Önceki bir `fgfs.exe` hâlâ açık/port'u tutuyor | Görev Yöneticisi'nden eski `fgfs.exe` sürecini kapat |
| Sayılar akıyor ama hepsi `0.00` | `<type>float</type>` eksik/yanlış yazılmış | XML'de her chunk'ta `<type>float</type>` olduğunu kontrol et — varsayılan `int`, ondalığı siler |
| Uçak (Python hiç çalışmadan, sadece .bat ile) biraz tırmanıp yalpalayıp çakılıyor | Motor kapalı/rölantide başlıyor — itki yok, hız düşüyor, stall olup kanat düşürüyor. XML/UDP ile ilgisi yok. | `start_flightgear.bat`'a motoru açık başlatan üç `--prop:` satırı eklendi (`engines/engine[0]/running=true`, `throttle=0.7`, `mixture=1`) — güncel dosyayı çalıştır |

## Bilinçli sınırlar (sonraki adımlar için)

- Çıkış/giriş oranı burada 5 Hz — sadece göz ile takip edilebilsin diye.
  100 Hz denemesi ve kilitli-adım (freeze/step) testi ayrı bir adım
  (DESIGN.md Karar 6).
- Birimler FlightGear'ın kendi native birimleri (derece, ft, knot).
  SI/rad dönüşümü ve gövde ekseninde özgül ivme türetimi
  `bridge/transform/`'un işi, burada yok (DESIGN.md Karar 2).
- Aileron komutu sabit ve elle seçilmiş; bu bir otopilot değil, sadece
  "komut gerçekten etki ediyor mu" testi.
