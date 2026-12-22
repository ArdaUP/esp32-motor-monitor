# ESP32-S3 ile DC motor titreşim izleme

*[English](README.md)*

Küçük bir DC motoru hız aralığı boyunca çalıştırır, her hızda titreşimi ölçer ve pervanenin dengeli olup olmadığını ekranda söyler.

![Dengesiz pervaneyle yapılan taramadan sonra ekran: kırmızı çubukta TARAMA: DENGESİZ yazıyor](docs/screen-sweep-unbalanced.jpg)

*Dengesiz pervaneyle yapılan taramanın sonucu. Noktalar ölçülen titreşim, iki çizgi sağlam sınırlar.*

![Aynı hız taramasında sağlam ve dengesiz pervanenin titreşim spektrumu](docs/tr/sweep.gif)

*Aynı karşılaştırmanın spektrumu, gerçek ölçüm. Dengesiz pervane motoru her turda bir kez yana iter. Bu yüzden dönme frekansında tek ve yüksek bir tepe oluşur.*

> **Kendi motorunla mı kullanacaksın? Önce kalibre et.** Bu depodaki sağlam sınırlar tek bir motora, pervaneye ve montaja aittir. Başka bir düzenekte kendi ölçümünü almadan çıkan sonucun anlamı yoktur. Her biri yaklaşık üç dakikalık iki tarama yeterli: [Kendi motoruna göre kalibre et](#kendi-motoruna-göre-kalibre-et).

## Nasıl karar veriyor?

```mermaid
flowchart TD
  A[Motor belirli bir hızda] --> B[ADXL345<br>3 eksen titreşim]
  A --> C[TCRT5000<br>devir]
  B --> D[ESP32-S3 üzerinde FFT]
  C --> E[Devir başına bir<br>gelen titreşim]
  D --> E
  E --> F{Sağlam sınırın<br>8 katından fazla mı?}
  G[(Kendi sağlam<br>taramaların)] --> F
  F -- hayır --> H[NORMAL]
  F -- evet --> I[DENGESİZ]
```

Ekranda son üç ölçümün çoğunluğu gösterilir. Tek bir hatalı ölçüm sonucu değiştirmez.

![Sağlam sınıra oran: sağlam taramalar yaklaşık 5 katın altında, dengesiz tarama yaklaşık 8 kat ve üstünde](docs/tr/decision.png)

| Gerçek düzenekte test | Sağlam sınıra oran | Ekrandaki karar |
|---|---|---|
| Sağlam pervane, %60 güç | 1,2 – 2,3 | NORMAL |
| Sağlam pervane, %75 güç | 1,3 – 2,6 | NORMAL |
| Dengesiz pervane, %60 güç | 38 – 47 | DENGESİZ |
| Dengesiz pervane, %75 güç | 49 – 59 | DENGESİZ |
| Ekrandan başlatılan tarama, sağlam pervane | en çok 4,2 | NORMAL, 22 kademenin hiçbiri 8 katı geçmedi |
| Ekrandan başlatılan tarama, dengesiz pervane | en çok 92 | DENGESİZ, 17 kademenin hepsi 8 katı geçti |

**Neden devir başına bir gelen titreşim?** Dengesizlik bu bileşeni dikey eksende yaklaşık 31 dB artırdı. Sağlam pervaneyi söküp takmak ise yalnız 3 dB kadar değiştirdi. Toplam titreşim (RMS) iki pervaneyi eksene göre ancak 2–12 dB ayırabildi.

## Neyi kanıtlamıyor?

- **Tek motor, tek arıza.** Bir motor, iki pervane ve tek tür dengesizlikle (kanada yapıştırılmış sıcak silikon) denendi. Rulman aşınması, gevşeklik gibi arızalar denenmedi.
- **8 kat sınırı, gösterim verisi görüldükten sonra seçildi.** Bu iki pervaneyi iyi ayırıyor ama bağımsız olarak doğrulanmış bir eşik değil. Grafikteki en yavaş dengesiz kademe (7,9 kat) sınırın hemen altında kalıyor.
- **Isolation Forest arızayı kaçırdı.** Tek sağlam taramayla eğitildi ve dengesiz taramaya normal dedi. Tüm özniteliklerle z-skoru yakaladı ama 21 sağlam kademenin 9'unda yanlış alarm verdi. En iyi sonucu devir başına bir gelen titreşimin basit oranı verdi. Karşılaştırma `tools/anomaly.py` içinde.
- **Rezonans bulunamadı.** Titreşim denenen aralıkta hızla birlikte düzgün artıyor. Kirişe vurarak yapılan doğal frekans testi de tutarsız sonuç verdi.

## Parçalar

- ESP32-S3-WROOM-1 **N16R8** kart (16 MB flash, 8 MB octal PSRAM)
- 130 tipi küçük DC motor ve 3 kanatlı pervane, masaya sıkıştırılmış, 3D baskı (PETG) bir kirişin ucunda
- ADXL345 ivmeölçer (SPI), motor yuvasına sabit
- Kanatları gören, dijital çıkışlı TCRT5000 yansıma sensörü
- LR7843 MOSFET modülü, UF5408 flyback diyodu, motor için ayrı 5 V 3 A besleme
- Encoder ve K0 butonlu 2,4" ST7789 320×240 ekran

## Bağlantılar

![Bağlantı şeması: sensörler, ekran ve motor güç katı](docs/tr/wiring.png)

| Parça | Sinyal → GPIO |
|---|---|
| MOSFET kapısı | 1 |
| TCRT5000 D0 | 2 |
| ADXL345 | CS 10, MOSI 11, SCLK 12, MISO 13, INT1 14 |
| ST7789 ekran | SCLK 6, MOSI 7, CS 15, DC 16, RES 17, BLK 18 |
| Encoder ve buton | A 4, B 5, PUSH 8, K0 9 |

- Sensörleri **ve ekranı 3,3 V** ile besle. Encoder'ın pull-up dirençleri ekran beslemesine bağlıdır; oraya 5 V verirsen ESP32 pinlerine 5 V gider.
- ESP32'nin GND hattını motor beslemesinin eksisiyle birleştir.
- MOSFET kapısı **doğrudan** GPIO 1'den sürülüyor. Modülün optokuplörlü girişi 5 V beslemede MOSFET'i tam açamadı (üzerinde 0,5–1 V kaldı; doğrudan sürünce 0,01 V).
- Flyback diyodunu motor uçlarına, bandı artı tarafa gelecek şekilde bağla. Ters bağlanırsa kısa devre olur ve yanar.
- GPIO 35, 36 ve 37'yi PSRAM kullanıyor, boş bırak.

> **Güvenlik:** Pervane yaklaşık 7900 dev/dk'ya çıkıyor. Düzeneği sıkıca sabitle, parmağını ve yüzünü kanatların dönme düzleminden uzak tut, koruyucu gözlük tak. Kanada ağırlık yapıştırdığında bu daha da önemli. **K0 motoru anında durdurur.** Motor aynı ayarda 30 saniye kalınca kendiliğinden de durur (taramada her kademenin kendi süre sınırı vardır).

## Derleme ve yükleme

[ESP-IDF 5.5](https://docs.espressif.com/projects/esp-idf/en/v5.5.5/esp32s3/get-started/) gerekir. ESP-IDF terminalinde:

```
git clone https://github.com/ArdaUP/esp32-motor-monitor
cd esp32-motor-monitor
idf.py set-target esp32s3
idf.py -p COM3 flash
```

`COM3` yerine kendi portunu yaz. Seri konsol **921600** baud hızında çalışır.

Motor kalkarken kart yeniden başlıyorsa besleme gerilimi düşüyordur. Motoru ayrı kaynaktan besle, yanına büyük bir kondansatör ekle.

## Kendi motoruna göre kalibre et

**1. Bu değerleri kendi parçalarınla karşılaştır**

| Ne | Nerede | Buradaki değer |
|---|---|---|
| Tur başına darbe (kanat sayısı) | `main/rpm.h` içinde `RPM_PULSES_PER_REV` | 3 |
| İnandırıcı en yüksek hız | `main/rpm.h` içinde `RPM_MAX_VALID` | 10000 dev/dk |
| Motorun kalkması için gereken güç | `main/cmd.c` ve `main/ui.c` içinde `KICK_DUTY` | %60 |
| Sonuç grafiğinin hız aralığı | `main/ui.c` içinde `RES_RPM_MIN`, `RES_RPM_MAX` | 3000–8000 dev/dk |

Karar X ve Z eksenlerinden verilir. Bu yüzden ivmeölçeri **Y ekseni motor miline paralel** olacak şekilde tak.

**2. Bilgisayar araçlarını kur, kodu karta yükle**

```
python -m venv tools/.venv
tools/.venv/Scripts/activate
pip install -r requirements.txt
```

Linux ve macOS'ta: `source tools/.venv/bin/activate`. ESP-IDF terminalinden ayrı bir terminal kullan.

**3. Sağlam pervaneyle iki tarama al**

Açık seri monitör varsa kapat. Ölçüm sırasında karta ve ekrana dokunma, çünkü dokunuş kablolardan ivmeölçere ulaşıyor. Kartı açtıktan sonra yaklaşık 15 saniye bekleyip başlat. Motor kendiliğinden çalışır ve %40'tan %100 güce kadar çıkar.

```
python tools/sweep_logger.py --port COM3 --label saglam_1
```

Pervaneyi söküp yeniden tak, ikinciyi al. Tablo böylece yalnız söküp takmanın titreşimi ne kadar değiştirdiğini de öğrenir.

```
python tools/sweep_logger.py --port COM3 --label saglam_2
```

`Ctrl+C` motoru durdurur.

**4. Kendi tablonu üret**

```
python tools/gen_ref.py --healthy saglam_1 saglam_2
```

Bu komut `main/ref_table.h` dosyasını yeniden yazar ve iki taramayı karşılaştırır. `LOO` satırlarında her sağlam tarama diğerine göre denetlenir. Oranlar **8'in oldukça altında** kalmalı. Kalmıyorsa bir şey oynamıştır: işkenceyi, sensörü ve pervaneyi kontrol edip yeniden tara.

**5. Yeniden yükle**

```
idf.py -p COM3 flash
```

**6. Bildiğin bir arızayla dene**

Hafif dengesiz bir pervaneyle tarama al ve rapora ekle:

```
python tools/gen_ref.py --healthy saglam_1 saglam_2 --faulty dengesiz_1
```

Sağlam ve arızalı oranlar 8'den farklı bir yerde ayrılıyorsa `main/ui.h` içindeki `UI_UNBAL_RATIO` değerini değiştir. `gen_ref.py` raporu kendi kopyasını, `THRESH` değerini kullanır. Sonra bir kez daha yükle.

Motoru, pervaneyi, montajı ya da sensörün yerini değiştirdiğinde kalibrasyonu tekrarla. Kalibre edilen hız aralığının dışında ekran tahmin yürütmez, "—" gösterir.

## Kullanım

Sayfalar arasında encoder'ı çevirerek geçilir.

| Sağlam pervane, canlı | Dengesiz pervanenin spektrumu |
|---|---|
| ![NORMAL yazan pano sayfası](docs/screen-dashboard.jpg) | ![103 Hz'te tek yüksek tepe gösteren FFT sayfası](docs/screen-fft-unbalanced.jpg) |

| Sayfa | Ne gösterir |
|---|---|
| PANO | Güç, hız, titreşim ve karar: NORMAL, DENGESİZ ya da RPM GEÇERSİZ (hız ölçümü inandırıcı değil) |
| FFT | Canlı spektrum; encoder'a basınca eksen değişir |
| SONUÇ | Son taramanın sonucu |
| KONTROL | Güç ayarı, motoru çalıştırma, tarama başlatma |

Seri komutlar: `SWEEP`, `STOP`, `STAT`, `IMPACT` (vurma testi) ve `RAW <güç> <blok>`.

## Depoda ne var?

| Klasör | İçerik |
|---|---|
| `main/` | Kart yazılımı: motor kontrolü, ADXL345 sürücüsü, hız, FFT, seri komutlar, ekran |
| `tools/` | Python ile kayıt, kalibrasyon ve analiz |
| `data/` | Grafiklerin dayandığı üç tarama: iki sağlam, bir dengesiz |

`python tools/gen_ref.py`, `tools/anomaly.py` ve `tools/rezonans.py` donanım olmadan örnek veriyle çalışır.

## ADXL345 kullanacaklara iki not

- **Gerçek örnekleme hızı, nominal 1600 Hz'in yaklaşık %4 altında çıktı.** Yazılım bunu ölçüp frekans ekseninde ölçülen değeri kullanıyor. Yoksa bütün tepeler yanlış yerde görünür.
- **5 MHz SPI'da motor çalışırken tek bitlik hatalar görüldü.** 2 MHz bunları azalttı. Yazılım, imkânsız sıçrama içeren blokları atıyor.

## Hakkında

Arda Uğuralp'in gömülü sistemler dersi projesi. Manisa Celal Bayar Üniversitesi, Elektrik-Elektronik Mühendisliği. Kod Claude Code yardımıyla yazıldı ve gerçek düzenekte denendi.

Lisans: [MIT](LICENSE). Ekran yazı tipi DejaVu Sans Mono'dan üretildi.
