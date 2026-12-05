# AC Mati Sendiri — ESP32 + Radar mmWave LD2410 + Relay

AC di kamar menyala terus padahal kamarnya kosong? Alat ini mematikan AC
sendiri begitu ruangan kosong 5 menit, dan menyalakannya lagi begitu ada
orang masuk. Sensornya radar mmWave LD2410: dia mendeteksi orang yang
duduk diam sekalipun, jadi tidak seperti PIR yang buta kalau orangnya
tidak bergerak.

Video penjelasan (60 detik):
https://youtube.com/shorts/IIQIh7dsqaQ

## Komponen

| Bagian | Keterangan |
|---|---|
| ESP32 DevKit | Otak alat, baca frame radar lewat Serial2 |
| Radar HLK-LD2410 | Sensor kehadiran mmWave 24 GHz, sampai 6 meter |
| Modul relay 1 channel | Aktif LOW, 10A 250V, memutus fasa AC 220V |
| LED hijau + resistor 220 ohm | Indikator: nyala = AC nyala |
| Unit AC 220V | Beban (fasa lewat kontak NO relay) |

## Wiring

| Dari | Ke |
|---|---|
| LD2410 TX | ESP32 GPIO16 (RX2) |
| LD2410 RX | ESP32 GPIO17 (TX2) |
| LD2410 OUT | ESP32 GPIO27 (cadangan, HIGH = ada orang) |
| LD2410 VCC | ESP32 VIN 5V (modul butuh 5V, logika UART 3,3V) |
| LD2410 GND | GND |
| Relay IN | ESP32 GPIO25 (aktif LOW) |
| Relay VCC | 5V |
| Relay GND | GND |
| Relay COM | Fasa PLN 220V |
| Relay NO | L unit AC |
| Unit AC N | Netral PLN |
| LED anoda | ESP32 GPIO26 |
| LED katoda | GND lewat resistor 220 ohm |
| ESP32 | Dicatu USB 5V (VIN memberi daya ke LD2410 + relay) |

Skema lengkap: [schematic.png](schematic.png)

## Cara kerja

1. LD2410 adalah radar FMCW 24 GHz: dia mengirim gelombang dan membaca
   pantulannya, lalu membagi ruangan jadi 9 gerbang jarak @ 0,75 meter.
   Orang yang bergerak maupun yang duduk diam tetap terdeteksi, sampai
   jarak 6 meter.
2. LD2410 mengirim laporan lewat UART 256000 baud, 10 kali per detik.
   ESP32 TIDAK memakai library: sketch mem-parsing sendiri frame mentah
   (header F4 F3 F2 F1, data 0x02 0xAA, footer F8 F7 F6 F5) dan membaca
   status target (0 = kosong, 1 = bergerak, 2 = diam, 3 = keduanya)
   plus jarak deteksinya.
3. Begitu ada orang terkonfirmasi 3 frame beruntun, ESP32 menarik pin
   relay ke LOW — relay ON, AC nyala. LED indikator ikut nyala.
4. Kalau ruangan kosong, ESP32 menghitung sejak terakhir kali ada orang.
   Setelah kosong 5 menit berturut-turut, relay dimatikan (AC mati).
   AC minimal nyala 1 menit setelah dinyalakan, supaya relay tidak
   on-off berkedip kalau orang mondar-mandir di pintu.
5. Pin OUT LD2410 dipakai sebagai cadangan: bila tidak ada frame UART
   yang valid selama 2 detik, status kehadiran dibaca dari pin OUT
   (HIGH = ada orang).

## Konfigurasi (di awal sketch)

- `JARAK_MAKS_CM` (600) — orang di luar 6 meter diabaikan
- `WAKTU_KOSONG_MS` (300000) — 5 menit kosong, baru AC dimatikan
- `MINIMUM_NYALA_MS` (60000) — AC minimal nyala 1 menit (hysteresis)
- `KONFIRMASI_FRAME` (3) — butuh 3 frame beruntun sebelum AC dinyalakan
- `MODE_HEMAT` (true) — saat AC sudah mati, keputusan relay dievaluasi
  tiap 1 detik (bukan tiap 100 ms); UART tetap dikuras tiap loop supaya
  frame tidak hilang

## Keamanan 220V

Terminal relay COM/NO membawa tegangan mains 220V. Matikan MCB sebelum
menyentuh terminal relay, pasang relay di dalam kotak tertutup, dan
jangan biarkan terminal 220V terbuka. Jangan memakai relay di bawah
rating beban AC kamu.

## Library yang dibutuhkan

TIDAK ADA library eksternal — sketch hanya memakai UART mentah
(`HardwareSerial`) dan API bawaan Arduino. Folder `libraries/` memang
tidak ada di repo ini.

## Angka compile terverifikasi

Diuji 5 Desember 2026 dengan `arduino-cli` 1.6.0, ESP32 core 4.0.0,
`arduino-cli compile --fqbn esp32:esp32:esp32`:

| Sketch | Flash | RAM |
|---|---|---|
| AcMatiSendiriLd2410 | 292.533 byte (22%) | 23.376 byte (7%) |
