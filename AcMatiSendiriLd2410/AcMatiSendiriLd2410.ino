// AC Mati Sendiri — ESP32 + Radar mmWave LD2410 + Relay
// HLK-LD2410 mendeteksi ada orang di ruangan (gerak maupun diam) dan
// ESP32 mematikan AC lewat relay bila ruangan kosong 5 menit
// berturut-turut. Begitu ada orang lagi, AC langsung nyala kembali.
//
// Cara kerja:
//  - LD2410 adalah radar FMCW 24 GHz: mengirim gelombang dan membaca
//    pantulannya, jadi orang yang duduk diam pun tetap terdeteksi
//    (tidak seperti PIR yang buta kalau orangnya diam). Jangkauan
//    deteksi gerak dan orang diam sampai 6 meter, dibagi 9 gerbang
//    jarak @ 0,75 meter.
//  - LD2410 TIDAK memakai library: ESP32 membaca frame UART mentah
//    dari Serial2 (256000 baud) dan mem-parsing sendiri.
//    Frame laporan: header F4 F3 F2 F1, panjang 2 byte, data
//    (0x02 0xAA, status target, jarak gerak, energi gerak,
//    jarak diam, energi diam, jarak deteksi, 0x55 0x00),
//    footer F8 F7 F6 F5. Status target: 0 = kosong, 1 = bergerak,
//    2 = diam, 3 = bergerak + diam.
//  - Ada orang -> relay ON (AC nyala). Ruangan kosong 5 menit
//    berturut-turut -> relay OFF (AC mati). AC minimal nyala 1 menit
//    setelah dinyalakan supaya tidak on-off berkedip (hysteresis).
//  - Pin OUT LD2410 dipakai sebagai cadangan: bila tidak ada frame
//    UART yang valid selama 2 detik, status kehadiran dibaca dari
//    pin OUT (HIGH = ada orang).
//  - MODE_HEMAT: saat AC sudah mati, keputusan relay dievaluasi tiap
//    1 detik (bukan tiap 100 ms) supaya loop lebih jarang bangun.
//    UART tetap dikuras tiap loop supaya frame tidak hilang.
//
// Wiring:
//  - LD2410 TX  -> ESP32 GPIO16 (RX2)
//  - LD2410 RX  -> ESP32 GPIO17 (TX2)
//  - LD2410 OUT -> ESP32 GPIO27 (cadangan, HIGH = ada orang)
//  - LD2410 VCC -> ESP32 VIN 5V (modul butuh 5V, logika UART 3,3V)
//  - LD2410 GND -> GND
//  - Relay IN   -> ESP32 GPIO25 (modul relay aktif LOW)
//  - Relay VCC  -> 5V, relay GND -> GND
//  - Relay COM/NO -> jalur fasa AC 220V ke unit AC
//    PERINGATAN: 220V BERBAHAYA. Matikan MCB sebelum menyentuh
//    terminal relay, dan jangan biarkan terminal 220V terbuka.
//  - LED indikator -> ESP32 GPIO26 lewat resistor 220 ohm ke GND
//    (nyala = AC nyala)
//
// Library yang dibutuhkan:
//  - TIDAK ADA library eksternal (UART mentah + API bawaan Arduino).
// Compile: arduino-cli compile --fqbn esp32:esp32:esp32 AcMatiSendiriLd2410

// ---------- KONFIGURASI PIN ----------
const uint8_t PIN_RADAR_RX = 16;   // RX2 ESP32 <- TX LD2410
const uint8_t PIN_RADAR_TX = 17;   // TX2 ESP32 -> RX LD2410
const uint8_t PIN_RADAR_OUT = 27;  // OUT LD2410 (cadangan, HIGH = ada orang)
const uint8_t PIN_RELAY = 25;      // IN relay (aktif LOW)
const uint8_t PIN_LED = 26;        // LED indikator (lewat resistor 220 ohm)

// ---------- KONFIGURASI RADAR LD2410 ----------
// (angka dari datasheet HLK-LD2410)
const uint32_t RADAR_BAUD = 256000;   // baud bawaan pabrik, 8N1
const uint16_t JARAK_MAKS_CM = 600;   // jangkauan deteksi sampai 6 meter
const uint8_t HEADER_RADAR[4] = {0xF4, 0xF3, 0xF2, 0xF1};
const uint8_t FOOTER_RADAR[4] = {0xF8, 0xF7, 0xF6, 0xF5};
const uint8_t TIPE_LAPORAN_DASAR = 0x02;  // data diawali 0x02 0xAA
const uint8_t TIPE_LAPORAN_REKAYASA = 0x01;  // 0x01 0xAA (diabaikan)
const uint16_t PANJANG_LAPORAN_DASAR = 13;   // byte data laporan dasar
const uint16_t PANJANG_FRAME_MAKS = 64;      // batas buffer frame
const uint8_t STATUS_KOSONG = 0;             // status target: tidak ada orang

// ---------- KONFIGURASI LOGIKA ----------
const uint32_t WAKTU_KOSONG_MS = 300000;    // 5 menit kosong -> AC mati
const uint32_t MINIMUM_NYALA_MS = 60000;    // AC minimal nyala 1 menit
const uint8_t KONFIRMASI_FRAME = 3;         // butuh 3 frame beruntun
const uint32_t BATAS_FRAME_BASI_MS = 2000;  // tanpa frame 2 dtk -> pakai OUT
const uint32_t WAKTU_PEMANASAN_MS = 2000;   // radar stabil setelah dinyalakan
const bool MODE_HEMAT = true;               // evaluasi melambat saat AC mati
const uint32_t INTERVAL_EVALUASI_MS = 100;  // evaluasi normal tiap 100 ms
const uint32_t INTERVAL_HEMAT_MS = 1000;    // evaluasi hemat tiap 1 detik

// ---------- STATUS RUNTIME ----------
HardwareSerial SerialRadar(2);  // Serial2 = UART2 ESP32
uint8_t bufferFrame[PANJANG_FRAME_MAKS];
uint16_t jumlahBuffer = 0;
bool acNyala = false;
uint32_t waktuAcNyala = 0;
uint32_t waktuTerakhirAdaOrang = 0;
uint32_t waktuFrameTerakhir = 0;
uint8_t hitungKonfirmasi = 0;
uint8_t statusTarget = STATUS_KOSONG;
uint16_t jarakDeteksiCm = 0;
uint16_t jarakGerakCm = 0;
uint16_t jarakDiamCm = 0;
uint32_t waktuEvaluasiTerakhir = 0;

void setup() {
  Serial.begin(115200);
  pinMode(PIN_RADAR_OUT, INPUT);
  pinMode(PIN_RELAY, OUTPUT);
  pinMode(PIN_LED, OUTPUT);
  // Relay aktif LOW: HIGH = relay mati (AC mati) saat start.
  digitalWrite(PIN_RELAY, HIGH);
  digitalWrite(PIN_LED, LOW);
  SerialRadar.begin(RADAR_BAUD, SERIAL_8N1, PIN_RADAR_RX, PIN_RADAR_TX);
  Serial.println("AC Mati Sendiri — LD2410 + ESP32 + relay");
  Serial.println("Menunggu radar stabil 2 detik...");
  delay(WAKTU_PEMANASAN_MS);
  waktuTerakhirAdaOrang = millis();
  waktuFrameTerakhir = millis();
  Serial.println("Siap. AC mati sampai ada orang terdeteksi.");
}

// Cari header F4 F3 F2 F1 di buffer, kembalikan posisinya (-1 bila tidak ada).
int cariHeader() {
  if (jumlahBuffer < 4) return -1;
  for (uint16_t i = 0; i + 3 < jumlahBuffer; i++) {
    if (bufferFrame[i] == HEADER_RADAR[0] &&
        bufferFrame[i + 1] == HEADER_RADAR[1] &&
        bufferFrame[i + 2] == HEADER_RADAR[2] &&
        bufferFrame[i + 3] == HEADER_RADAR[3]) {
      return i;
    }
  }
  return -1;
}

// Ambil satu frame lengkap dari buffer bila sudah ada.
// Kembalikan true bila satu frame valid selesai diproses.
bool prosesSatuFrame() {
  int posisi = cariHeader();
  if (posisi < 0) {
    // Tidak ada header: sisakan 3 byte terakhir (bisa jadi awal header).
    if (jumlahBuffer > 3) {
      memmove(bufferFrame, bufferFrame + jumlahBuffer - 3, 3);
      jumlahBuffer = 3;
    }
    return false;
  }
  if (posisi > 0) {
    // Buang sampah sebelum header.
    memmove(bufferFrame, bufferFrame + posisi, jumlahBuffer - posisi);
    jumlahBuffer -= posisi;
  }
  // Butuh minimal header + panjang (6 byte) untuk tahu panjang data.
  if (jumlahBuffer < 6) return false;
  uint16_t panjangData = bufferFrame[4] | (bufferFrame[5] << 8);
  if (panjangData > PANJANG_FRAME_MAKS - 10) {
    // Panjang tidak masuk akal: buang header, cari frame berikutnya.
    memmove(bufferFrame, bufferFrame + 4, jumlahBuffer - 4);
    jumlahBuffer -= 4;
    return false;
  }
  uint16_t panjangFrame = 4 + 2 + panjangData + 4;
  if (jumlahBuffer < panjangFrame) return false;  // frame belum lengkap
  // Periksa footer F8 F7 F6 F5.
  bool footerBenar = true;
  for (uint8_t i = 0; i < 4; i++) {
    if (bufferFrame[panjangFrame - 4 + i] != FOOTER_RADAR[i]) {
      footerBenar = false;
    }
  }
  if (!footerBenar) {
    // Footer salah: buang header, cari frame berikutnya.
    memmove(bufferFrame, bufferFrame + 4, jumlahBuffer - 4);
    jumlahBuffer -= 4;
    return false;
  }
  // Frame valid: data mulai di byte ke-6.
  uint8_t *data = bufferFrame + 6;
  if (data[0] == TIPE_LAPORAN_DASAR && data[1] == 0xAA &&
      panjangData == PANJANG_LAPORAN_DASAR) {
    statusTarget = data[2];
    jarakGerakCm = data[3] | (data[4] << 8);
    jarakDiamCm = data[6] | (data[7] << 8);
    jarakDeteksiCm = data[9] | (data[10] << 8);
    waktuFrameTerakhir = millis();
  }
  // Laporan rekayasa (0x01 0xAA) dan tipe lain: diakui valid tapi diabaikan.
  memmove(bufferFrame, bufferFrame + panjangFrame, jumlahBuffer - panjangFrame);
  jumlahBuffer -= panjangFrame;
  return true;
}

// Kuras semua byte yang masuk dari radar, proses frame demi frame.
void bacaRadar() {
  while (SerialRadar.available() > 0) {
    if (jumlahBuffer >= PANJANG_FRAME_MAKS) {
      // Buffer penuh tanpa frame lengkap: buang isinya, mulai lagi.
      jumlahBuffer = 0;
    }
    bufferFrame[jumlahBuffer++] = (uint8_t)SerialRadar.read();
    prosesSatuFrame();
  }
}

// Tentukan ada orang atau tidak dari frame terakhir.
// Bila frame sudah basi, pakai pin OUT sebagai cadangan.
bool adaOrang() {
  if (millis() - waktuFrameTerakhir <= BATAS_FRAME_BASI_MS) {
    return (statusTarget != STATUS_KOSONG) &&
           (jarakDeteksiCm <= JARAK_MAKS_CM);
  }
  return digitalRead(PIN_RADAR_OUT) == HIGH;
}

// Nyalakan atau matikan relay + LED indikator (relay aktif LOW).
void aturAc(bool nyala) {
  if (nyala == acNyala) return;  // sudah sesuai, jangan sentuh relay
  acNyala = nyala;
  digitalWrite(PIN_RELAY, nyala ? LOW : HIGH);
  digitalWrite(PIN_LED, nyala ? HIGH : LOW);
  if (nyala) {
    waktuAcNyala = millis();
    Serial.println("Ada orang -> AC NYALA");
  } else {
    Serial.println("Ruangan kosong 5 menit -> AC MATI");
  }
}

// Satu langkah logika: konfirmasi kehadiran, hitung waktu kosong,
// lalu nyalakan/matikan AC sesuai aturan.
void evaluasiKehadiran() {
  uint32_t sekarang = millis();
  if (adaOrang()) {
    waktuTerakhirAdaOrang = sekarang;
    if (hitungKonfirmasi < KONFIRMASI_FRAME) hitungKonfirmasi++;
    if (!acNyala && hitungKonfirmasi >= KONFIRMASI_FRAME) {
      aturAc(true);
    }
  } else {
    hitungKonfirmasi = 0;
    if (acNyala &&
        (sekarang - waktuTerakhirAdaOrang >= WAKTU_KOSONG_MS) &&
        (sekarang - waktuAcNyala >= MINIMUM_NYALA_MS)) {
      aturAc(false);
    }
  }
}

void loop() {
  bacaRadar();  // selalu dikuras supaya frame tidak hilang
  uint32_t sekarang = millis();
  uint32_t interval = INTERVAL_EVALUASI_MS;
  if (MODE_HEMAT && !acNyala) interval = INTERVAL_HEMAT_MS;
  if (sekarang - waktuEvaluasiTerakhir >= interval) {
    waktuEvaluasiTerakhir = sekarang;
    evaluasiKehadiran();
  }
}
