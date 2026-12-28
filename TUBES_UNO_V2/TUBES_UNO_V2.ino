/*
  =====================================================================
   TUBES EL2150 2026 - Kelompok K1-06
   Pembatas Laju Torsi dan Arus Puncak Motor EV
   untuk Adaptasi Pengemudi Baru dan Perlindungan Baterai
   KODE DEMO V2 (sensor arus ACS712)
  =====================================================================
   Board   : Arduino Uno (ATmega328P)
   Library : LiquidCrystal I2C (Frank de Brabander),
             Wire dan SoftwareSerial (bawaan Arduino)

   PERUBAHAN V2 (dibanding versi INA219)
   - Sensor arus diganti modul ACS712 versi 5A, karena modul INA219 rusak
     (jalur dari resistor shunt ke VIN- putus).
     Wiring : VCC -> 5V, GND -> GND, OUT -> A1.
     Daya   : P+ -> sekering -> sekrup ACS712 -> sekrup ACS712 -> VIN+ MOSFET.
   - Titik nol ACS712 dikalibrasi otomatis saat Arduino menyala (motor diam).
   - Arus = rata-rata 64 sampel ADC (~7 ms, sekitar 28 periode PWM),
     jadi yang terbaca adalah arus baterai rata-rata selama PWM.
   - Tidak ada deadband: semua arus yang terukur ditampilkan.
     Titik nol ACS712 diperbarui otomatis saat motor diam (PWM 0 dan rpm 0),
     karena saat itu arus baterai pasti 0.
   - Arus yang DITAMPILKAN (Serial Monitor, LCD, HP) dihaluskan (rata-rata berjalan ~0,2 s)
     supaya tidak meloncat karena derau dan pulsa PWM. Proteksi limiter/trip tetap
     memakai pembacaan cepat (tanpa penghalusan).
   - Tegangan baterai tidak diukur (ACS712 hanya mengukur arus), jadi kolom
     Tegangan di Serial Monitor, data volt ke ESP32, dan bar Baterai di HP dihapus.
     Kode ESP32 harus memakai TUBES_ESP32_V2 (format data berubah).
   - Tampilan LCD tidak berubah, kecuali tulisan ERR mA kalau sensor arus gagal.

   PRINSIP
   1. Pembatas laju torsi (inti sistem)
      Gas boleh diinjak atau dihentak, tetapi torsi naik bertahap.
      Yang dibatasi LAJU kenaikan torsi, BUKAN tenaga maksimum:
      PEMULA 0->100% dalam 1,5 s, NORMAL 0->100% dalam 0,5 s.
      Gas dilepas: torsi langsung turun.
   2. Traction control berbasis lingkaran gesek ban (friction circle / Kamm)
      Percepatan menikung  ay = v^2 x tan(delta) / L     (model sepeda / Ackermann)
      Sisa cengkeraman     ax = akar((mu x g)^2 - ay^2)
      a) Sisa kecil (menikung / jalan basah) -> laju kenaikan torsi diperlambat
      b) ay > 85% mu x g                     -> torsi ditahan (tidak boleh naik)
      c) ay > 95% mu x g (terlalu cepat)     -> torsi diturunkan sampai aman
      v dari encoder (dan perkiraan dari torsi), delta = sudut setir HP / rasio kemudi.
   3. Perlindungan baterai: limiter arus (torsi diturunkan) dan trip (motor diputus)
   4. Keselamatan lain: interlock gas 0, failsafe HP 0,5 s, checksum data ESP32

   Sumber rumus: Gillespie, Fundamentals of Vehicle Dynamics (SAE, 1992);
   Sutantra & Sampurno, Teknologi Otomotif (Guna Widya, 2010).
   ACS712: datasheet Allegro MicroSystems ACS712 (versi 05B: 185 mV/A,
   keluaran VCC/2 saat arus 0, rasiometrik terhadap VCC).

   Komunikasi ESP32 (SoftwareSerial 38400, checksum XOR seperti NMEA 0183):
     Arduino pin 10 -> ESP32 : $D,mode,thr,pwm,arus,rpm,status,sesi,sumber,
                               setir,batasRpm,jalan,kmh,ay,mu*CS
     ESP32 -> Arduino pin 12 : $G,gas,setir,jalan*CS
   Ketik r di Serial Monitor untuk reset hitungan Pulsa.
*/
#include <Wire.h>
#include <SoftwareSerial.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

// ---------- Pin ----------
const uint8_t PIN_THROTTLE = A0, PIN_ARUS = A1,
              PIN_ENC_A = 2, PIN_ENC_B = 3, PIN_BTN_MODE = 4,
              PIN_BTN_SESI = 5, PIN_LED = 7, PIN_BUZZER = 8, PIN_PWM = 9,
              PIN_ESP_TX = 10, PIN_ESP_RX = 12;

SoftwareSerial keEsp(PIN_ESP_RX, PIN_ESP_TX);

// ==================== PARAMETER (ubah di sini) ====================
// --- 1. Pembatas laju torsi ---
const char*    NAMA_MODE[2] = {"PML", "NRM"};
const uint16_t RAMP_MS[2]   = {1500, 500};    // spesifikasi 1: waktu torsi 0 -> 100%

// --- 2. Traction control (mobil acuan: Wuling Air ev) ---
const float    WHEELBASE_M     = 2.010;       // jarak sumbu roda Air ev (m)
const float    KELILING_RODA_M = 1.595;       // ban 145/70 R12: diameter 0,508 m x pi
const float    RASIO_SETIR     = 16.0;        // setir 16 derajat = roda depan 1 derajat
const float    MU_JALAN[2]     = {0.8, 0.5};  // koefisien gesek aspal: KERING, BASAH
const float    GRAVITASI       = 9.81;
const float    TC_TAHAN        = 0.85;        // cengkeraman terpakai menikung > 85%: torsi ditahan
const float    TC_POTONG       = 0.95;        // > 95%: torsi diturunkan
const float    TC_LAJU_MIN     = 0.15;        // laju naik paling lambat = 15% laju mode
const uint16_t TC_TURUN_MS     = 800;         // TC menurunkan torsi 100% -> 0 dalam 0,8 s
const float    RPM_PENUH       = 620;         // rpm motor saat PWM 100% tanpa beban (kalibrasi)

// --- 3. Perlindungan baterai (sensor arus ACS712 versi 5A) ---
const float   ARUS_BATAS_mA    = 1000;        // SEMENTARA: di atas ini torsi diturunkan
const float   ARUS_TRIP_mA     = 1500;        // SEMENTARA: di atas ini motor diputus (spesifikasi 2)
const float   ACS_mV_PER_A     = 185.0;       // sensitivitas ACS712 versi 5A (datasheet)
const uint8_t ACS_SAMPEL       = 64;          // jumlah sampel rata-rata arus (~7 ms)
const unsigned long NOL_DIAM_MS = 500;        // motor diam selama ini -> titik nol ACS712 boleh diperbarui
const float   NOL_LAJU         = 0.02;        // seberapa cepat titik nol mengikuti (per putaran loop)
const float   NOL_GESER_MAKS   = 40;          // titik nol maks bergeser 40 hitungan (~1 A) dari kalibrasi awal
const float   ARUS_HALUS       = 0.05;        // penghalus arus tampilan per putaran loop (~0,2 s)

// --- 4. Lain-lain ---
const float PULSA_PER_PUTARAN = 102.5;        // kalibrasi: 1025 pulsa / 10 putaran poros
const int   BATAS_ALARM = 50;                 // spesifikasi 3: alarm saat gas > 50%
const int   ADC_NOL = 60;                     // di bawah ini gas dianggap 0
const int   ADC_PENUH = 1000;                 // di atas ini gas dianggap penuh
const unsigned long DEBOUNCE_MS   = 30;       // waktu stabil tombol
const unsigned long TEKAN_LAMA_MS = 1000;     // tahan MODE selama ini = ganti sumber gas
const unsigned long HP_TIMEOUT_MS = 500;      // failsafe: perintah HP tidak masuk -> gas 0, setir 0
const unsigned long KIRIM_MS      = 200;      // interval kirim data ke ESP32

const float V_MAKS = RPM_PENUH / 60.0 * KELILING_RODA_M;   // kecepatan setara saat PWM 100% (m/s)

// ACS712 rasiometrik: keluarannya sebanding dengan VCC, sama seperti acuan ADC Uno.
// Jadi 1 A selalu = 185 / 5000 x 1023 = 37,8 hitungan ADC (1 hitungan = 26,4 mA),
// walaupun tegangan USB tidak tepat 5 V.
const float mA_PER_HITUNGAN = 5000.0 / 1023.0 / ACS_mV_PER_A * 1000.0;

LiquidCrystal_I2C *lcd = nullptr;
bool  acsOK = false;
float adcNolArus = 512;              // titik nol ACS712 (hitungan ADC), diisi saat kalibrasi
float adcNolAwal = 512;              // hasil kalibrasi saat menyala (batas pergeseran titik nol)
unsigned long tDiamMulai = 0;        // sejak kapan motor diam

volatile unsigned long pulsa = 0;
void isrEncoder() { pulsa++; }

// ---------- Tombol (debounce + tekan singkat / tekan lama) ----------
// Indeks 0 = MODE, 1 = SESI
const uint8_t TB_PIN[2]  = {PIN_BTN_MODE, PIN_BTN_SESI};
bool tbStabil[2]         = {HIGH, HIGH};
bool tbMentah[2]         = {HIGH, HIGH};
bool tbPanjang[2]        = {false, false};
unsigned long tbUbah[2]  = {0, 0};
unsigned long tbTekan[2] = {0, 0};

// Hasil: 0 = tidak ada, 1 = tekan singkat (saat dilepas), 2 = tekan lama (saat mencapai 1 detik)
uint8_t cekTombol(uint8_t i) {
  bool r = digitalRead(TB_PIN[i]);
  if (r != tbMentah[i]) { tbMentah[i] = r; tbUbah[i] = millis(); }
  uint8_t ev = 0;
  if (millis() - tbUbah[i] > DEBOUNCE_MS && tbStabil[i] != tbMentah[i]) {
    tbStabil[i] = tbMentah[i];
    if (tbStabil[i] == LOW) { tbTekan[i] = millis(); tbPanjang[i] = false; }
    else if (!tbPanjang[i]) ev = 1;
  }
  if (tbStabil[i] == LOW && !tbPanjang[i] && millis() - tbTekan[i] >= TEKAN_LAMA_MS) {
    tbPanjang[i] = true; ev = 2;
  }
  return ev;
}

// ---------- Status ----------
uint8_t modeIdx = 0;                 // 0 = PEMULA (default, lebih aman), 1 = NORMAL
bool sumberHP = false;               // false = slide pot, true = pedal di HP
bool siap = false, trip = false, sesiAktif = false;
bool limiterLalu = false, arusBatasLalu = false, alarmLalu = false, tcLalu = false;
unsigned long tRamp = 0, tCetak = 0, tRpm = 0, tKirim = 0, pulsaLalu = 0;
float pwmF = 0, arus = 0, rpm = 0;
float arusRata = 0, arusTampil = 0;  // arus untuk tampilan (dihaluskan); 'arus' untuk proteksi
uint8_t baris = 0;

// RPM: jendela geser 3 x 100 ms (diperbarui tiap 100 ms)
const uint8_t N_JENDELA = 3;
unsigned long jPulsa[N_JENDELA] = {0, 0, 0};
unsigned long jWaktu[N_JENDELA] = {100, 100, 100};
uint8_t jIdx = 0;

// Perintah dari HP
int hpPersen = 0, hpSetir = 0;
uint8_t jalan = 0;                   // 0 = KERING, 1 = BASAH
unsigned long tHp = 0;
char rxBuf[24];
uint8_t rxIdx = 0;

// Log uji ramp (spesifikasi 1)
bool rampDiukur = false, rampTerganggu = false, rampGasPelan = false;
unsigned long tRampMulai = 0;

// Statistik sesi
unsigned long tSesiMulai = 0, tTampilRingkasan = 0, durasiSesi = 0;
float arusPuncak = 0;
uint16_t jumlahLimiter = 0, jumlahTrip = 0, jumlahTC = 0;

// ---------- Fungsi bantu ----------
bool adaI2C(uint8_t a) { Wire.beginTransmission(a); return Wire.endTransmission() == 0; }

int bacaThrottle() {
  long s = 0;
  for (uint8_t i = 0; i < 8; i++) s += analogRead(PIN_THROTTLE);
  return s / 8;
}

// Rata-rata n kali analogRead. Pembacaan pertama dibuang karena ADC baru pindah pin.
float rataADC(uint8_t pin, uint16_t n) {
  analogRead(pin);
  long s = 0;
  for (uint16_t i = 0; i < n; i++) s += analogRead(pin);
  return (float)s / n;
}

// Arus baterai dari ACS712 (mA, bertanda), tanpa deadband.
// Tanda tergantung arah pasang kabel di 2 sekrup ACS712; nilai mutlaknya diambil di loop().
// perbaruiNol = true hanya saat motor diam (arus pasti 0): titik nol mengikuti pelan-pelan.
float bacaArusACS(bool perbaruiNol) {
  float adcRata = rataADC(PIN_ARUS, ACS_SAMPEL);
  if (perbaruiNol) {
    adcNolArus += (adcRata - adcNolArus) * NOL_LAJU;
    adcNolArus = constrain(adcNolArus, adcNolAwal - NOL_GESER_MAKS, adcNolAwal + NOL_GESER_MAKS);
  }
  return (adcRata - adcNolArus) * mA_PER_HITUNGAN;
}

void bip(int ms) { digitalWrite(PIN_BUZZER, HIGH); delay(ms); digitalWrite(PIN_BUZZER, LOW); }

void tolak() {
  Serial.println(F(">> Ditolak: lepas gas ke 0 dulu"));
  bip(60); delay(80); bip(60);
}

// Cek teks berisi angka bulat (boleh diawali tanda minus)
bool angkaValid(const char* a) {
  if (*a == '-') a++;
  if (*a == 0) return false;
  for (; *a; a++) if (*a < '0' || *a > '9') return false;
  return true;
}

// Format baris: $....*HH, HH = XOR semua karakter di antara '$' dan '*' (heksadesimal).
// Kalau cocok, bagian "*HH" dipotong dan fungsi mengembalikan true.
bool checksumCocok(char* s) {
  char* bintang = strchr(s, '*');
  if (bintang == NULL || strlen(bintang) != 3) return false;
  uint8_t cs = 0;
  for (char* c = s + 1; c < bintang; c++) cs ^= (uint8_t)*c;
  char* akhir;
  long terima = strtol(bintang + 1, &akhir, 16);
  if (*akhir != 0) return false;
  *bintang = 0;
  return cs == (uint8_t)terima;
}

// Perintah dari ESP32: "$G,<gas 0..100>,<setir -90..90>,<jalan 0/1>*HH". Selain itu diabaikan.
void prosesPerintah(char* s) {
  if (strncmp(s, "$G,", 3) != 0) return;
  if (!checksumCocok(s)) return;
  char* f[3];
  uint8_t n = 0;
  char* p = s + 3;
  f[n++] = p;
  while (*p && n < 3) {
    if (*p == ',') { *p = 0; f[n++] = p + 1; }
    p++;
  }
  if (n < 3) return;
  if (!angkaValid(f[0]) || !angkaValid(f[1]) || !angkaValid(f[2])) return;
  int g = atoi(f[0]), st = atoi(f[1]), jl = atoi(f[2]);
  if (g < 0 || g > 100 || st < -90 || st > 90 || (jl != 0 && jl != 1)) return;
  hpPersen = g; hpSetir = st; jalan = jl; tHp = millis();
}

void bacaEsp() {
  while (keEsp.available()) {
    char c = keEsp.read();
    if (c == '\n') { rxBuf[rxIdx] = 0; rxIdx = 0; prosesPerintah(rxBuf); }
    else if (c != '\r' && rxIdx < sizeof(rxBuf) - 1) rxBuf[rxIdx++] = c;
  }
}

void mulaiSesi() {
  sesiAktif = true; tSesiMulai = millis();
  arusPuncak = 0; jumlahLimiter = 0; jumlahTrip = 0; jumlahTC = 0;
  tTampilRingkasan = 0;
  Serial.println(F(">> SESI dimulai"));
  bip(60);
}

void akhiriSesi() {
  sesiAktif = false;
  durasiSesi = (millis() - tSesiMulai) / 1000;
  Serial.println(F("========= RINGKASAN SESI ========="));
  Serial.print(F("Durasi          : ")); Serial.print(durasiSesi); Serial.println(F(" s"));
  Serial.print(F("Arus puncak     : ")); Serial.print(arusPuncak, 0); Serial.println(F(" mA"));
  Serial.print(F("Limiter aktif   : ")); Serial.print(jumlahLimiter); Serial.println(F(" kali"));
  Serial.print(F("Traction control: ")); Serial.print(jumlahTC); Serial.println(F(" kali"));
  Serial.print(F("Trip            : ")); Serial.print(jumlahTrip); Serial.println(F(" kali"));
  Serial.println(F("=================================="));
  tTampilRingkasan = millis();
  bip(60); delay(80); bip(60);
}

void setup() {
  pinMode(PIN_PWM, OUTPUT); digitalWrite(PIN_PWM, LOW);   // motor mati paling awal
  TCCR1B = (TCCR1B & 0b11111000) | 0x02;                  // PWM pin 9 ~3,9 kHz
  pinMode(PIN_LED, OUTPUT); pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_BTN_MODE, INPUT_PULLUP); pinMode(PIN_BTN_SESI, INPUT_PULLUP);
  pinMode(PIN_ENC_A, INPUT_PULLUP); pinMode(PIN_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), isrEncoder, RISING);

  Serial.begin(115200);
  keEsp.begin(38400);
  Wire.begin();
  Wire.setWireTimeout(25000, true);
  delay(300);

  uint8_t alamatLCD = adaI2C(0x27) ? 0x27 : (adaI2C(0x3F) ? 0x3F : 0);
  if (alamatLCD) {
    lcd = new LiquidCrystal_I2C(alamatLCD, 16, 2);
    lcd->init(); lcd->backlight();
    lcd->print(F("EV Limiter K1-06"));
    lcd->setCursor(0, 1); lcd->print(F("Throttle ke 0..."));
  }

  // Kalibrasi titik nol ACS712. PWM sudah 0 sejak baris pertama setup(),
  // jadi tidak ada arus baterai yang lewat sensor.
  adcNolArus = rataADC(PIN_ARUS, 500);
  acsOK = (adcNolArus > 462 && adcNolArus < 562);        // normal sekitar 512 (2,5 V)
  adcNolAwal = adcNolArus;

  Serial.println(F("\n=== Pembatas Laju Torsi & Arus Puncak (K1-06) - DEMO V2 (ACS712) ==="));
  Serial.print(F("LCD    : ")); Serial.println(alamatLCD ? F("OK") : F("GAGAL"));
  Serial.print(F("ACS712 : ")); Serial.print(acsOK ? F("OK") : F("GAGAL - proteksi arus TIDAK aktif"));
  Serial.print(F(" (titik nol ")); Serial.print(adcNolArus * 5.0 / 1023, 2);
  Serial.println(F(" V, normal sekitar 2,50 V)"));
  Serial.println(F("Laju torsi 0->100%: PEMULA 1,5 s, NORMAL 0,5 s (tenaga maks tetap 100%)"));
  Serial.println(F("TC: acuan Wuling Air ev (L 2,01 m, ban 145/70 R12), rasio setir 16, mu 0,8/0,5"));
  Serial.println(F("MODE singkat = PEMULA/NORMAL. Tahan MODE 1 detik = gas dari SLIDE POT / HP."));
  Serial.println(F("SESI = mulai/akhiri sesi. Ketik r lalu Enter untuk reset Pulsa."));

  digitalWrite(PIN_LED, HIGH); bip(100); digitalWrite(PIN_LED, LOW);
  delay(1200);
  if (lcd) lcd->clear();
  tRamp = tRpm = millis();
}

void loop() {
  // ---- 0. Perintah Serial: 'r' = reset pulsa ----
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r' || c == 'R') {
      noInterrupts(); pulsa = 0; interrupts();
      pulsaLalu = 0;
      Serial.println(F(">> Pulsa di-reset ke 0"));
    }
  }

  // ---- 1. Perintah dari HP + failsafe ----
  bacaEsp();
  if (millis() - tHp > HP_TIMEOUT_MS) {
    if (sumberHP && hpPersen != 0)
      Serial.println(F("!!! Sinyal HP putus > 0,5 s: gas dipaksa 0 (failsafe)"));
    hpPersen = 0; hpSetir = 0;          // kondisi jalan tetap pilihan terakhir
  }

  // ---- 2. Baca gas sesuai sumber ----
  int adc, persen;
  if (sumberHP) {
    persen = hpPersen;
    adc = (persen == 0) ? 0 : map(persen, 0, 100, ADC_NOL, ADC_PENUH);
  } else {
    adc = bacaThrottle();
    persen = map(adc, 0, 1023, 0, 100);
  }
  bool throttleNol = adc < ADC_NOL;
  bool bolehGanti = throttleNol && pwmF < 1;

  // ---- 3. Tombol ----
  unsigned long tTombol = millis();
  uint8_t evMode = cekTombol(0);
  uint8_t evSesi = cekTombol(1);

  if (evMode == 1) {                                  // tekan singkat: ganti mode
    if (bolehGanti) {
      modeIdx = !modeIdx;
      Serial.print(F(">> Mode: ")); Serial.println(modeIdx == 0 ? F("PEMULA") : F("NORMAL"));
      bip(60);
    } else tolak();
  }
  if (evMode == 2) {                                  // tekan lama: ganti sumber gas
    if (bolehGanti || sumberHP) {                     // HP -> slide pot selalu boleh (darurat)
      sumberHP = !sumberHP;
      siap = false; hpPersen = 0; pwmF = 0;
      analogWrite(PIN_PWM, 0);
      Serial.print(F(">> Sumber gas: ")); Serial.println(sumberHP ? F("HP") : F("SLIDE POT"));
      bip(60); delay(80); bip(60); delay(80); bip(60);
    } else tolak();
  }
  if (evSesi == 1) {
    if (!sesiAktif) mulaiSesi(); else akhiriSesi();
  }
  tRamp += millis() - tTombol;                        // jeda bip tidak dihitung sebagai waktu naik torsi

  // ---- 4. Interlock gas + permintaan torsi dari gas ----
  if (throttleNol) {
    if (!siap) Serial.println(F(">> Gas nol terdeteksi, motor siap"));
    if (trip)  Serial.println(F(">> Trip di-reset"));
    siap = true; trip = false;
  }
  float target = 0;                                   // torsi yang diminta pengemudi (0..255)
  if (siap && !trip && !throttleNol)
    target = constrain((float)(adc - ADC_NOL) * 255.0 / (ADC_PENUH - ADC_NOL), 0, 255);

  unsigned long t = millis();

  // ---- 5. Sensor: arus (ACS712) dan RPM ----
  // Motor benar-benar diam (PWM 0 dan rpm 0) selama 0,5 s: arus baterai pasti 0,
  // jadi titik nol ACS712 boleh diperbarui supaya pergeseran kecil sensor tidak terbaca arus.
  bool motorDiam = (pwmF < 0.5) && (rpm < 1);
  if (!motorDiam) tDiamMulai = t;
  if (acsOK) {
    float arusBertanda = bacaArusACS(motorDiam && (t - tDiamMulai >= NOL_DIAM_MS));
    // Arus baterai di alat ini hanya satu arah (tidak ada pengereman regeneratif),
    // jadi dipakai nilai mutlak: arah pasang kabel di 2 sekrup ACS712 tidak berpengaruh.
    arus = fabs(arusBertanda);                                // proteksi: pembacaan cepat
    arusRata += (arusBertanda - arusRata) * ARUS_HALUS;       // tampilan: dihaluskan
    arusTampil = fabs(arusRata);
  }
  if (t - tRpm >= 100) {
    noInterrupts(); unsigned long p = pulsa; interrupts();
    jPulsa[jIdx] = p - pulsaLalu;
    jWaktu[jIdx] = t - tRpm;
    jIdx = (jIdx + 1) % N_JENDELA;
    pulsaLalu = p; tRpm = t;
    unsigned long sp = 0, sw = 0;
    for (uint8_t i = 0; i < N_JENDELA; i++) { sp += jPulsa[i]; sw += jWaktu[i]; }
    rpm = sp / PULSA_PER_PUTARAN * 60000.0 / sw;
  }

  // ---- 6. Traction control: lingkaran gesek ban ----
  float muG   = MU_JALAN[jalan] * GRAVITASI;                  // batas cengkeraman (m/s^2)
  float vUkur = rpm / 60.0 * KELILING_RODA_M;                 // kecepatan dari encoder (m/s)
  float vPred = pwmF / 255.0 * V_MAKS;                        // perkiraan dari torsi (tanpa jeda ukur)
  float v     = max(vUkur, vPred);                            // pakai yang lebih besar (lebih aman)
  float kLeng = tan(radians(abs(hpSetir) / RASIO_SETIR)) / WHEELBASE_M;   // 1/R (1/m)
  float ay    = v * v * kLeng;                                // percepatan menikung (m/s^2)
  float pakai = ay / muG;                                     // porsi cengkeraman terpakai menikung
  float sisa  = (pakai < 1.0) ? sqrt(1.0 - pakai * pakai) * MU_JALAN[jalan] / MU_JALAN[0] : 0;
  float fLaju = max(sisa, TC_LAJU_MIN);                       // pengali laju kenaikan torsi
  bool tcTahan  = pakai > TC_TAHAN;
  bool tcPotong = pakai > TC_POTONG;
  float rpmBatas = 0;                                         // 0 = tidak ada batas (setir lurus)
  if (kLeng > 0) rpmBatas = min(sqrt(TC_POTONG * muG / kLeng) / KELILING_RODA_M * 60.0, 9999.0);

  // ---- 7. Pembatas laju torsi, TC, limiter arus, trip ----
  float dt = t - tRamp; tRamp = t;
  float lajuMode  = 255.0 / RAMP_MS[modeIdx];                 // kenaikan PWM per ms (mode)
  float lajuNaik  = lajuMode * fLaju;                         // disesuaikan sisa cengkeraman
  float lajuTurun = 255.0 / TC_TURUN_MS;
  bool arusDibatasi = false, tcMemotong = false;
  float pwmSebelum = pwmF;                                    // torsi sebelum diubah (untuk log ramp)

  if (acsOK && arus > ARUS_TRIP_mA && !trip) {
    trip = true; pwmF = 0;
    if (sesiAktif) jumlahTrip++;
    Serial.print(F("!!! TRIP: arus ")); Serial.print(arus, 0);
    Serial.print(F(" mA, t=")); Serial.print(t); Serial.println(F(" ms. Lepas gas ke 0."));
  }

  if (trip) {
    pwmF = 0;
  } else if (acsOK && arus > ARUS_BATAS_mA) {
    arusDibatasi = true;
    pwmF -= lajuMode * 2 * dt;                    // turun 2x lebih cepat dari laju naik
    if (pwmF < 0) pwmF = 0;
  } else if (tcPotong && pwmF > 0) {
    tcMemotong = true;
    pwmF = min(target, pwmF - lajuTurun * dt);    // gas dilepas tetap langsung turun
    if (pwmF < 0) pwmF = 0;
  } else if (target > pwmF) {
    if (!tcTahan) {                               // naik bertahap (pembatas laju torsi)
      pwmF += lajuNaik * dt;
      if (pwmF > target) pwmF = target;
    }
  } else {
    pwmF = target;                                // gas dilepas: torsi langsung turun
  }
  analogWrite(PIN_PWM, (int)pwmF);

  // ---- 8. Status dan log ----
  bool kurang       = (target - pwmF) > 2;        // torsi masih di bawah permintaan gas
  bool tcMenahan    = kurang && (tcTahan || fLaju < 0.97);
  bool tcAktif      = tcMemotong || tcMenahan;
  bool rampMenahan  = kurang && !tcAktif;
  bool limiterAktif = rampMenahan || arusDibatasi || trip || tcAktif;
  int pwmPersen     = (int)(pwmF * 100 / 255);
  const char* status = trip ? "TRIP" : (!siap ? "THROTTLE->0" :
                       (arusDibatasi ? "LIMIT-ARUS" : (tcMemotong ? "TC-POTONG" :
                       (tcMenahan ? "TC" : (rampMenahan ? "RAMP" : "-")))));

  if (arusDibatasi && !arusBatasLalu) {
    Serial.print(F(">> LIMIT ARUS: ")); Serial.print(arus, 0); Serial.println(F(" mA, torsi diturunkan"));
  }
  arusBatasLalu = arusDibatasi;

  if (tcAktif && !tcLalu) {
    Serial.print(F(">> TRACTION CONTROL"));
    Serial.print(tcMemotong ? F(" (torsi diturunkan)") : F(" (torsi ditahan/diperlambat)"));
    Serial.print(F(": setir ")); Serial.print(hpSetir);
    Serial.print(F(" derajat, ")); Serial.print(vUkur * 3.6, 0);
    Serial.print(F(" km/jam, jalan ")); Serial.print(jalan ? F("BASAH") : F("KERING"));
    Serial.print(F(", cengkeraman terpakai ")); Serial.print(pakai * 100, 0); Serial.println(F("%"));
    if (sesiAktif) jumlahTC++;
  }
  tcLalu = tcAktif;

  // ---- 9. Log uji spesifikasi 1 (waktu ramp 0 -> 100%) ----
  // Mulai diukur saat torsi masih 0 dan gas mulai diinjak. Waktu mulai = putaran loop sebelumnya,
  // karena kenaikan torsi pertama sudah dihitung dari selang waktu dt.
  if (!rampDiukur && pwmSebelum < 0.5 && target > 0) {
    rampDiukur = true; rampTerganggu = false; rampGasPelan = false; tRampMulai = t - (unsigned long)dt;
  }
  if (rampDiukur) {
    if (tcAktif || arusDibatasi) rampTerganggu = true;
    // Torsi sempat menyusul gas sebelum gas penuh: yang membatasi gas, bukan pembatas laju
    if (pwmF > 12.75 && pwmF >= target - 0.5 && target < 254.5) rampGasPelan = true;
    if (target == 0 || trip) rampDiukur = false;
    else if (pwmF >= 254.5) {
      Serial.print(F(">> RAMP 0->maks (")); Serial.print(NAMA_MODE[modeIdx]);
      Serial.print(F("): ")); Serial.print(t - tRampMulai); Serial.print(F(" ms"));
      if (rampTerganggu) Serial.print(F("  [TC/arus ikut membatasi, bukan data spesifikasi]"));
      else if (rampGasPelan) Serial.print(F("  [gas tidak dihentak, bukan data spesifikasi]"));
      Serial.println();
      rampDiukur = false;
    }
  }

  // ---- 10. Alarm (spesifikasi 3) ----
  bool alarmThrottle = persen > BATAS_ALARM;
  if (alarmThrottle && !alarmLalu) {
    Serial.print(F(">> ALARM gas: ")); Serial.print(persen); Serial.print(F("%"));
    if (!sumberHP) { Serial.print(F(" (")); Serial.print(adc * 5.0 / 1023, 2); Serial.print(F(" V)")); }
    Serial.println();
  }
  alarmLalu = alarmThrottle;

  bool ledOn = alarmThrottle || limiterAktif;
  if (trip) ledOn = (t / 150) % 2;                           // kedip cepat saat trip
  digitalWrite(PIN_LED, ledOn);
  bool buzOn = trip || (alarmThrottle && (t % 1000) < 120);  // trip: bunyi terus; >50%: bip
  digitalWrite(PIN_BUZZER, buzOn);

  // ---- 11. Statistik sesi ----
  if (sesiAktif) {
    if (arus > arusPuncak) arusPuncak = arus;
    if (limiterAktif && !limiterLalu) jumlahLimiter++;
  }
  limiterLalu = limiterAktif;

  // ---- 12. Kirim data ke ESP32 lewat pin 10 (tidak muncul di Serial Monitor) ----
  if (t - tKirim >= KIRIM_MS) {
    tKirim = t;
    char kirim[110], ki[8], kr[8], ka[8], ekor[6];
    dtostrf(arusTampil, 1, 0, ki); dtostrf(rpm, 1, 0, kr); dtostrf(ay, 1, 1, ka);
    snprintf(kirim, sizeof(kirim), "$D,%s,%d,%d,%s,%s,%s,%d,%c,%d,%d,%c,%d,%s,%d",
             NAMA_MODE[modeIdx], persen, pwmPersen, ki, kr, status,
             sesiAktif ? 1 : 0, sumberHP ? 'H' : 'P', hpSetir, (int)rpmBatas,
             jalan ? 'B' : 'K', (int)(vUkur * 3.6 + 0.5), ka, (int)(MU_JALAN[jalan] * 100 + 0.5));
    uint8_t cs = 0;
    for (char* c = kirim + 1; *c; c++) cs ^= (uint8_t)*c;
    snprintf(ekor, sizeof(ekor), "*%02X", cs);
    keEsp.print(kirim);
    keEsp.println(ekor);
  }

  // ---- 13. Tampilan Serial Monitor (format tabel lama) & LCD ----
  if (t - tCetak >= 300) {
    tCetak = t;
    if (baris == 0)
      Serial.println(F("Throttle | PWM |   Arus   | A B | Pulsa  |  RPM | MODE SESI | Alarm"));
    baris = (baris + 1) % 15;                     // judul tabel tiap 15 baris
    noInterrupts(); unsigned long p = pulsa; interrupts();
    char buf[170], si[8], sr[8], sst[16], sfx[44];
    dtostrf(arusTampil, 5, 0, si); dtostrf(rpm, 5, 0, sr);
    const char* catatan = trip ? "  TRIP" : (!siap ? "  (gas ke 0 dulu)" :
                          (arusDibatasi ? "  LIMIT-ARUS" : (tcMemotong ? "  TC-POTONG" :
                          (tcMenahan ? "  TC" : (rampMenahan ? "  RAMP" : "")))));
    sst[0] = 0;
    if (hpSetir != 0) snprintf(sst, sizeof(sst), "  setir %+d", hpSetir);
    snprintf(sfx, sizeof(sfx), "%s%s%s", sumberHP ? "  [HP]" : "", sst, jalan ? "  BASAH" : "");
    snprintf(buf, sizeof(buf), "  %3d%%   | %3d%%| %s mA | %d %d | %6lu |%s | %s  %s  | %s%s%s",
             persen, pwmPersen, si,
             digitalRead(PIN_ENC_A), digitalRead(PIN_ENC_B), p, sr,
             NAMA_MODE[modeIdx], sesiAktif ? "ON " : "-  ",
             alarmThrottle ? "ON" : "-", catatan, sfx);
    Serial.println(buf);

    if (lcd) {
      char l1[17], l2[17];
      if (tTampilRingkasan && t - tTampilRingkasan < 4000) {
        snprintf(l1, sizeof(l1), "Sesi%4lus%5dmA", durasiSesi, (int)arusPuncak);
        snprintf(l2, sizeof(l2), "Lim%2u Trp%2u TC%2u", jumlahLimiter, jumlahTrip, jumlahTC);
      } else {
        char fs = sesiAktif ? 'S' : ' ';
        char sg = sumberHP ? 'H' : 'T';               // T = slide pot, H = HP
        if (trip)       snprintf(l1, sizeof(l1), "%s %c%3d%% TRIP %c", NAMA_MODE[modeIdx], sg, persen, fs);
        else if (!siap) snprintf(l1, sizeof(l1), "%s %c%3d%% P -- %c", NAMA_MODE[modeIdx], sg, persen, fs);
        else            snprintf(l1, sizeof(l1), "%s %c%3d%% P%3d%%%c", NAMA_MODE[modeIdx], sg, persen, pwmPersen, fs);
        char fl = trip ? '!' : (arusDibatasi ? 'A' : (tcAktif ? 'C' : (rampMenahan ? 'R' : ' ')));
        if (acsOK) snprintf(l2, sizeof(l2), "%4dmA %4drpm %c", (int)arusTampil, (int)rpm, fl);
        else       snprintf(l2, sizeof(l2), "ERR mA %4drpm %c", (int)rpm, fl);   // sensor arus gagal
      }
      lcd->setCursor(0, 0); lcd->print(l1);
      lcd->setCursor(0, 1); lcd->print(l2);
    }
  }
}