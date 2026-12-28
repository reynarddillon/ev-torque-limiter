# Pembatas Laju Torsi dan Arus Puncak Motor EV

Prototipe skala kecil pengendali motor mobil listrik. Alat ini membatasi
**seberapa cepat** torsi naik, bukan seberapa besar tenaganya, supaya
pengemudi baru tidak kaget oleh torsi instan.

Tugas Besar EL2150 Sistem Digital dan Mikroprosesor, STEI ITB, 2026 (Kelompok K1-06).

![Foto alat](images/alat.jpg)

**[Laporan lengkap (PDF)](docs/laporan.pdf)**

## Fitur

- **Pembatas laju torsi:** PWM naik dari 0 ke 100% dalam 1,5 s (mode PEMULA) atau 0,5 s (mode NORMAL). Tenaga maksimum tetap 100%.
- **Traction control berbasis model:** menghitung percepatan menikung dari kecepatan dan sudut setir. Torsi ditahan di atas 85% batas cengkeraman ban dan diturunkan di atas 95%.
- **Alarm gas:** LED dan buzzer aktif saat gas melewati 50%.
- **Pengaman:** motor baru bisa berputar setelah gas pernah di posisi 0, dan gas dari HP menjadi 0 jika sinyalnya hilang lebih dari 0,5 s.
- **Proteksi arus:** torsi diturunkan di atas 1000 mA dan motor diputus di atas 1500 mA. Kalau sensor arus gagal saat dinyalakan, proteksi ini mati dan LCD menampilkan `ERR mA`.
- **Dashboard web:** dilayani ESP32 lewat WiFi sendiri, dibuka dari HP atau tablet.

| Dashboard | Lingkaran gesek ban dan grafik torsi |
|---|---|
| <img src="images/dashboard.jpg" width="320" alt="Dashboard dengan speedometer, pilihan kondisi jalan, dan setir"> | <img src="images/dashboard-grafik.jpg" width="320" alt="Grafik gas dihentak sementara torsi naik bertahap"> |

Di grafik kanan, garis abu-abu adalah gas yang dihentak dan garis biru adalah torsi yang diberikan.

## Cara kerja

![Diagram blok](images/diagram-blok.png)

Semua keputusan torsi dan keselamatan diambil Arduino Uno. ESP32 hanya menjadi
antarmuka, jadi motor tetap aman jika WiFi terputus.

<details>
<summary>Diagram alir program</summary>

![Diagram alir](images/diagram-alir.png)

</details>

## Perangkat keras

| Komponen | Fungsi |
|---|---|
| Arduino Uno | Pengendali utama |
| ESP32 Dev Module | WiFi dan dashboard |
| Motor DC 12 V JGA25-370 + encoder Hall | Mewakili motor penggerak |
| Modul MOSFET AOD4184 + dioda 1N5822 | Mengatur daya motor |
| ACS712 5A | Sensor arus |
| Potensiometer 10 kΩ | Pedal gas |
| LCD 16x2 I2C, LED, buzzer aktif | Tampilan dan alarm |
| Baterai 3S 18650, BMS 10 A, sekering 5 A | Sumber daya dan pengaman |

![Skematik rangkaian](images/skematik.png)

<details>
<summary>Daftar pin Arduino Uno</summary>

| Pin | Terhubung ke |
|---|---|
| A0 | Potensiometer gas |
| A1 | ACS712 OUT |
| A4, A5 | SDA, SCL LCD I2C |
| D2, D3 | Encoder kanal A, B |
| D4, D5 | Tombol MODE, SESI |
| D7, D8 | LED, buzzer |
| D9 | PWM ke MOSFET |
| D10 | ke ESP32 D16, lewat pembagi tegangan 1 kΩ/2 kΩ |
| D12 | dari ESP32 D17 |

</details>

## Cara menjalankan

Dibuat dengan Arduino IDE 2.3.10.

| Papan | Paket board | Library |
|---|---|---|
| Arduino Uno | Arduino AVR Boards 1.8.8 | LiquidCrystal I2C 2.0.0 (Frank de Brabander) |
| ESP32 Dev Module | esp32 by Espressif Systems 3.3.12 | bawaan paket |

1. Lepas baterai motor sebelum upload.
2. Upload `TUBES_UNO_V2/TUBES_UNO_V2.ino` ke Arduino Uno.
3. Ganti `GANTI_SANDI` di `TUBES_ESP32_V2/TUBES_ESP32_V2.ino` (minimal 8 karakter), lalu upload ke ESP32.
4. Posisikan gas di 0, nyalakan Uno, tunggu pesan "motor siap", baru pasang baterai.
5. Sambungkan HP ke WiFi `EV-Limiter-K1-06`, lalu buka `http://192.168.4.1`.

Tombol MODE ditekan singkat untuk ganti PEMULA/NORMAL, atau ditahan 1 detik
untuk memindahkan kendali gas ke HP. Tombol SESI mencatat ringkasan berkendara.

## Hasil pengujian

Motor diuji tanpa beban.

| Pengujian | Target | Hasil |
|---|---|---|
| Waktu torsi 0 ke 100%, mode PEMULA | 1,5 s | 1,503 s dan 1,502 s ([log](docs/log-serial-uno.txt)) |
| Ambang alarm gas | di atas 50% | aktif di 51% saat gas digeser pelan ([log](docs/log-serial-uno.txt)) |
| Tombol MODE ditekan 10 kali | 10 perubahan | 10 perubahan |

Putaran motor saat traction control bekerja:

| Mode | Jalan | Setir | RPM |
|---|---|---|---|
| PEMULA | Basah | Lurus | 635 |
| PEMULA | Basah | Belok | 404 |
| PEMULA | Kering | Belok | 432 |
| NORMAL | Basah | Belok | 458 |
| NORMAL | Kering | Belok | 496 |

## Batasan

- Proteksi arus belum pernah terpicu saat pengujian, karena motor diuji tanpa beban. Batas 1000 mA dan 1500 mA masih nilai sementara.
- Waktu torsi mode NORMAL (0,5 s) belum ada di log pengujian.
- Program berhenti sebentar saat bip tombol (sekitar 0,2 s), dan selama itu arus tidak dipantau.
- Traction control memakai perhitungan model, bukan pengukuran selip roda.
- Kondisi jalan (kering atau basah) dipilih manual.
- ACS712 5A membaca sekitar 26 mA per langkah ADC, jadi arus tanpa beban terbaca kasar.
- Angka km/jam adalah kecepatan setara dengan acuan Wuling Air ev, bukan kecepatan sungguhan.

## Tim

- Reynard Dillon
- Rekan satu tim

## Lisensi

[MIT](LICENSE)
