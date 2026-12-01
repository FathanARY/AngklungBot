# AngklungBot

AngklungBot adalah prototipe robot yang memainkan delapan nada angklung melalui isyarat satu tangan. Webcam menangkap gerakan jari, lalu OpenCV dan MediaPipe mengenali isyaratnya. Program Python mengirim kode nada lewat USB serial ke Arduino Uno, yang mengendalikan aktuator pada kanal relay sesuai nada.

## Status proyek dan demo

Per 1 Desember 2026, robot fisik sudah selesai dirakit. Dalam demo, pemain memilih nada dengan isyarat satu tangan di depan kamera laptop.

[Unduh video demo AngklungBot (MP4, 28 detik)](docs/angklungbot-demo.mp4?raw=true)

## Coba dengan webcam

Siapkan Python 3.12, webcam, dan desktop yang bisa menampilkan jendela OpenCV. Paket MediaPipe yang dipakai tersedia untuk Windows dan Linux x86-64 serta macOS 11 ke atas. Unduh atau klon repositori ini, lalu buka terminal di folder `AngklungBot`.

**Windows (PowerShell)**

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe hand_tracking.py
```

**Linux atau macOS**

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python hand_tracking.py
```

Lepas kabel USB Arduino dan perangkat USB serial lain untuk mencoba mode simulasi. Aplikasi tetap menampilkan hasil deteksi dan mencetak kode nada ke terminal. Hadapkan telapak tangan ke kamera dengan jari mengarah ke atas. Tekan `q` atau `Esc` saat jendela kamera aktif untuk keluar.

Gunakan `--camera 0` untuk memilih kamera dan `--port COM3` (Windows) atau `--port /dev/ttyACM0` (Linux) untuk memilih port secara manual. Ganti nomor sesuai perangkat. Lihat `--help` untuk semua opsi. Versi MediaPipe di `requirements.txt` menyediakan API `mediapipe.solutions.hands` yang dipakai aplikasi.

## Gestur, nada, dan kanal relay

Tunjukkan jari yang disebut di tabel dan tekuk jari lainnya. Firmware menerima kode ASCII `0` sampai `8` pada 9600 baud.

| Kode | Gestur | Nada | Pin Arduino | Input relay |
| --- | --- | --- | --- | --- |
| `0` | Turunkan tangan dari kamera atau gunakan gestur di luar tabel | Diam | – | – |
| `1` | Telunjuk | Do | D2 | IN1 |
| `2` | Telunjuk dan jari tengah | Re | D3 | IN2 |
| `3` | Telunjuk, jari tengah, dan jari manis | Mi | D4 | IN3 |
| `4` | Empat jari selain jempol | Fa | D5 | IN4 |
| `5` | Semua jari terbuka | Sol | D6 | IN5 |
| `6` | Jempol dan kelingking | La | D7 | IN6 |
| `7` | Jempol dan telunjuk | Si | D8 | IN7 |
| `8` | Kepalan tangan | Do tinggi | D9 | IN8 |

## Pasang firmware pada Arduino Uno

1. Siapkan Arduino Uno, modul relay 8 kanal aktif-LOW HL-58S, aktuator atau solenoid 12 V, catu daya 12 V yang sesuai, dan angklung pada nada yang ingin dimainkan.
2. Buka [sketch Arduino](firmware/angklung_relay/angklung_relay.ino) di Arduino IDE. Pilih board **Arduino Uno** dan port yang sesuai, lalu unggah sketch.
3. Sambungkan pin D2–D9 ke IN1–IN8 sesuai tabel. Sketch memakai koneksi logika 5 V ke VCC dan GND ke GND. Hubungkan catu 12 V ke sisi beban melalui kontak relay sesuai spesifikasi modul dan solenoid. Jauhkan 12 V dari pin logika Arduino.
4. Tutup Serial Monitor, lalu jalankan kembali program Python dengan Arduino terhubung. Pakai `--port` jika deteksi otomatis memilih perangkat lain.

Saat nada aktif, relay bergantian menyala dan mati setiap 85 ms. Firmware menonaktifkan semua kanal selama 15 ms saat berpindah nada. Label “Servo” di jendela kamera merujuk ke kanal nada pada tabel. Jika sambungan serial putus ketika Arduino masih menyala, nada terakhir bisa terus aktif. Matikan catu aktuator sebelum mengubah kabel.

Folder sumber memuat firmware dan aplikasi pelacak tangan. Skema rangkaian lengkap dan rancangan mekanis diperlukan untuk mereplikasi perangkat fisik secara persis.

## Tim

- Muhammad Andri Firmansyah
- Dhaifan Ramadhani Juliawan
- Muhammad Haidar Arkan
- Fathan Ariiq Rasbi Yalis
- M. Rafif Widyadhana

## Lisensi

Kode AngklungBot dirilis dengan [Lisensi MIT](LICENSE).
