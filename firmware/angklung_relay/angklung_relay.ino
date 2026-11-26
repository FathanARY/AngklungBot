/*
 * ROBOT ANGKLUNG 8 NADA - KONTROL SERIAL (PYTHON HAND TRACKING)
 * Hardware : Arduino Uno + Modul Relay 8-Channel HL-58S (Active LOW) + Aktuator/Solenoid 12V
 * Wiring   : D2..D9 -> IN1..IN8 | 5V -> VCC | GND -> GND
 * Protokol : Menerima karakter tunggal '0' (diam) atau '1'..'8' (nada Do..Do') pada 9600 baud
 *
 * Penyesuaian stabilitas USB/EMI:
 * - Baud rate diturunkan ke 9600 (lebih tahan noise dibanding 115200)
 * - Durasi ON/OFF relay dinaikkan ke 85ms untuk mengurangi frekuensi percikan Back-EMF
 * - Jeda aman (dead-time) 15ms saat berpindah relay agar tidak ada dua koil bertabrakan
 */

const bool RELAY_ACTIVE_LOW = true;
const int pinRelay[8] = {2, 3, 4, 5, 6, 7, 8, 9};

// Timing getaran solenoid/aktuator (85ms ON / 85ms OFF)
const unsigned long DURASI_ON  = 85;        // relay nyala (ms) -> aktuator menyentak
const unsigned long DURASI_OFF = 85;        // relay mati (ms)  -> aktuator kembali
const unsigned long JEDA_PINDAH_RELAY = 15; // jeda mati total sebelum pindah ke relay lain (ms)

int nadaAktif = 0;                          // 0 = diam, 1..8 = nada yang sedang aktif
unsigned long jadwalGanti = 0;
bool nyala = false;
bool tungguJedaPindah = false;

void setRelay(int pin, bool hidup) {
  if (RELAY_ACTIVE_LOW) {
    digitalWrite(pin, hidup ? LOW : HIGH);
  } else {
    digitalWrite(pin, hidup ? HIGH : LOW);
  }
}

void matikanSemua() {
  for (int i = 0; i < 8; i++) {
    setRelay(pinRelay[i], false);
  }
  nyala = false;
  tungguJedaPindah = false;
}

void setup() {
  Serial.begin(9600);

  // Inisialisasi awal agar relay tidak berkedip saat Arduino boot
  for (int i = 0; i < 8; i++) {
    setRelay(pinRelay[i], false);
    pinMode(pinRelay[i], OUTPUT);
    setRelay(pinRelay[i], false);
  }
}

void loop() {
  unsigned long sekarang = millis();

  // 1. Baca perintah nada dari Python ('0' s.d. '8')
  while (Serial.available() > 0) {
    char c = Serial.read();

    if (c >= '0' && c <= '8') {
      int nadaBaru = c - '0';

      // Eksekusi hanya saat nada berubah agar ritme getaran tidak terputus
      if (nadaBaru != nadaAktif) {
        bool sebelumnyaAktif = (nadaAktif != 0);
        matikanSemua();
        nadaAktif = nadaBaru;

        if (nadaAktif >= 1 && nadaAktif <= 8) {
          if (sebelumnyaAktif) {
            // Beri jeda singkat sebelum menyalakan relay baru (non-blocking)
            tungguJedaPindah = true;
            jadwalGanti = sekarang + JEDA_PINDAH_RELAY;
          } else {
            // Langsung sentak pertama kali tanpa jeda awal
            nyala = true;
            setRelay(pinRelay[nadaAktif - 1], true);
            jadwalGanti = sekarang + DURASI_ON;
          }
        }
      }
    }
  }

  // 2. Teruskan denyut ON/OFF selama nada masih aktif (non-blocking)
  if (nadaAktif >= 1 && nadaAktif <= 8) {
    if ((long)(sekarang - jadwalGanti) >= 0) {
      if (tungguJedaPindah) {
        tungguJedaPindah = false;
        nyala = true;
        setRelay(pinRelay[nadaAktif - 1], true);
        jadwalGanti = sekarang + DURASI_ON;
      } else {
        nyala = !nyala;
        setRelay(pinRelay[nadaAktif - 1], nyala);
        jadwalGanti = sekarang + (nyala ? DURASI_ON : DURASI_OFF);
      }
    }
  }
}
