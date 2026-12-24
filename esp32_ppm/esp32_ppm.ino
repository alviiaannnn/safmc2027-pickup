/* USB -> PPM untuk jack trainer RadioMaster Pocket. Papan: ESP32-C6 (Arduino core esp32 3.x).

   Sambungan : PIN_PPM --- resistor 1k --- ujung (tip) jack 3,5 mm,  GND --- badan (sleeve) jack
   Radio     : Model > Trainer mode "Master/Jack". TR1 = maju/mundur (untuk CH9), TR2 = kiri/kanan (untuk CH10)
   Perintah  : $R,<maju>,<kanan>*<cek>\n   nilai -100..100, cek = XOR semua huruf di antara $ dan * (dua digit hex)
               contoh roda diam: $R,0,0*52

   Pengaman  : tidak ada perintah sah 150 ms -> kedua kanal netral
               tidak ada perintah sah 1 detik -> pulsa berhenti, radio menganggap trainer lepas dan kendali kembali ke pilot
   WiFi dan Bluetooth tidak pernah dinyalakan.
   Tools > USB CDC On Boot: "Enabled" bila memakai port USB bawaan ESP32-C6, "Disabled" bila memakai port UART/COM. */

const int PIN_PPM = 4;
const int KANAL = 8;
const uint32_t PULSA_US = 300, BINGKAI_US = 22500, NETRAL_MS = 150, PUTUS_MS = 1000;

int nilai[2] = {0, 0};
uint32_t waktuPerintah = 0;
bool pernah = false;

bool baca(const char *s) {                       // "$R,50,-20*XX" -> nilai[]
  if (s[0] != '$') return false;
  uint8_t cek = 0;
  const char *p = s + 1;
  while (*p && *p != '*') cek ^= (uint8_t)*p++;
  if (*p != '*') return false;
  char *akhir;
  unsigned long c = strtoul(p + 1, &akhir, 16);
  if (akhir != p + 3 || c != cek) return false;
  int a, b, n = 0;
  if (sscanf(s, "$R,%d,%d%n", &a, &b, &n) != 2 || s[n] != '*' || abs(a) > 100 || abs(b) > 100) return false;
  nilai[0] = a;
  nilai[1] = b;
  return true;
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(0);                      // jangan menunggu bila komputer tidak membaca
#endif
  if (!rmtInit(PIN_PPM, RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, 1000000)) while (true) delay(1000);   // 1 tick = 1 us; tanpa pulsa = pilot tetap memegang kendali
  rmtSetEOT(PIN_PPM, HIGH);
}

void loop() {
  static char baris[32];
  static uint8_t n = 0;
  static uint32_t lapor = 0;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      baris[n] = 0;
      if (n && baca(baris)) { waktuPerintah = millis(); pernah = true; }
      n = 0;
    } else if (n < sizeof(baris) - 1) baris[n++] = c;
    else { n = 0; baris[0] = 0; }                // baris terlalu panjang: buang
  }

  uint32_t umur = millis() - waktuPerintah;
  bool kirim = pernah && umur < PUTUS_MS, segar = umur < NETRAL_MS;
  if (millis() - lapor > 250) {
    lapor = millis();
    Serial.printf("S,%d,%d,%d\n", kirim ? (segar ? 2 : 1) : 0, segar && kirim ? nilai[0] : 0, segar && kirim ? nilai[1] : 0);   // 2 = perintah aktif, 1 = netral, 0 = pulsa berhenti
  }
  if (!kirim) { delay(5); return; }

  rmt_data_t d[KANAL + 1];
  uint32_t sisa = BINGKAI_US;
  for (int i = 0; i <= KANAL; i++) {             // EdgeTX: 1500 us = 0%, 988..2012 us = -100..100%, jeda antar bingkai 4..19 ms
    uint32_t us = i == KANAL ? sisa : 1500 + (i < 2 && segar ? nilai[i] * 512 / 100 : 0);
    sisa -= us;
    d[i].level0 = LOW;
    d[i].duration0 = PULSA_US;
    d[i].level1 = HIGH;
    d[i].duration1 = us - PULSA_US;
  }
  rmtWrite(PIN_PPM, d, KANAL + 1, 100);          // selesai setelah satu bingkai (22,5 ms); bila program macet, pulsa ikut berhenti
}
