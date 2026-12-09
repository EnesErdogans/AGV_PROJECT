/*
  BÜYÜK AGV — Arduino Mega 2560 motor kontrolcüsü (2 × BTS7960)
  ------------------------------------------------------------------
  Raspberry Pi 4B'den seri (115200) ile komut alır, 2 DC motoru BTS7960 ile sürer.
  ESP32 YOK. Kol (Logitech F710) Pi'ye bağlıdır; Mega yalnızca motorları sürer.

  PINOUT — AGV_F710_ESP_NOW_FINAL_V5 ile BİREBİR AYNI (değiştirilmedi):
    Motor 1 (SOL) : RPWM D5   LPWM D6   R_EN D7   L_EN D8
    Motor 2 (SAĞ) : RPWM D9   LPWM D10  R_EN D11  L_EN D12
    D13 (L LED)   : durum LED'i
    ENKODER (yeni, v3):
      Enkoder 1 (Motor 1 / SOL) : A → D2 (INT)   B → D4
      Enkoder 2 (Motor 2 / SAĞ) : A → D3 (INT)   B → D24
      Enkoder VCC → Mega 5V, GND → Mega GND.  ⚠ Çıkışlar en fazla 5 V olmalı
      (12/24 V'luk enkoder kullanıyorsan bölücü ya da optokuplör şart).
      D18-D19 (Serial1) ve D20-D21 (I2C, ileride IMU) bilerek boş bırakıldı.
    BTS7960 VCC → Mega 5V, BTS7960 GND → Mega GND, R_IS / L_IS boş.

  Pi ↔ Mega bağlantısı (ikisi de aynı anda desteklenir, hangisini taktıysan o çalışır):
    • USB kablo (ÖNERİLEN, pinout'a hiç dokunmaz): Mega USB → Pi USB.
    • GPIO UART (isteğe bağlı): Pi pin 8 (GPIO14/TX) → Mega D19 (RX1)  [eski ESP kablosunun yeri]
                                Mega D18 (TX1) → 1 kΩ → Pi pin 10 (GPIO15/RX), aynı noktadan 2 kΩ → GND
                                Pi pin 6 (GND) ↔ Mega GND
      ⚠ Mega D18 5 V çıkış verir; Pi'ye bölücüsüz bağlarsan Pi'nin pini yanar.

  GÜVENLİK
    • 400 ms geçerli $M komutu gelmezse motorlar DURUR (komut watchdog'u).
    • Açılışta ve watchdog'dan sonra önce $M,0,0 (nötr) gelmeden hareket YOK.
    • Yön değiştirirken önce dur, 150 ms bekle, sonra ters yöne geç (V5'teki gibi).
    • Donanım watchdog'u: sketch donarsa Mega kendini resetler (motorlar durur).
    • Yazılım durdurma, donanımsal acil stop butonunun yerini TUTMAZ.

  Protokol (satır sonu \n, *XX = '$' ile '*' arasının XOR checksum'ı):
    Pi → Mega : $M,<sol>,<sağ>*XX  (-255..255)   $S*XX (dur)   $P,<n>*XX (ping)   $Q*XX (kimlik)
    Mega → Pi : $H,AGV_MEGA,3*XX   $T,<vbat_mV>,<pwmL>,<pwmR>,<flags>,<uptime_ms>*XX   $p,<n>*XX
                $C,<encL>,<encR>,<ms>*XX  (20 Hz, toplam enkoder sayısı + Mega zamanı; Pi farktan hız hesaplar)
*/

#include <avr/wdt.h>
#include <ctype.h>

// ======================= PINOUT (V5 ile aynı) =======================
// MOTOR 1 - SOL
const uint8_t M1_RPWM = 5;
const uint8_t M1_LPWM = 6;
const uint8_t M1_REN  = 7;
const uint8_t M1_LEN  = 8;
// MOTOR 2 - SAĞ
const uint8_t M2_RPWM = 9;
const uint8_t M2_LPWM = 10;
const uint8_t M2_REN  = 11;
const uint8_t M2_LEN  = 12;
// LED: LED_BUILTIN (D13)
// ENKODER (Motor 1 = sol, Motor 2 = sağ). A kanalları kesme (interrupt) pinlerinde.
const uint8_t ENC1_A = 2;    // INT4  (PE4)
const uint8_t ENC1_B = 4;    //       (PG5)
const uint8_t ENC2_A = 3;    // INT5  (PE5)
const uint8_t ENC2_B = 24;   //       (PA2)

// ======================= AYARLAR =======================
// Motor yönü ters ise burada değil, Pi'deki config.yaml → motors.invert_left / invert_right
// ayarını değiştirmen yeterli (yeniden yükleme gerekmez). Burası ikinci bir seçenek.
const bool INVERT_MOTOR_1 = false;
const bool INVERT_MOTOR_2 = false;

const int MAX_PWM = 255;                    // protokol sınırı (hız ayarı Pi'den yapılır)
const unsigned long WATCHDOG_MS = 400;      // komut gelmezse dur
const unsigned long REVERSE_DWELL_MS = 150; // yön değiştirmeden önce bekleme
const unsigned long TELEMETRY_MS = 100;     // 10 Hz telemetri
const uint8_t RAMP_STEP = 15;               // 10 ms'de en fazla PWM değişimi (ani akımı yumuşatır)
const unsigned long ENC_MS = 50;            // 20 Hz enkoder mesajı
#define ENC_ENABLED 1                       // enkoder takılı değilse de zararsız (sayı 0 kalır)
#define ENC_PULLUP  1                       // açık kollektörlü (NPN) enkoderler için iç pull-up. Push-pull ise de zarar vermez
#define USE_HW_WATCHDOG 1                   // Mega reset döngüsüne girerse (çok eski bootloader) 0 yap

// Batarya ölçümü V5 pinout'unda YOK. İstersen: Batarya+ → R1 → A0 → R2 → GND bağla,
// VBAT_ENABLED'i 1 yap ve VBAT_RATIO = (R1+R2)/R2 değerini gir. A0 en fazla 5 V görmeli!
#define VBAT_ENABLED 0
const uint8_t  VBAT_PIN   = A0;
const float    VBAT_RATIO = 6.0;            // örnek: 50k + 10k → 24 V'ta A0 = 4,0 V
const float    VREF       = 5.0;
const uint16_t LOWBAT_MV  = 21000;          // 24 V (6S/2×12V) için örnek eşik
// ======================================================

#define FLAG_WATCHDOG 1   // komut gelmiyor → motorlar durdu
#define FLAG_LOWBAT   2   // düşük batarya (VBAT_ENABLED=1 ise)
#define FLAG_NEUTRAL  4   // nötr ($M,0,0) bekleniyor

struct Link { HardwareSerial *s; char buf[64]; uint8_t len; };
Link links[2] = { { &Serial, {0}, 0 }, { &Serial1, {0}, 0 } };

int targetL = 0, targetR = 0, curL = 0, curR = 0;
unsigned long lastCmd = 0, lastTel = 0, lastRamp = 0, lastEnc = 0;
volatile long enc1 = 0, enc2 = 0;           // toplam sayım (yön işaretli)

// x2 çözme: A kanalının her kenarında B'ye bakılır. Yön ters çıkarsa Pi'de
// config.yaml → encoder.invert_left / invert_right ile düzelt (yeniden yükleme gerekmez).
// Hız için doğrudan port okuması (digitalRead ISR içinde yavaştır).
void isrEnc1() {
  bool a = PINE & _BV(4), b = PING & _BV(5);
  if (a == b) enc1--; else enc1++;
}
void isrEnc2() {
  bool a = PINE & _BV(5), b = PINA & _BV(2);
  if (a == b) enc2--; else enc2++;
}
unsigned long zeroUntilL = 0, zeroUntilR = 0;
bool watchdogTripped = true;
bool needNeutral = true;
float vbatFilt = 0;

uint8_t xorSum(const char *s, uint8_t n) { uint8_t c = 0; for (uint8_t i = 0; i < n; i++) c ^= s[i]; return c; }

void sendLine(const char *body) {
  char out[80];
  snprintf(out, sizeof(out), "$%s*%02X\n", body, xorSum(body, strlen(body)));
  Serial.print(out);       // USB
  Serial1.print(out);      // D18/TX1 (bağlı değilse zararsız)
}

// Tek BTS7960 sür. v: -255..255. 0 → EN'ler LOW (serbest, V5'teki gibi).
void driveBTS(uint8_t rpwm, uint8_t lpwm, uint8_t ren, uint8_t len, int v, bool invert) {
  if (invert) v = -v;
  v = constrain(v, -MAX_PWM, MAX_PWM);
  if (v == 0) {
    analogWrite(rpwm, 0);
    analogWrite(lpwm, 0);
    digitalWrite(ren, LOW);
    digitalWrite(len, LOW);
    return;
  }
  digitalWrite(ren, HIGH);
  digitalWrite(len, HIGH);
  if (v > 0) { analogWrite(lpwm, 0); analogWrite(rpwm, v); }
  else       { analogWrite(rpwm, 0); analogWrite(lpwm, -v); }
}

void applyMotors() {
  driveBTS(M1_RPWM, M1_LPWM, M1_REN, M1_LEN, curL, INVERT_MOTOR_1);
  driveBTS(M2_RPWM, M2_LPWM, M2_REN, M2_LEN, curR, INVERT_MOTOR_2);
}

void stopAll() {
  targetL = targetR = curL = curR = 0;
  applyMotors();
}

int rampTo(int cur, int tgt, unsigned long &zeroUntil, unsigned long now) {
  // Durmaya anında izin ver. Yön değiştirirken önce dur, 150 ms bekle, sonra rampa.
  if (tgt == 0) { if (cur) zeroUntil = now + REVERSE_DWELL_MS; return 0; }
  if ((cur > 0 && tgt < 0) || (cur < 0 && tgt > 0)) { zeroUntil = now + REVERSE_DWELL_MS; return 0; }
  if (cur == 0 && (long)(now - zeroUntil) < 0) return 0;
  if (tgt > cur) return min(cur + (int)RAMP_STEP, tgt);
  if (tgt < cur) return max(cur - (int)RAMP_STEP, tgt);
  return cur;
}

void handleLine(char *line) {
  if (line[0] != '$') return;
  char *star = strrchr(line, '*');
  if (!star || strlen(star) != 3 || !isxdigit(star[1]) || !isxdigit(star[2])) return;
  uint8_t n = star - line - 1;
  uint8_t cs = (uint8_t)strtol(star + 1, NULL, 16);
  if (xorSum(line + 1, n) != cs) return;
  *star = 0;
  char *body = line + 1;
  char type = body[0];

  if (type == 'M' && body[1] == ',') {
    char *p = body + 2;
    char *end;
    long l = strtol(p, &end, 10);
    if (end == p || *end != ',') return;
    p = end + 1;
    long r = strtol(p, &end, 10);
    if (end == p || *end != 0) return;
    if (l < -255 || l > 255 || r < -255 || r > 255) return;   // aralık dışı → yok say
    lastCmd = millis();
    watchdogTripped = false;
    if (needNeutral) {
      targetL = targetR = 0;
      if (l == 0 && r == 0) needNeutral = false;              // nötr geldi → hareket serbest
    } else {
      targetL = (int)l;
      targetR = (int)r;
    }
  } else if (type == 'S' && body[1] == 0) {
    stopAll();
  } else if (type == 'P' && body[1] == ',') {
    char out[24];
    snprintf(out, sizeof(out), "p,%s", body + 2);
    sendLine(out);
  } else if (type == 'Q' && body[1] == 0) {
    sendLine("H,AGV_MEGA,3");
  }
}

void readLink(Link &k) {
  while (k.s->available()) {
    char ch = k.s->read();
    if (ch == '\n' || ch == '\r') {
      if (k.len) { k.buf[k.len] = 0; handleLine(k.buf); k.len = 0; }
    } else if (ch == '$') {
      k.len = 0; k.buf[k.len++] = ch;        // yeni satır başı → senkronla
    } else if (k.len > 0 && k.len < sizeof(k.buf) - 1) {
      k.buf[k.len++] = ch;
    } else {
      k.len = 0;                              // '$' olmadan gelen çöp ya da taşma → at
    }
  }
}

uint16_t readVbatMv() {
#if VBAT_ENABLED
  float v = analogRead(VBAT_PIN) * VREF / 1023.0 * VBAT_RATIO;
  vbatFilt = vbatFilt * 0.8 + v * 0.2;
  return (uint16_t)(vbatFilt * 1000);
#else
  return 0;                                   // 0 = ölçüm yok (Pi arayüzde "—" gösterir)
#endif
}

void updateLed(unsigned long now) {
  // hızlı yanıp sönme : komut geliyor, sürüşe hazır (V5'teki gibi)
  // yavaş yanıp sönme : komut geliyor ama nötr ($M,0,0) bekleniyor
  // sönük            : komut yok (Pi programı çalışmıyor / kablo yok) → motorlar kapalı
  bool on;
  if (watchdogTripped)  on = false;
  else if (needNeutral) on = (now / 600) % 2 == 0;
  else                  on = (now / 180) % 2 == 0;
  digitalWrite(LED_BUILTIN, on ? HIGH : LOW);
}

void setup() {
  // Güvenli başlangıç: önce tüm motor pinleri LOW
  const uint8_t outs[] = { M1_RPWM, M1_LPWM, M1_REN, M1_LEN, M2_RPWM, M2_LPWM, M2_REN, M2_LEN };
  for (uint8_t i = 0; i < sizeof(outs); i++) { pinMode(outs[i], OUTPUT); digitalWrite(outs[i], LOW); }
  stopAll();
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  Serial.begin(115200);
  Serial1.begin(115200);
  pinMode(19, INPUT_PULLUP);    // D19/RX1 boştayken gürültü toplamasın (checksum zaten eler)

#if VBAT_ENABLED
  vbatFilt = analogRead(VBAT_PIN) * VREF / 1023.0 * VBAT_RATIO;
#endif
#if ENC_ENABLED
  const uint8_t encPins[] = { ENC1_A, ENC1_B, ENC2_A, ENC2_B };
  for (uint8_t i = 0; i < 4; i++) pinMode(encPins[i], ENC_PULLUP ? INPUT_PULLUP : INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC1_A), isrEnc1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC2_A), isrEnc2, CHANGE);
#endif
  sendLine("H,AGV_MEGA,3");
#if USE_HW_WATCHDOG
  wdt_enable(WDTO_500MS);
#endif
}

void loop() {
#if USE_HW_WATCHDOG
  wdt_reset();
#endif
  readLink(links[0]);
  readLink(links[1]);
  unsigned long now = millis();

  if (!watchdogTripped && now - lastCmd > WATCHDOG_MS) {
    watchdogTripped = true;
    needNeutral = true;                       // iletişim dönünce önce nötr gerekir
    targetL = targetR = 0;
  }

  if (now - lastRamp >= 10) {                 // 100 Hz rampa
    lastRamp = now;
    curL = rampTo(curL, targetL, zeroUntilL, now);
    curR = rampTo(curR, targetR, zeroUntilR, now);
    applyMotors();
  }

  if (now - lastTel >= TELEMETRY_MS) {
    lastTel = now;
    uint16_t mv = readVbatMv();
    uint8_t flags = (watchdogTripped ? FLAG_WATCHDOG : 0)
                  | ((VBAT_ENABLED && mv > 3000 && mv < LOWBAT_MV) ? FLAG_LOWBAT : 0)
                  | (needNeutral ? FLAG_NEUTRAL : 0);
    char out[64];
    snprintf(out, sizeof(out), "T,%u,%d,%d,%u,%lu", mv, curL, curR, flags, now);
    sendLine(out);
  }
#if ENC_ENABLED
  if (now - lastEnc >= ENC_MS) {
    lastEnc = now;
    noInterrupts();
    long e1 = enc1, e2 = enc2;                // 32 bit okuma kesmeyle bölünmesin
    interrupts();
    char out[48];
    snprintf(out, sizeof(out), "C,%ld,%ld,%lu", e1, e2, now);
    sendLine(out);
  }
#endif
  updateLed(now);
}
