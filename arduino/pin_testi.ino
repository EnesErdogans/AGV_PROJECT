/*
  AGV PIN TESTİ — 2 × BTS7960, her pini tek tek dener.
  ------------------------------------------------------------
  Beklenen (V5) pinout:
    Motor 1 (SOL) : RPWM D5   LPWM D6   R_EN D7   L_EN D8
    Motor 2 (SAĞ) : RPWM D9   LPWM D10  R_EN D11  L_EN D12

  KULLANIM
    1. Mega'yı PC'ye tak, bu kodu yükle.
    2. Seri Monitör: 115200 baud, satır sonu "Newline".
    3. Her adımda Enter'a bas → motor 3 sn döner, sonra durur.
       Ne olduğunu not et (hangi teker, hangi yön, hiç dönmedi mi).
    Komutlar:  Enter = sonraki adım   r = aynı adımı tekrarla   b = bir önceki adım
               p120  = PWM'i 120 yap (varsayılan 80)            0 = başa dön
  ⚠ TEKERLER HAVADA, ACİL STOP ELİNİN ALTINDA.
*/

const uint8_t PWM_PINS[] = { 5, 6, 9, 10 };
const uint8_t EN_PINS[]  = { 7, 8, 11, 12 };
const unsigned long RUN_MS = 3000;
int pwmVal = 80;

struct Step {
  const char *ad;        // ne deneniyor
  int8_t pwm1, pwm2;     // PWM verilecek pinler (-1 = yok)
  int8_t enOff;          // LOW yapılacak EN pini (-1 = hepsi HIGH, -2 = hepsi LOW)
  const char *beklenen;  // V5 pinout'una göre beklenen sonuç
};

const Step STEPS[] = {
  // --- A) Hiç PWM yok: hiçbir şey dönmemeli ---
  { "EN 7,8,11,12 HIGH, PWM yok",          -1, -1, -1, "HICBIR MOTOR DONMEMELI" },
  // --- B) Her PWM pini tek başına (tüm EN'ler HIGH) ---
  { "D5 PWM  (SOL RPWM)",                   5, -1, -1, "SOL motor ILERI" },
  { "D6 PWM  (SOL LPWM)",                   6, -1, -1, "SOL motor GERI" },
  { "D9 PWM  (SAG RPWM)",                   9, -1, -1, "SAG motor ILERI" },
  { "D10 PWM (SAG LPWM)",                  10, -1, -1, "SAG motor GERI" },
  // --- C) EN pinleri: D5 PWM'deyken EN'leri tek tek LOW yap ---
  { "D5 PWM + D7 LOW  (SOL R_EN kapali)",   5, -1,  7, "SOL motor DURMALI / donmemeli" },
  { "D5 PWM + D8 LOW  (SOL L_EN kapali)",   5, -1,  8, "SOL motor DURMALI / donmemeli" },
  { "D5 PWM + D11 LOW (SAG R_EN kapali)",   5, -1, 11, "SOL motor ILERI (etkilenmemeli)" },
  { "D5 PWM + D12 LOW (SAG L_EN kapali)",   5, -1, 12, "SOL motor ILERI (etkilenmemeli)" },
  // --- D) EN pinleri: D9 PWM'deyken EN'leri tek tek LOW yap ---
  { "D9 PWM + D7 LOW  (SOL R_EN kapali)",   9, -1,  7, "SAG motor ILERI (etkilenmemeli)" },
  { "D9 PWM + D8 LOW  (SOL L_EN kapali)",   9, -1,  8, "SAG motor ILERI (etkilenmemeli)" },
  { "D9 PWM + D11 LOW (SAG R_EN kapali)",   9, -1, 11, "SAG motor DURMALI / donmemeli" },
  { "D9 PWM + D12 LOW (SAG L_EN kapali)",   9, -1, 12, "SAG motor DURMALI / donmemeli" },
  // --- E) Birlikte ---
  { "D5 + D9  (ikisi ileri)",               5,  9, -1, "IKISI ILERI (arac ileri)" },
  { "D6 + D10 (ikisi geri)",                6, 10, -1, "IKISI GERI (arac geri)" },
  { "D5 + D10 (sol ileri, sag geri)",       5, 10, -1, "YERINDE SAGA DONUS" },
};
const uint8_t N = sizeof(STEPS) / sizeof(STEPS[0]);
int cur = 0;

void allOff() {
  for (uint8_t p : PWM_PINS) analogWrite(p, 0);
  for (uint8_t p : EN_PINS) digitalWrite(p, LOW);
  digitalWrite(LED_BUILTIN, LOW);
}

void runStep(int i) {
  const Step &s = STEPS[i];
  Serial.println();
  Serial.print(F("ADIM ")); Serial.print(i); Serial.print(F(" / ")); Serial.print(N - 1);
  Serial.print(F("   PWM=")); Serial.println(pwmVal);
  Serial.print(F("  Deneniyor : ")); Serial.println(s.ad);
  Serial.print(F("  Beklenen  : ")); Serial.println(s.beklenen);

  allOff();
  delay(300);
  for (uint8_t p : EN_PINS) digitalWrite(p, (s.enOff == -2 || p == s.enOff) ? LOW : HIGH);
  digitalWrite(LED_BUILTIN, HIGH);
  if (s.pwm1 >= 0) analogWrite(s.pwm1, pwmVal);
  if (s.pwm2 >= 0) analogWrite(s.pwm2, pwmVal);
  Serial.println(F("  >>> CALISIYOR (3 sn) — tekerleri izle"));
  delay(RUN_MS);
  allOff();
  Serial.println(F("  DURDU. Ne oldugunu not et.  [Enter: sonraki | r: tekrar | b: geri]"));
}

void setup() {
  for (uint8_t p : PWM_PINS) pinMode(p, OUTPUT);
  for (uint8_t p : EN_PINS) pinMode(p, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  allOff();
  Serial.begin(115200);
  delay(500);
  Serial.println(F("=== AGV PIN TESTI (BTS7960) ==="));
  Serial.println(F("Tekerler havada mi? Acil stop hazir mi?"));
  Serial.println(F("Baslamak icin Enter'a bas. (p120 = PWM 120, 0 = basa don)"));
}

void loop() {
  if (!Serial.available()) return;
  String in = Serial.readStringUntil('\n');
  in.trim();
  if (in.startsWith("p") || in.startsWith("P")) {
    pwmVal = constrain(in.substring(1).toInt(), 0, 255);
    Serial.print(F("PWM = ")); Serial.println(pwmVal);
    return;
  }
  if (in == "0") { cur = 0; Serial.println(F("Basa donuldu.")); return; }
  int i = cur;
  if (in == "r" || in == "R") i = max(0, cur - 1);
  else if (in == "b" || in == "B") i = max(0, cur - 2);
  if (i >= N) { Serial.println(F("\nTEST BITTI. Tabloyu Claude'a gonder. (0 = basa don)")); return; }
  runStep(i);
  cur = i + 1;
}
