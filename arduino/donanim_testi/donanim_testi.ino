/*
  DONANIM TESTİ — Pi'siz, protokolsüz. (BÜYÜK AGV, 2 × BTS7960, V5 pinout)
  Mega açılınca motorları sırayla DÜŞÜK PWM ile çalıştırır, Seri Monitör'e (115200)
  ne yaptığını yazar. Sonra durur. Tekrar için Mega'nın RESET tuşuna bas.
    Motor 1 (SOL) : RPWM D5  LPWM D6  R_EN D7  L_EN D8
    Motor 2 (SAĞ) : RPWM D9  LPWM D10 R_EN D11 L_EN D12
  ⚠ TEKERLERİ YERDEN KALDIR, acil stop elinin altında olsun.
  Bittiğinde AGV koduna dönmek için: bash tools/arduino-yukle.sh
*/
const int TEST_PWM = 80;      // ilk test için düşük tutuldu

const int M1_RPWM = 5, M1_LPWM = 6, M1_REN = 7, M1_LEN = 8;
const int M2_RPWM = 9, M2_LPWM = 10, M2_REN = 11, M2_LEN = 12;

void motor(int rp, int lp, int ren, int len, int hiz) {   // hiz: -255..255
  if (hiz == 0) {
    analogWrite(rp, 0); analogWrite(lp, 0);
    digitalWrite(ren, LOW); digitalWrite(len, LOW);
    return;
  }
  digitalWrite(ren, HIGH); digitalWrite(len, HIGH);
  if (hiz > 0) { analogWrite(lp, 0); analogWrite(rp, hiz); }
  else         { analogWrite(rp, 0); analogWrite(lp, -hiz); }
}
void sol(int h) { motor(M1_RPWM, M1_LPWM, M1_REN, M1_LEN, h); }
void sag(int h) { motor(M2_RPWM, M2_LPWM, M2_REN, M2_LEN, h); }

void adim(const char *ad, int l, int r, int ms) {
  Serial.print(ad); Serial.print("   (sol="); Serial.print(l);
  Serial.print(", sag="); Serial.print(r); Serial.println(")");
  digitalWrite(LED_BUILTIN, HIGH);
  sol(l); sag(r);
  delay(ms);
  sol(0); sag(0);
  digitalWrite(LED_BUILTIN, LOW);
  delay(1000);                           // her adım arasında tam dur
}

void setup() {
  const int pins[] = { M1_RPWM, M1_LPWM, M1_REN, M1_LEN, M2_RPWM, M2_LPWM, M2_REN, M2_LEN };
  for (int p : pins) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.begin(115200);
  delay(3000);
  Serial.println("TEST BASLIYOR (BTS7960, V5 pinout)");
  adim("1) SOL ileri        ",  TEST_PWM, 0, 2000);
  adim("2) SOL geri         ", -TEST_PWM, 0, 2000);
  adim("3) SAG ileri        ", 0,  TEST_PWM, 2000);
  adim("4) SAG geri         ", 0, -TEST_PWM, 2000);
  adim("5) IKISI ileri      ",  TEST_PWM,  TEST_PWM, 2000);
  adim("6) IKISI geri       ", -TEST_PWM, -TEST_PWM, 2000);
  adim("7) yerinde SAGA don ",  TEST_PWM, -TEST_PWM, 2000);
  Serial.println("TEST BITTI.");
}

void loop() {}
