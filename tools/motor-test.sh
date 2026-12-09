#!/usr/bin/env bash
# Motor testi — arayüzden bağımsız, Mega'ya doğrudan komut gönderir.
# ⚠ ÖNCE TEKERLERİ YERDEN KALDIR (aracı takozların üstüne koy), acil stop elinin altında olsun.
#   bash tools/motor-test.sh          (PWM 80 — düşük, güvenli)
#   bash tools/motor-test.sh 140      (daha güçlü)
set -e
PWM="${1:-80}"
PORT=""
for p in /dev/rover-arduino /dev/serial/by-id/*rduino* /dev/ttyACM* /dev/serial0; do
  [ -z "$PORT" ] && [ -e "$p" ] && PORT="$p"
done
[ -z "$PORT" ] && { echo "!! Arduino bulunamadı"; exit 1; }
echo "Port: $PORT"
# servis "aktif" değil de "yeniden başlıyor" olabilir → kurulu ise her durumda durdur
WAS_ACTIVE=0
if systemctl is-enabled --quiet agv 2>/dev/null || systemctl is-active --quiet agv; then
  WAS_ACTIVE=1; sudo systemctl stop agv
fi
trap '[ $WAS_ACTIVE = 1 ] && sudo systemctl start agv' EXIT
read -p "Tekerler yerden kalktı mı? Teste başlamak için Enter (iptal: Ctrl+C) " _
python3 - "$PORT" "$PWM" <<'PY'
import sys, time, serial
port, pwm = sys.argv[1], int(sys.argv[2])
def enc(*f):
    body = ",".join(map(str, f)); c = 0
    for ch in body: c ^= ord(ch)
    return f"${body}*{c:02X}\n".encode()
def dec(line):
    line = line.strip()
    if not line.startswith("$") or "*" not in line: return None
    body, _, cs = line[1:].rpartition("*"); c = 0
    for ch in body: c ^= ord(ch)
    return body.split(",") if f"{c:02X}" == cs.upper() else None
s = serial.Serial(port, 115200, timeout=0.05)
time.sleep(2.5)                                   # Mega reset + bootloader
s.reset_input_buffer()
vb, buf = None, ""
def run(l, r, sec, msg):
    global vb, buf
    if msg: print(f"  {msg:<28} (sol={l:+d}, sağ={r:+d})", flush=True)
    t = time.time()
    while time.time() - t < sec:
        s.write(enc("M", l, r))                   # 20 Hz — watchdog 400 ms
        buf += s.read(s.in_waiting or 1).decode(errors="ignore")
        *lines, buf = buf.split("\n")             # yarım satırı sonraki okumaya bırak
        for line in lines:
            f = dec(line)
            if f and f[0] == "T" and len(f) >= 6:
                vb = int(f[1]) / 1000 or None
        time.sleep(0.05)
pause = lambda: run(0, 0, 0.6, "")                # yön değiştirmeden önce motor dursun
try:
    run(0, 0, 0.5, "hazırlık (nötr)")             # Mega önce $M,0,0 bekler
    run(pwm, 0, 2, "SOL motor İLERİ"); pause()
    run(-pwm, 0, 2, "SOL motor GERİ"); pause()
    run(0, pwm, 2, "SAĞ motor İLERİ"); pause()
    run(0, -pwm, 2, "SAĞ motor GERİ"); pause()
    run(pwm, pwm, 2, "İKİSİ İLERİ"); pause()
    run(pwm, -pwm, 2, "yerinde SAĞA dönüş")
finally:
    for _ in range(5):
        s.write(enc("S")); time.sleep(0.05)
print(f"Bitti. Batarya: {vb if vb is not None else '— (ölçüm kapalı)'} V")
print("Bir motor ters döndüyse config.yaml → motors: invert_left / invert_right: true")
print("Sol/sağ karışıksa → swap_sides: true   ·   Hiç dönmüyorsa PWM'i artır: bash tools/motor-test.sh 140")
PY
