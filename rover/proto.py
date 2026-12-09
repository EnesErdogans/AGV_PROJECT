"""Pi <-> Arduino satır protokolü.

Biçim:  $<TİP>,<alan1>,<alan2>...*<XOR-HEX>\n
XOR, '$' ile '*' arasındaki tüm karakterler üzerinden hesaplanır (NMEA gibi).

Pi → Arduino
  $M,<sol>,<sağ>      motor PWM  -255..255   (en az 4 Hz gönderilmeli; yoksa Arduino durur)
  $S                  hemen dur
  $P,<n>              ping
  $Q                  kimlik sorgusu
Arduino → Pi
  $H,AGV_MEGA,<sürüm>                   açılış / kimlik
  $T,<vbat_mV>,<pwmL>,<pwmR>,<flags>,<uptime_ms>   telemetri (10 Hz, vbat 0 = ölçüm yok)
  $p,<n>                                ping cevabı
  $E,<mesaj>                            hata
"""


def checksum(body: str) -> str:
    c = 0
    for ch in body:
        c ^= ord(ch)
    return f"{c:02X}"


def encode(*fields) -> bytes:
    body = ",".join(str(f) for f in fields)
    return f"${body}*{checksum(body)}\n".encode("ascii")


def decode(line: str):
    """Geçerli satırı alan listesine çevirir; bozuksa None."""
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return None
    body, _, cs = line[1:].rpartition("*")
    if checksum(body) != cs.upper():
        return None
    return body.split(",")


FLAG_WATCHDOG = 1   # komut gelmediği için motorlar durdu
FLAG_LOWBAT = 2     # düşük batarya
FLAG_NEUTRAL = 4    # Mega nötr ($M,0,0) bekliyor (açılış / watchdog sonrası)
