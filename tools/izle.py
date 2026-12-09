#!/usr/bin/env python3
"""Canlı izleme: Pi'nin gönderdiği ve Arduino'nun uyguladığı motor değerleri.
   python3 ~/agv-pi/tools/izle.py        (durdurmak: Ctrl+C)
Sütunlar: kaynak (kol/web/yok) · hedef sol/sağ (%) · Pi'nin gönderdiği PWM · Arduino'nun UYGULADIĞI PWM ·
          kol çubukları · batarya · Arduino çalışma süresi (aniden 0'a dönerse Mega resetlenmiştir) ·
          enkoder sayım/sn sol/sağ (kalibre edildiyse m/s ve sol-sağ farkı %)
"""
import asyncio, json, sys
import aiohttp

async def main(url):
    async with aiohttp.ClientSession() as s:
        async with s.ws_connect(url) as ws:
            print(f"{'kaynak':6} {'mod':7} {'hedef S/Sğ %':>13} {'Pi PWM':>11} {'ARDUINO PWM':>12} {'kol LY/RX':>11} {'batarya':>8} {'çalışma':>8} {'enkoder S/Sğ':>17}  uyarı")
            last = None
            async for m in ws:
                d = json.loads(m.data)
                if d.get("type") != "state":
                    continue
                dr, a = d["drive"], d["arduino"]; t = a.get("telemetry") or {}; g = dr["gamepad"]
                e = d.get("encoder") or {}
                if not e.get("msgs"):
                    enc = "—"
                elif e.get("calibrated"):
                    enc = f"{e['speed'][0]:.2f}/{e['speed'][1]:.2f}m/s" + (f" {e['diff_pct']:+.0f}%" if e.get("diff_pct") is not None else "")
                else:
                    enc = f"{e['cps'][0]:.0f}/{e['cps'][1]:.0f} s/sn"
                row = (f"{dr['source']:6} {dr['mode']:7} {dr['target'][0]*100:6.0f}/{dr['target'][1]*100:<6.0f}"
                       f" {dr['pwm'][0]:5}/{dr['pwm'][1]:<5} {str(t.get('pwm_l','—')):>6}/{str(t.get('pwm_r','—')):<5}"
                       f" {g['ly']:5.2f}/{g['rx']:<5.2f} {str(t.get('vbat') or '—'):>7}V {str(t.get('uptime_s','—')):>7}s {enc:>17}"
                       f"  {'E-STOP ' if dr['estop'] else ''}{'ARDUINO YOK ' if not a['connected'] else ''}{dr['warn']}")
                if row != last:
                    print(row, flush=True); last = row

url = sys.argv[1] if len(sys.argv) > 1 else "http://localhost:8080/ws"
try:
    asyncio.run(main(url))
except KeyboardInterrupt:
    pass
