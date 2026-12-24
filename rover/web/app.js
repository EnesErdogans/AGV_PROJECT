// AGV web arayüzü — WebSocket ile durum alır, sürüş komutu gönderir.
"use strict";
const $ = (id) => document.getElementById(id);
let ws = null, S = null, CFG = null, scan = [], trail = [], otrail = [], odomImg = null;
let lidView = "scan", mapImg = null, mapSize = 400, lidDirty = true, rq = 0;
const esc = (s) => String(s ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
const setHTML = (el, html) => { if (el._h !== html) { el._h = html; el.innerHTML = html; } };   // yalnızca değişince

// ---------------------------------------------------------------- WebSocket
function connect() {
  ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws");
  ws.onopen = () => { document.body.classList.remove("offline"); $("wsDot").classList.add("on"); banner(""); startStream(); };
  ws.onclose = () => {
    if (ws._closed) return; ws._closed = true;
    stopDriving();
    $("wsDot").classList.remove("on");
    // eski "canlı" verileri gösterme
    S = null; lastTracks = []; lastTarget = null; drawTracks([], null);
    document.querySelectorAll(".pill").forEach((p) => { p.className = "pill"; p.querySelector("b").textContent = "—"; });
    $("hudT").textContent = ""; $("hud").textContent = "BAĞLANTI YOK";
    document.body.classList.add("offline");
    banner("AGV ile bağlantı yok — yeniden deneniyor…", "bad");
    setTimeout(connect, 1000);
  };
  ws.onmessage = (e) => {
    const m = JSON.parse(e.data);
    if (m.type === "state") {
      S = m; if (lidView !== "scan") lidDirty = true;
      if (!rq) rq = requestAnimationFrame(() => { rq = 0; if (S) { render(); navRender(); tunePush(); } });   // çizimleri birleştir
    }
    else if (m.type === "scan") { scan = m.pts; trail = m.trail || []; otrail = m.otrail || []; lidDirty = true; }
    else if (m.type === "hello") { CFG = m.config; tuneBuild(); }
    else if (m.type === "map_loaded") {
      if (m.ok) { toast(`Harita yüklendi: ${m.name}. Araç başka yerdeyse 'Konumu ayarla'.`); setLidView("map"); }
      else toast("Harita yüklenemedi: " + m.error);
      loadMaps();
    }
    else if (m.type === "tune") { tuneSet(m.values); $("tpSt").textContent = m.saved ? "✔ Pi'ye kaydedildi" : "varsayılan değerler (kaydet ile kalıcı olur)"; }
    else if (m.type === "saved") { loadMaps(); $("mapsBox").open = true; }
    else if (m.type === "calib") { onCalib(m); }
  };
}
const send = (o) => { if (ws && ws.readyState === 1) ws.send(JSON.stringify(o)); };
setInterval(() => send({ type: "hb" }), 250);   // "buradayım": takip modu gözetim için bunu ister

function banner(txt, cls) {
  const b = $("banner");
  if (!txt) { b.className = "banner hidden"; return; }
  b.className = "banner " + (cls || "warn"); b.textContent = txt;
}

function startStream() {
  const img = $("stream");
  img.onload = () => $("novideo").classList.add("hidden");
  img.onerror = () => { $("novideo").classList.remove("hidden"); if (ws && ws.readyState === 1) setTimeout(startStream, 2000); };
  img.src = "/stream.mjpg?t=" + Date.now();
}

// ---------------------------------------------------------------- Görselleştirme
function pill(id, txt, cls) {
  const p = $(id); p.querySelector("b").textContent = txt; p.className = "pill " + (cls || "");
}

function setBar(fill, tgt, v, t) {
  const h = Math.min(1, Math.abs(v)) * 50, ht = Math.min(1, Math.abs(t)) * 50;
  fill.style.height = h + "%"; fill.style.top = v >= 0 ? (50 - h) + "%" : "50%";
  fill.classList.toggle("rev", v < 0);
  tgt.style.height = ht + "%"; tgt.style.top = t >= 0 ? (50 - ht) + "%" : "50%";
}

function render() {
  const d = S.drive, a = S.arduino, c = S.camera, l = S.lidar, g = d.gamepad, sys = S.sys || {};
  $("ver").textContent = "v" + S.version + (S.demo ? " · DEMO" : "");

  // durum hapları
  pill("pArd", a.connected ? (a.demo ? "DEMO" : "BAĞLI") : "YOK", a.connected ? (a.demo ? "warn" : "ok") : "bad");
  pill("pPad", g.connected ? "BAĞLI" : "YOK", g.connected ? "ok" : "bad");
  pill("pCam", c.backend === "imx500" ? "AI " + (c.infer_fps || "") : c.backend === "none" ? "YOK" : c.backend.toUpperCase(),
       c.backend === "imx500" ? "ok" : c.backend === "none" ? "bad" : "warn");
  pill("pLid", l.connected ? (l.scan_hz ? l.scan_hz + " Hz" : "BAĞLI") : "YOK", l.connected ? "ok" : (l.status || "").startsWith("kapalı") ? "" : "bad");
  const t = a.telemetry || {};
  pill("pBat", t.vbat != null ? t.vbat.toFixed(2) + " V" : "—", t.vbat == null ? "" : t.lowbat ? "bad" : "ok");
  const e = S.encoder || {};
  if (!e.enabled) pill("pEnc", "KAPALI", "");
  else if (!a.connected || !e.msgs) pill("pEnc", "YOK", a.connected ? "warn" : "bad");
  else if (e.warn) pill("pEnc", "SAYIM YOK", "bad");
  else if (!e.calibrated) pill("pEnc", "KALİBRE ET", "warn");
  else pill("pEnc", e.diff_pct != null ? "fark " + (e.diff_pct > 0 ? "+" : "") + e.diff_pct + "%" : "OK",
            e.diff_pct != null && Math.abs(e.diff_pct) > 5 ? "warn" : "ok");
  $("encLine").textContent = !e.enabled ? "Enkoder kapalı (config.yaml → encoder.enabled)"
    : !a.connected ? "Enkoder: Arduino bağlı değil"
    : !e.msgs ? (a.version && +a.version < 3
        ? `Enkoder verisi yok: Mega'da ESKİ kod var (fw ${a.version}). Pi'de çalıştır: bash ~/agv-pi/tools/arduino-yukle.sh`
        : `Enkoder verisi yok (fw ${a.version || "—"}). Mega yeni yüklendiyse birkaç saniye bekle`)
    : e.warn ? "⚠ " + e.warn
    : `Enkoder sayım S/Sğ ${e.count[0]}/${e.count[1]} · ${e.cps[0]}/${e.cps[1]} sayım/sn` +
      (e.calibrated ? ` · hız ${e.speed[0].toFixed(2)}/${e.speed[1].toFixed(2)} m/s · yol ${e.dist_m.toFixed(2)} m · yön ${e.pose[2]}°` : " · (kalibre edilmedi: counts_per_rev = 0)");
  const im = S.imu || {};
  if (!im.enabled) pill("pImu", "KAPALI", "");
  else if (!im.connected) pill("pImu", "YOK", "bad");
  else if (!im.calibrated) pill("pImu", "KALİBRE…", "warn");
  else pill("pImu", im.yaw + "°", im.ok ? "ok" : "warn");
  $("imuLine").textContent = !im.enabled ? "IMU kapalı (config.yaml → imu.enabled)"
    : !im.connected ? "IMU: " + im.status
    : `IMU ${im.chip} ${im.addr} · yön ${im.yaw}° · dönüş ${im.gz}°/sn · eğim ${im.roll}°/${im.pitch}°` +
      (im.calibrated ? "" : " · kalibre ediliyor, aracı kıpırdatma") +
      (d.hold_active ? ` · YÖN KİLİTLİ ${d.hold_target}° (düzeltme ${Math.round(d.hold_corr * 100)}%)` : "");
  $("tgHold").classList.toggle("on", !!d.heading_hold);
  renderEnc(S); calRender(S);
  const uv = sys.undervoltage_now;
  pill("pPi", (sys.cpu_temp != null ? sys.cpu_temp + "°C" : "—") + (uv ? " ⚡DÜŞÜK V" : ""),
       uv || sys.cpu_temp > 80 ? "bad" : sys.cpu_temp > 70 ? "warn" : "ok");

  // E-STOP
  const es = $("estop");
  es.classList.toggle("active", d.estop);
  es.textContent = d.estop ? "DURDURULDU" : "E-STOP";
  $("unlock").classList.toggle("hidden", !d.estop);
  if (d.estop) banner("E-STOP aktif" + (d.estop_reason ? " (" + d.estop_reason + ")" : "") + " — sürmek için 'Kilidi aç' ya da kolda Y / START.", "bad");
  else if (d.warn) banner(d.warn, "warn");
  else if (ws && ws.readyState === 1) banner("");

  // gaz
  setBar($("gL"), $("gLt"), d.out[0], d.target[0]);
  setBar($("gR"), $("gRt"), d.out[1], d.target[1]);
  $("vL").textContent = Math.round(d.out[0] * 100);
  $("vR").textContent = Math.round(d.out[1] * 100);
  $("pwmL").textContent = "PWM " + d.pwm[0];
  $("pwmR").textContent = "PWM " + d.pwm[1];
  $("srcBig").textContent = d.source.toUpperCase();
  $("limBig").textContent = Math.round(d.limit_now * 100) + "%";
  $("modeBig").textContent = { arcade: "ARCADE", tank: "TANK", trigger: "TETİK" }[d.mode] || d.mode;
  if (document.activeElement !== $("lim")) $("lim").value = d.speed_limit;
  document.querySelectorAll("#modeSeg button").forEach((b) => b.classList.toggle("on", b.dataset.m === d.mode));
  const sim = $("simTag");
  if (a.connected && !a.demo) { sim.textContent = "● Arduino'ya gönderiliyor"; sim.className = "tag live"; }
  else { sim.textContent = "◌ SİMÜLASYON — Arduino bağlı değil, komutlar sadece hesaplanıyor"; sim.className = "tag sim"; }
  $("ardLine").textContent = a.connected
    ? `port ${a.port} · fw ${a.version} · gecikme ${a.rtt_ms ?? "—"} ms · Arduino PWM ${t.pwm_l ?? "—"}/${t.pwm_r ?? "—"}` +
      (t.watchdog ? " · ⚠ watchdog durdurdu" : "") + ` · çalışma ${t.uptime_s ?? "—"} sn`
    : `Arduino: ${a.status}. Takıldığında otomatik bağlanacak.`;

  // kol
  $("padName").textContent = g.connected ? g.name + " (" + S.gamepad_layout + ")" : S.gamepad_status;
  if (g.connected || !render._padReset) {
  render._padReset = !g.connected;
  knob($("kL"), g.lx, g.ly); knob($("kR"), g.rx, g.ry);
  $("svL").textContent = g.lx.toFixed(2) + " / " + g.ly.toFixed(2);
  $("svR").textContent = g.rx.toFixed(2) + " / " + g.ry.toFixed(2);
  $("tLT").style.width = g.lt * 100 + "%"; $("tRT").style.width = g.rt * 100 + "%";
  const names = ["A", "B", "X", "Y", "TL", "TR", "TL2", "TR2", "SELECT", "START", "MODE", "LS", "RS"];
  const extra = Object.keys(g.buttons).filter((k) => !names.includes(k));
  setHTML($("btns"), names.concat(extra).map((n) => `<span class="b ${g.buttons[n] ? "on" : ""}">${esc(n)}</span>`).join(""));
  $("raw").textContent = Object.keys(g.raw).length ? JSON.stringify(g.raw, null, 1).replace(/[{}"]/g, "") : "—";
  }

  // kamera
  $("novideo").textContent = c.backend === "none" ? "Kamera yok: " + c.status : "Kamera: " + c.status;
  const tracks = c.tracks || [];
  const nMov = tracks.filter((t) => t.moving).length;
  $("hud").textContent = `${c.backend.toUpperCase()} · ${tracks.length} hedef · ${nMov} hareketli` +
    (c.motion_paused ? " · araç hareketli: hareket alg. bekliyor" : "") + ` · L ${Math.round(d.out[0]*100)}% R ${Math.round(d.out[1]*100)}%`;
  $("hudT").textContent = d.follow ? "TAKİP: " + (d.follow_state || "…") :
    c.target_id != null ? `HEDEF #${c.target_id} kilitli` + (c.target_lost ? " (KAYIP)" : "") : "";
  $("hudT").classList.toggle("lost", !!c.target_lost || (d.follow && /yok|gözetim/.test(d.follow_state || "")));
  setToggle("tgDetect", c.detect_enabled, !c.ai_available, c.ai_available ? "" : "AI kamera yok");
  setToggle("tgMotion", c.motion_enabled, c.backend === "none");
  setToggle("tgFollow", d.follow, false);
  $("tgFollow").classList.add("follow");
  lastTracks = tracks; lastTarget = c.target_id;
  drawTracks(tracks, c.target_id);
  // sıralama sabit (id'ye göre) → etiketler yer değiştirmez, tıklama kaçmaz
  setHTML($("dets"), tracks.slice().sort((a, b) => a.id - b.id).map((x) =>
    `<span class="det ${x.moving ? "mv" : ""} ${x.src === "motion" ? "motion" : ""} ${x.id === c.target_id ? "lock" : ""}" data-id="${+x.id}">` +
    `#${+x.id} ${esc(x.label_tr)}${x.src === "ai" ? " " + ((x.score * 100) | 0) + "%" : ""}${x.moving ? " ▲" : ""}</span>`).join(""));

  // lidar bilgi
  const m = S.map;
  $("lidInfo").textContent = l.connected
    ? `${l.type} · ${l.points} nokta · ${l.scan_hz} Hz · ${m.mode}${m.paused ? " · DURAKLATILDI" : ""}`
    : `LiDAR: ${l.status}`;
  $("mapPause").textContent = m.paused ? "Devam" : "Duraklat";

  // sistem + olaylar
  setHTML($("sys"), [
    `IP: ${esc((sys.ips || []).join(", "))} · ${esc(sys.hostname)}`,
    `CPU ${esc(sys.cpu_temp ?? "—")}°C · yük ${esc(sys.load ?? "—")} · çalışma ${fmtTime(S.uptime_s)} · ${+S.clients} istemci`,
    sys.undervoltage_ever ? "⚠ Pi açıldığından beri düşük voltaj gördü — güç kaynağını kontrol et" : "",
  ].filter(Boolean).join("<br>"));
  setHTML($("events"), S.events.slice().reverse().map((e) =>
    `<li class="${e.level === "warn" ? "warn" : ""}"><time>${esc(e.t)}</time>${esc(e.msg)}</li>`).join(""));
}
const fmtTime = (s) => `${Math.floor(s / 3600)} sa ${Math.floor((s % 3600) / 60)} dk`;
function knob(el, x, y) { el.style.left = 50 + x * 40 + "%"; el.style.top = 50 - y * 40 + "%"; }

// ---------------------------------------------------------------- Hedefler / takip
let lastTracks = [], lastTarget = null;
function setToggle(id, on, disabled, why) {
  const b = $(id); b.classList.toggle("on", !!on); b.disabled = !!disabled; if (why) b.title = why;
}
function arrow([vx, vy]) {
  const a = Math.atan2(vy, vx) * 180 / Math.PI;
  return ["→", "↘", "↓", "↙", "←", "↖", "↑", "↗"][((Math.round(a / 45) % 8) + 8) % 8];
}
function videoGeom(cv) {
  const cw = (CFG && CFG.camera.width) || 640, ch = (CFG && CFG.camera.height) || 480;
  const s = Math.min(cv.width / cw, cv.height / ch);
  return { W: cw * s, H: ch * s, ox: (cv.width - cw * s) / 2, oy: (cv.height - ch * s) / 2 };
}
let videoBox = { width: 0, height: 0 };
new ResizeObserver(([e]) => { videoBox = e.contentRect; if (S) drawTracks(lastTracks, lastTarget); }).observe($("video"));
function drawTracks(tracks, targetId) {
  const cv = $("overlay"), box = videoBox;
  const dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(box.width * dpr) || cv.height !== Math.round(box.height * dpr)) {
    cv.width = Math.round(box.width * dpr); cv.height = Math.round(box.height * dpr);
  }
  const ctx = cv.getContext("2d");
  ctx.clearRect(0, 0, cv.width, cv.height);
  if (!$("tgBoxes").classList.contains("on")) return;
  const g = videoGeom(cv);
  const P = (x, y) => [g.ox + x * g.W, g.oy + y * g.H];
  ctx.font = `600 ${12 * dpr}px ui-monospace,monospace`;
  for (const t of tracks) {
    const [x, y, w, h] = t.box, [X, Y] = P(x, y), W = w * g.W, H = h * g.H;
    const lock = t.id === targetId;
    const followed = lock && S && S.drive.follow;     // iz ve ok yalnızca takip edilen hedefte
    const col = lock ? "#22d3ee" : t.src === "motion" ? "#a78bfa" : t.moving ? "#fb923c" : t.label === "person" ? "#f59e0b" : "#22c55e";
    ctx.strokeStyle = col; ctx.lineWidth = (lock ? 4 : t.moving ? 3 : 1.5) * dpr;
    ctx.setLineDash(t.src === "motion" ? [6 * dpr, 4 * dpr] : []);
    ctx.strokeRect(X, Y, W, H); ctx.setLineDash([]);
    // iz
    if (followed && t.trail.length > 1) {
      ctx.lineWidth = 2 * dpr; ctx.beginPath();
      t.trail.forEach(([tx, ty], i) => { const [a, b] = P(tx, ty); i ? ctx.lineTo(a, b) : ctx.moveTo(a, b); });
      ctx.stroke();
    }
    // hız oku (0,5 sn sonrası tahmini)
    if (followed && t.moving) {
      const [cx, cy] = P(x + w / 2, y + h / 2), [ex, ey] = P(x + w / 2 + t.vel[0] * 0.5, y + h / 2 + t.vel[1] * 0.5);
      ctx.lineWidth = 3 * dpr; ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(ex, ey); ctx.stroke();
      const an = Math.atan2(ey - cy, ex - cx), s = 9 * dpr;
      ctx.beginPath(); ctx.moveTo(ex, ey);
      ctx.lineTo(ex - s * Math.cos(an - 0.5), ey - s * Math.sin(an - 0.5));
      ctx.lineTo(ex - s * Math.cos(an + 0.5), ey - s * Math.sin(an + 0.5)); ctx.closePath(); ctx.fillStyle = col; ctx.fill();
    }
    const txt = `#${t.id} ${t.label_tr}${t.src === "ai" ? " " + ((t.score * 100) | 0) + "%" : ""}${t.moving ? " ▲" : ""}`;
    const tw = ctx.measureText(txt).width + 8 * dpr, ly = Math.max(0, Y - 18 * dpr);
    const lx = Math.max(0, Math.min(X, cv.width - tw));         // etiket sağdan taşmasın
    ctx.fillStyle = col; ctx.fillRect(lx, ly, tw, 18 * dpr);
    ctx.fillStyle = "#000"; ctx.fillText(txt, lx + 4 * dpr, ly + 13 * dpr);
    if (lock) {   // nişangâh: görüntü merkezinden hedefe
      const [cx, cy] = P(0.5, 0.5), [tx, ty] = P(x + w / 2, y + h / 2);
      ctx.strokeStyle = "#22d3ee"; ctx.lineWidth = 1.5 * dpr; ctx.setLineDash([4 * dpr, 4 * dpr]);
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(tx, ty); ctx.stroke(); ctx.setLineDash([]);
      ctx.beginPath(); ctx.arc(tx, ty, 10 * dpr, 0, 7); ctx.stroke();
    }
  }
  // görüntü merkezi
  const [mx, my] = P(0.5, 0.5);
  ctx.strokeStyle = "#ffffff55"; ctx.lineWidth = 1 * dpr; ctx.beginPath();
  ctx.moveTo(mx - 10 * dpr, my); ctx.lineTo(mx + 10 * dpr, my); ctx.moveTo(mx, my - 10 * dpr); ctx.lineTo(mx, my + 10 * dpr); ctx.stroke();
}
$("overlay").addEventListener("click", (e) => {
  const cv = $("overlay"), r = cv.getBoundingClientRect(), dpr = window.devicePixelRatio || 1, g = videoGeom(cv);
  const px = ((e.clientX - r.left) * dpr - g.ox) / g.W, py = ((e.clientY - r.top) * dpr - g.oy) / g.H;
  const hit = lastTracks.filter((t) => px >= t.box[0] && px <= t.box[0] + t.box[2] && py >= t.box[1] && py <= t.box[1] + t.box[3])
    .sort((a, b) => a.box[2] * a.box[3] - b.box[2] * b.box[3])[0];   // iç içe kutularda en küçüğü
  send({ type: "target", id: hit ? hit.id : null });
});

$("dets").addEventListener("click", (e) => {      // tek dinleyici: etiketler yenilense de tıklama kaçmaz
  const el = e.target.closest("[data-id]"); if (!el) return;
  const id = +el.dataset.id; send({ type: "target", id: id === lastTarget ? null : id });
});

// ---------------------------------------------------------------- Web joystick + klavye
const vj = { x: 0, y: 0, active: false, keys: new Set(), idleSent: 0, keyT: 0, pid: null };
function stopDriving() {                 // her şeyi bırak + hemen sıfır gönder
  vj.keys.clear(); vj.active = false; vj.pid = null; vj.x = vj.y = 0;
  const kn = $("vknob"); if (kn) kn.style.left = kn.style.top = "50%";
  send({ type: "drive", x: 0, y: 0 });
}
(function setupPad() {
  const pad = $("vpad"), kn = $("vknob");
  const move = (e) => {
    const r = pad.getBoundingClientRect(), R = r.width / 2;
    let dx = (e.clientX - r.left - R) / R, dy = -(e.clientY - r.top - R) / R;
    const m = Math.hypot(dx, dy); if (m > 1) { dx /= m; dy /= m; }
    vj.x = dx; vj.y = dy;
    kn.style.left = 50 + dx * 50 + "%"; kn.style.top = 50 - dy * 50 + "%";
  };
  const end = () => { vj.active = false; vj.pid = null; vj.x = vj.y = 0; kn.style.left = kn.style.top = "50%"; };
  // yalnızca İLK parmak sürer; ikinci parmak yok sayılır
  pad.addEventListener("pointerdown", (e) => {
    if (vj.pid !== null) return;
    vj.pid = e.pointerId; vj.active = true; pad.setPointerCapture(e.pointerId); move(e);
  });
  pad.addEventListener("pointermove", (e) => e.pointerId === vj.pid && move(e));
  const endP = (e) => { if (e.pointerId === vj.pid) end(); };
  ["pointerup", "pointercancel", "lostpointercapture"].forEach((t) => pad.addEventListener(t, endP));
})();
const KEYMAP = { w: "f", arrowup: "f", s: "b", arrowdown: "b", a: "l", arrowleft: "l", d: "r", arrowright: "r" };
addEventListener("keydown", (e) => {
  const typing = e.target.matches("input:not([type=range]):not([type=checkbox]), textarea") || !!e.target.closest("#tunePanel");
  const k = e.key.toLowerCase();
  // Boşluk her zaman DURDURUR (yazı kutusu hariç; kaydırıcı odaktayken de)
  if (k === " " && !typing) { e.preventDefault(); stopDriving(); send({ type: "estop", on: true }); closeModal(false); return; }
  if (typing || modalOpen) return;
  if (KEYMAP[k]) { e.preventDefault(); vj.keys.add(KEYMAP[k]); vj.keyT = performance.now(); }
}, true);
addEventListener("keyup", (e) => { const k = KEYMAP[e.key.toLowerCase()]; if (k) vj.keys.delete(k); });
addEventListener("blur", () => { vj.keys.clear(); vj.active = false; vj.x = vj.y = 0; });
document.addEventListener("visibilitychange", () => { if (document.hidden) { vj.keys.clear(); vj.active = false; vj.x = vj.y = 0; } });

setInterval(() => {
  // tuş bırakma olayı kaçtıysa (diyalog, odak kaybı): tekrar sinyali 0,6 sn gelmezse bırakılmış say
  if (vj.keys.size && performance.now() - vj.keyT > 600) vj.keys.clear();
  let x = vj.x, y = vj.y;
  if (vj.keys.size) {
    y = (vj.keys.has("f") ? 1 : 0) - (vj.keys.has("b") ? 1 : 0);
    x = (vj.keys.has("r") ? 1 : 0) - (vj.keys.has("l") ? 1 : 0);
  }
  const moving = vj.active || vj.keys.size;
  if (moving) { send({ type: "drive", x, y }); vj.idleSent = 0; }
  else if (vj.idleSent < 5) { send({ type: "drive", x: 0, y: 0 }); vj.idleSent++; }  // bırakınca birkaç kez sıfır
}, 50);

// ---------------------------------------------------------------- Onay penceresi
// Tarayıcının confirm()'ü yerine: sürüşü önce durdurur, ONAY yalnızca fareyle/dokunarak
// verilir (Boşluk/Enter ile kazara onaylanamaz), Boşluk = E-STOP + iptal.
let modalOpen = false, modalCb = null;
function ask(msg, okText, cb) {
  stopDriving();
  modalOpen = true; modalCb = cb;
  $("mText").textContent = msg; $("mOk").textContent = okText || "Evet";
  $("modal").classList.remove("hidden"); $("mCancel").focus();
}
function closeModal(ok) {
  if (!modalOpen) return;
  modalOpen = false; $("modal").classList.add("hidden");
  const cb = modalCb; modalCb = null; if (ok && cb) cb();
}
$("mOk").addEventListener("click", (e) => { if (e.detail === 0) return; closeModal(true); });   // klavye ile değil
$("mCancel").addEventListener("click", () => closeModal(false));
addEventListener("keydown", (e) => { if (modalOpen && e.key === "Escape") closeModal(false); });
function toast(msg) { banner(msg, "warn"); clearTimeout(toast.t); toast.t = setTimeout(() => S && render(), 3000); }

// ---------------------------------------------------------------- Butonlar
// E-STOP butonu her zaman durdurur; kilidi açmak ayrı bir buton ve onay ister
$("estop").onclick = (e) => { stopDriving(); send({ type: "estop", on: true }); e.currentTarget.blur(); };
$("fsStop").onclick = (e) => { stopDriving(); send({ type: "estop", on: true }); e.currentTarget.blur(); };
$("unlock").onclick = (e) => {
  e.currentTarget.blur();
  ask("Araç etrafı güvenli mi? Sürüş kilidi açılsın mı?", "Kilidi aç", () => send({ type: "estop", on: false }));
};
document.addEventListener("click", (e) => { if (e.target.closest("button")) e.target.closest("button").blur(); });  // Enter/Boşluk butonda kalmasın
document.querySelectorAll("button").forEach((b) => b.addEventListener("keydown", (e) => e.key === " " && e.preventDefault()));
$("lim").oninput = (e) => send({ type: "speed_limit", value: +e.target.value });
["lim", "zoom"].forEach((id) => $(id).addEventListener("change", (e) => e.target.blur()));
document.querySelectorAll("#modeSeg button").forEach((b) => (b.onclick = () => send({ type: "mode", value: b.dataset.m })));
function setLidView(v) {
  lidView = v; lidDirty = true;
  document.querySelectorAll("#lidSeg button").forEach((x) => x.classList.toggle("on", x.dataset.v === v));
  if (v !== "map") setNavTool(null);
}
document.querySelectorAll("#lidSeg button").forEach((b) => (b.onclick = () => setLidView(b.dataset.v)));
$("mapPause").onclick = () => send({ type: "map_pause", on: !(S && S.map.paused) });
$("imuWin").onclick = () => window.open("/imu", "agv_imu", "width=960,height=720");
$("tgHold").onclick = () => send({ type: "heading_hold", on: !(S.drive && S.drive.heading_hold) });
$("odomReset").onclick = () => send({ type: "odom_reset" });
$("mapReset").onclick = () => ask("Harita sıfırlansın mı?", "Sıfırla", () => send({ type: "map_reset" }));
$("mapSave").onclick = () => { send({ type: "map_save", name: $("mapName").value.trim() }); $("mapName").value = ""; };
$("tgDetect").onclick = (e) => { send({ type: "detect", on: !e.currentTarget.classList.contains("on") }); e.currentTarget.blur(); };
$("tgMotion").onclick = (e) => { send({ type: "motion", on: !e.currentTarget.classList.contains("on") }); e.currentTarget.blur(); };
$("tgBoxes").onclick = (e) => { e.currentTarget.classList.toggle("on"); e.currentTarget.blur(); };
$("tgFollow").onclick = (e) => {
  const b = e.currentTarget; b.blur();
  if (b.classList.contains("on")) return send({ type: "follow", on: false });
  if (lastTarget == null) { toast("Önce görüntüde bir hedefe tıklayıp kilitle."); return; }
  const tr = lastTracks.find((t) => t.id === lastTarget);
  if (tr && tr.src !== "ai") { toast("Yalnızca AI'nın tanıdığı hedefler takip edilebilir (mor 'hareket' kutuları değil)."); return; }
  ask("Araç kilitli hedefe doğru kendi kendine dönecek. Etrafı güvenli mi?", "Takibi başlat", () => send({ type: "follow", on: true }));
};
$("fsBtn").onclick = () => { const v = $("video"); document.fullscreenElement ? document.exitFullscreen() : v.requestFullscreen && v.requestFullscreen(); };
$("mapsBox").addEventListener("toggle", (e) => e.target.open && loadMaps());

async function loadMaps() {
  try {
    const list = await (await fetch("/api/maps")).json();
    $("maps").innerHTML = list.length ? list.map((m) => { const n = encodeURIComponent(m.name);
      return `<li><span>${esc(m.name)}</span><small>${esc(m.time)} · ${+m.kb} KB</small>
       <button class="btn sm pri ld" data-load="${esc(m.name)}" title="Haritayı dondur, üzerinde konum bul ve otonom sür">Yükle</button>
       <a class="btn sm" href="/api/maps/${n}.pgm">İndir</a>
       <button class="btn sm" data-del="${esc(m.name)}">Sil</button></li>`; }).join("") : "<li>Henüz kayıt yok</li>";
    $("maps").querySelectorAll("[data-load]").forEach((b) => (b.onclick = () =>
      ask(`"${b.dataset.load}" haritası yüklensin mi? Şu anki (kaydedilmemiş) harita silinir; araç bu haritada konumunu bulur.`, "Yükle",
        () => send({ type: "map_load", name: b.dataset.load }))));
    $("maps").querySelectorAll("[data-del]").forEach((b) => (b.onclick = () =>
      ask(b.dataset.del + " silinsin mi?", "Sil", async () => {
        await fetch("/api/maps/" + encodeURIComponent(b.dataset.del), { method: "DELETE" }); loadMaps();
      })));
  } catch (e) { /* yoksay */ }
}

// ---------------------------------------------------------------- Enkoder (canlı)
const encHist = [];           // [t, sol, sağ]  (kalibre ise m/s, değilse sayım/sn)
let encRawLast = "", encRawLines = [], encCalPrev = null;
function renderEnc(S) {
  const e = S.encoder || {}, a = S.arduino || {}, t = a.telemetry || {}, sf = S.scanfix || {};
  const cal = !!e.calibrated, now = performance.now() / 1000;
  if (encCalPrev !== null && encCalPrev !== cal) encHist.length = 0;   // birim değişti (sayım/sn ↔ m/s)
  encCalPrev = cal;
  if (e.msgs) {
    encHist.push([now, cal ? e.speed[0] : e.cps[0], cal ? e.speed[1] : e.cps[1]]);
    while (encHist.length && encHist[0][0] < now - 20) encHist.shift();
  }
  const fmt = (v, d) => (v == null ? "—" : Number(v).toFixed(d));
  $("ecL").textContent = e.msgs ? e.count[0] : "—"; $("ecR").textContent = e.msgs ? e.count[1] : "—";
  $("epL").textContent = e.msgs ? fmt(e.cps[0], 0) : "—"; $("epR").textContent = e.msgs ? fmt(e.cps[1], 0) : "—";
  $("evL").textContent = cal ? fmt(e.speed[0], 3) : "—"; $("evR").textContent = cal ? fmt(e.speed[1], 3) : "—";
  $("emL").textContent = t.pwm_l ?? "—"; $("emR").textContent = t.pwm_r ?? "—";
  $("eDiff").textContent = e.diff_pct == null ? "—" : (e.diff_pct > 0 ? "+" : "") + e.diff_pct + " %";
  $("eDist").textContent = cal ? `${e.dist_m.toFixed(2)} m · ${e.pose[2]}° (${e.yaw_src})` : "kalibre edilmedi";
  $("eLid").textContent = sf.reverse == null ? "—" : (sf.reverse ? "TERS (düzeltiliyor)" : "normal") + " · " + (sf.source || "") +
    (sf.check && !sf.check.result && sf.auto ? ` · test ${sf.check.agree + sf.check.disagree}/${sf.need}` : "");
  $("encTag").textContent = !a.connected ? "Arduino yok" : e.msgs ? `${a.c_hz || 0} Hz · fw ${a.version}` : `veri yok · fw ${a.version || "—"}`;
  if (a.last_c && a.last_c !== encRawLast) {
    encRawLast = a.last_c; encRawLines.push(new Date().toLocaleTimeString("tr-TR", { hour12: false }) + "  " + a.last_c);
    encRawLines = encRawLines.slice(-5); $("encRaw").textContent = encRawLines.join("\n");
  }
  const old = a.connected && a.version && +a.version < 3;
  const note = !a.connected ? "" : old ? `Mega'da ESKİ kod var (fw ${a.version}): enkoder mesajı göndermiyor. "Mega'yı güncelle" düğmesine bas.`
    : !e.msgs ? "Mega v3 ama enkoder mesajı gelmiyor. Mega'yı güncellemeyi dene ya da Pi'de: bash ~/agv-pi/tools/arduino-yukle.sh"
    : e.warn ? e.warn : !cal ? "Enkoder çalışıyor ama kalibre edilmedi: aşağıdaki \"Enkoder kalibrasyonu (sihirbaz)\" bölümünü aç." : "";
  $("encNote").textContent = note; $("encNote").classList.toggle("hidden", !note);
  $("megaFlash").classList.toggle("hidden", !(a.connected && !a.demo && (old || !e.msgs)));
  drawEncChart(cal);
}
function drawEncChart(cal) {
  const cv = $("encCh"), r = cv.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  if (!r.width) return;
  if (cv.width !== Math.round(r.width * dpr)) { cv.width = Math.round(r.width * dpr); cv.height = Math.round(r.height * dpr); }
  const ctx = cv.getContext("2d"), W = cv.width, H = cv.height, pad = 40 * dpr, now = performance.now() / 1000;
  ctx.fillStyle = "#05080c"; ctx.fillRect(0, 0, W, H);
  let m = cal ? 0.2 : 50; for (const h of encHist) m = Math.max(m, Math.abs(h[1]), Math.abs(h[2]));
  const Y = (v) => H / 2 - (v / m) * (H / 2 - 12 * dpr), X = (t) => pad + ((t - now + 20) / 20) * (W - pad - 8 * dpr);
  ctx.strokeStyle = "#1e293b"; ctx.lineWidth = 1; ctx.fillStyle = "#64748b"; ctx.font = `${10 * dpr}px monospace`;
  for (const v of [-m, 0, m]) { ctx.beginPath(); ctx.moveTo(pad, Y(v)); ctx.lineTo(W, Y(v)); ctx.stroke(); ctx.fillText((cal ? v.toFixed(2) : Math.round(v)) + "", 2 * dpr, Y(v) + 4 * dpr); }
  ctx.fillText(cal ? "birim: m/s" : "birim: sayım/sn", pad + 6 * dpr, 12 * dpr);
  [[1, "#22c55e", "sol"], [2, "#38bdf8", "sağ"]].forEach(([k, c, n], j) => {
    ctx.strokeStyle = c; ctx.lineWidth = 1.8 * dpr; ctx.beginPath();
    encHist.forEach((h, i) => (i ? ctx.lineTo(X(h[0]), Y(h[k])) : ctx.moveTo(X(h[0]), Y(h[k])))); ctx.stroke();
    ctx.fillStyle = c; ctx.fillText(n, W - (60 - j * 28) * dpr, 12 * dpr);
  });
  if (!encHist.length) { ctx.fillStyle = "#64748b"; ctx.font = `${12 * dpr}px system-ui`; ctx.fillText("enkoder verisi bekleniyor…", pad + 8 * dpr, H / 2 - 6 * dpr); }
}
$("megaFlash").onclick = () => ask("Mega'ya enkoderli v3 kodu yüklensin mi? Yükleme ~20 sn sürer, bu sürede motorlar kilitlenir (E-STOP).", "Yükle", async () => {
  const b = $("megaFlash"); b.disabled = true; b.textContent = "Yükleniyor…";
  try {
    const r = await (await fetch("/api/mega/flash", { method: "POST" })).json();
    $("encNote").classList.remove("hidden");
    $("encNote").textContent = r.ok ? "✔ Mega güncellendi. Birkaç saniye içinde enkoder verisi akmalı; sonra E-STOP kilidini aç."
      : "✘ Yüklenemedi: " + (r.log || "").split("\n").slice(-4).join(" ");
  } catch (e) { $("encNote").textContent = "✘ İstek başarısız: " + e; }
  b.disabled = false; b.textContent = "Mega'yı güncelle (v3)";
});
$("lidRecheck").onclick = () => send({ type: "lidar_recheck" });

// ---------------------------------------------------------------- Enkoder kalibrasyon sihirbazı
let calFilled = false;
function calFill(v) {
  const set = (id, x) => { if (x != null && x !== "") $(id).value = x; };
  set("cvCL", v.counts_per_rev_left ?? v.counts_per_rev); set("cvCR", v.counts_per_rev_right ?? v.counts_per_rev);
  set("cvD", v.wheel_diameter_m); set("cvT", v.track_width_m);
  if (v.invert_left != null) $("cvIL").checked = !!v.invert_left;
  if (v.invert_right != null) $("cvIR").checked = !!v.invert_right;
  if (v.wheel_diameter_m) $("calDiam").value = v.wheel_diameter_m;
}
function calRender(S) {
  if (!S.calib) return;
  if (!calFilled && S.enc_cfg) { calFill(S.enc_cfg); calFilled = true; }
  const c = S.calib;
  document.querySelectorAll(".calstep").forEach((el) => {
    const on = c.step === el.dataset.step;
    el.classList.toggle("active", on);
    el.querySelector(".calgo").disabled = !!c.step;
    el.querySelector(".calend").disabled = !on;
  });
  $("calLive").textContent = c.step
    ? `ÖLÇÜLÜYOR (${c.elapsed} sn) · Δsayım sol ${c.delta[0]} · sağ ${c.delta[1]}` + (c.step === "spin" ? ` · IMU dönüş ${c.yaw_acc}°` : "")
    : "Bir adım seç ve Başlat'a bas";
}
function onCalib(m) {
  const r = $("calRes");
  if (m.action === "stop" || m.action === "start" && !m.ok) {
    if (!m.ok) { r.className = "calres bad"; r.textContent = "✘ " + m.error; return; }
    r.className = "calres ok";
    const v = m.values || {};
    r.textContent = "✔ Ölçüldü: " + Object.entries(v).map(([k, x]) => `${k} = ${x}`).join(" · ") + (m.imu_deg ? ` · IMU ${m.imu_deg}°` : "") + (m.note ? "  —  " + m.note : "");
    calFill(v);
  } else if (m.action === "save") {
    r.className = m.ok ? "calres ok" : "calres bad";
    r.textContent = m.ok ? "✔ Kaydedildi ve uygulandı: " + m.saved : "✘ " + m.error;
  }
}
document.querySelectorAll(".calstep").forEach((el) => {
  el.querySelector(".calgo").onclick = () => { $("calRes").textContent = ""; send({ type: "calib", action: "start", step: el.dataset.step }); };
  el.querySelector(".calend").onclick = () => send({ type: "calib", action: "stop", params: {
    turns: +$("calTurns").value, distance_m: +$("calDist").value, wheel_diameter_m: +$("calDiam").value, spin_turns: +$("calSpin").value,
    form: { counts_per_rev_left: $("cvCL").value, counts_per_rev_right: $("cvCR").value, wheel_diameter_m: $("cvD").value,
            invert_left: $("cvIL").checked, invert_right: $("cvIR").checked } } });
});
$("calCancel").onclick = () => send({ type: "calib", action: "cancel" });
$("calSave").onclick = () => send({ type: "calib", action: "save", values: {
  counts_per_rev_left: $("cvCL").value, counts_per_rev_right: $("cvCR").value,
  counts_per_rev: ((+$("cvCL").value || 0) + (+$("cvCR").value || 0)) / 2 || "",
  wheel_diameter_m: $("cvD").value, track_width_m: $("cvT").value,
  invert_left: $("cvIL").checked, invert_right: $("cvIR").checked } });

// ---------------------------------------------------------------- LiDAR çizimi
async function fetchMap() {
  if (lidView !== "scan" && ws && ws.readyState === 1) {
    try {
      const r = await fetch(lidView === "odom" ? "/api/odomap" : "/api/map");
      mapSize = +r.headers.get("X-Size") || 400;
      const buf = new Uint8Array(await r.arrayBuffer());
      const id = new ImageData(mapSize, mapSize);
      for (let i = 0; i < buf.length; i++) { const v = buf[i]; id.data[i * 4] = v; id.data[i * 4 + 1] = v; id.data[i * 4 + 2] = v; id.data[i * 4 + 3] = 255; }
      const img = await createImageBitmap(id);
      if (lidView === "odom") odomImg = img; else mapImg = img;
      lidDirty = true;
    } catch (e) { /* yoksay */ }
  }
  setTimeout(fetchMap, 1000);
}

// LiDAR yalnızca yeni veri geldiğinde ya da görünüm değiştiğinde yeniden çizilir
// (her karede çizmek Pi'nin kendi tarayıcısında kamera görüntüsünü yavaşlatıyordu)
function lidarLoop() {
  const cv = $("lid"), r = cv.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(r.width * dpr)) lidDirty = true;
  const onScreen = r.bottom > 0 && r.top < innerHeight && !document.hidden;
  if (lidDirty && onScreen) { lidDirty = false; drawLidar(); }
  setTimeout(lidarLoop, 100);   // en fazla 10 Hz
}
function drawLidar() {
  const cv = $("lid"), ctx = cv.getContext("2d");
  const r = cv.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(r.width * dpr)) { cv.width = Math.round(r.width * dpr); cv.height = Math.round(r.width * dpr); }
  const W = cv.width, C = W / 2;
  ctx.fillStyle = "#05080c"; ctx.fillRect(0, 0, W, W);
  if (lidView === "odom") {
    const mp = S && S.map, en = S && S.encoder;
    if (odomImg) { ctx.imageSmoothingEnabled = false; ctx.drawImage(odomImg, 0, 0, W, W); }
    const k = W / mapSize;
    if (otrail.length > 1) {
      ctx.strokeStyle = "#f59e0baa"; ctx.lineWidth = 2 * dpr; ctx.beginPath();
      otrail.forEach(([x, y], i) => (i ? ctx.lineTo(x * k, y * k) : ctx.moveTo(x * k, y * k))); ctx.stroke();
    }
    if (mp && mp.odom) { const [px, py, th] = mp.odom_px; robot(ctx, px * k, py * k, (th * Math.PI) / 180, dpr, "#f59e0b"); }
    ctx.fillStyle = "#94a3b8"; ctx.font = `${12 * dpr}px monospace`;
    const msg = !en || !en.enabled ? "Enkoder kapalı (config.yaml → encoder.enabled)"
      : !en.msgs ? "Enkoder verisi yok — enkoder satırındaki uyarıya bak"
      : !en.calibrated ? "Enkoder kalibre edilmedi: counts_per_rev, wheel_diameter_m, track_width_m gir"
      : !(mp && mp.odom) ? "Yön kaynağı yok: IMU ya da track_width_m gerekli"
      : `yol ${en.dist_m.toFixed(2)} m · yön kaynağı ${en.yaw_src} · LiDAR ${S.lidar.connected ? "var" : "yok (yalnızca iz)"}`;
    ctx.fillText(msg, 10 * dpr, W - 12 * dpr);
  } else if (lidView === "map") {
    if (mapImg) {
      ctx.imageSmoothingEnabled = false;
      const k = W / mapSize;
      // yakınlaştırma: kaydırıcı 4 = tüm harita; büyüdükçe aracın çevresi büyür
      const sc = Math.max(1, +$("zoom").value / 4 * 1.0) ** 1.4;
      let cx = mapSize / 2, cy = mapSize / 2;
      if (sc > 1.01 && S) {
        const half = mapSize / 2 / sc;
        cx = Math.min(Math.max(S.map.pose_px[0], half), mapSize - half);
        cy = Math.min(Math.max(S.map.pose_px[1], half), mapSize - half);
      }
      mapView = { cx, cy, sc };
      ctx.save();
      ctx.translate(W / 2, W / 2); ctx.scale(sc, sc); ctx.translate(-cx * k, -cy * k);
      ctx.drawImage(mapImg, 0, 0, W, W);
      const dz = dpr / sc;                  // işaretler yakınlaştırmayla büyümesin
      if (trail.length > 1) {
        ctx.strokeStyle = "#38bdf8aa"; ctx.lineWidth = 2 * dz; ctx.beginPath();
        trail.forEach(([x, y], i) => (i ? ctx.lineTo(x * k, y * k) : ctx.moveTo(x * k, y * k))); ctx.stroke();
      }
      if (S) drawNavLayer(ctx, k, dz);
      if (S) { const [px, py, th] = S.map.pose_px; robot(ctx, px * k, py * k, (th * Math.PI) / 180, dz, S.map.localize ? "#22c55e" : undefined); }
      if (poseDrag) {
        const a = Math.atan2(poseDrag.y2 - poseDrag.y1, poseDrag.x2 - poseDrag.x1);
        robot(ctx, poseDrag.x1 * k, poseDrag.y1 * k, a, dz, poseDrag.point ? (poseDrag.point === "A" ? "#f59e0b" : "#a78bfa") : "#facc15");
      }
      ctx.restore();
      if (S) {
        ctx.fillStyle = S.map.slam ? "#94a3b8" : "#f87171"; ctx.font = `${12 * dpr}px monospace`;
        ctx.fillText(S.map.slam ? `${S.map.mode}${S.map.odom_used ? " + enkoder/IMU" : ""} · ${S.map.updates} tarama` : S.map.mode, 10 * dpr, W - 12 * dpr);
      }
    } else { ctx.fillStyle = "#64748b"; ctx.font = `${14 * dpr}px monospace`; ctx.fillText("Harita bekleniyor…", 20 * dpr, 30 * dpr); }
  } else {
    const zoom = +$("zoom").value, maxM = (CFG && CFG.lidar_max_m) || 8;
    const ppm = (C / maxM) * (zoom / 4) * 1.0; // piksel / metre
    ctx.strokeStyle = "#1e293b"; ctx.lineWidth = 1 * dpr; ctx.fillStyle = "#475569"; ctx.font = `${10 * dpr}px monospace`;
    for (let m = 1; m * ppm < C * 1.42; m++) {
      ctx.beginPath(); ctx.arc(C, C, m * ppm, 0, Math.PI * 2); ctx.stroke(); ctx.fillText(m + " m", C + 3 * dpr, C - m * ppm - 2 * dpr);
    }
    ctx.beginPath(); ctx.moveTo(C, 0); ctx.lineTo(C, W); ctx.moveTo(0, C); ctx.lineTo(W, C); ctx.stroke();
    let nearest = 1e9, nearestA = 0;
    for (const [a, d] of scan) {
      const rad = (a * Math.PI) / 180;              // 0° = ön, saat yönü
      const x = C + Math.sin(rad) * d * ppm, y = C - Math.cos(rad) * d * ppm;
      const hue = Math.min(120, d * 30);            // yakın kırmızı, uzak yeşil
      ctx.fillStyle = `hsl(${hue} 90% 55%)`;
      ctx.fillRect(x - 1.5 * dpr, y - 1.5 * dpr, 3 * dpr, 3 * dpr);
      if (d < nearest) { nearest = d; nearestA = a; }
    }
    robot(ctx, C, C, -Math.PI / 2, dpr);
    if (scan.length) {
      ctx.fillStyle = nearest < 0.3 ? "#ef4444" : "#94a3b8"; ctx.font = `600 ${12 * dpr}px monospace`;
      ctx.fillText(`en yakın: ${nearest.toFixed(2)} m @ ${nearestA.toFixed(0)}°`, 10 * dpr, W - 12 * dpr);
    }
  }
}
function robot(ctx, x, y, th, dpr, color) {
  ctx.save(); ctx.translate(x, y); ctx.rotate(th);
  ctx.fillStyle = color || "#38bdf8"; ctx.beginPath();
  ctx.moveTo(12 * dpr, 0); ctx.lineTo(-8 * dpr, 7 * dpr); ctx.lineTo(-8 * dpr, -7 * dpr); ctx.closePath(); ctx.fill();
  ctx.restore();
}

// MJPEG akışı sayfa yüklendikten sonra başlasın (aksi halde 'load' hiç bitmez)
addEventListener("load", connect);
fetchMap();
lidarLoop();
$("zoom").addEventListener("input", () => (lidDirty = true));


// ---------------------------------------------------------------- Otonom sürüş (haritada A → B)
let navTool = null, poseDrag = null, mapView = { cx: 200, cy: 200, sc: 1 };
function setNavTool(t) {
  navTool = navTool === t ? null : t;
  document.querySelectorAll("#navTool button").forEach((b) => b.classList.toggle("on", b.dataset.t === navTool));
  $("lid").classList.toggle("tool", !!navTool);
  if (navTool && lidView !== "map") setLidView("map");
  if (navTool) toast({ pose: "Haritada aracın olduğu yere tıkla ve baktığı yöne sürükle.",
    A: "Haritada A noktasına (yükleme yeri) tıkla. Sürüklersen araç oraya o yöne bakarak varır.",
    B: "Haritada B noktasına (boşaltma yeri) tıkla. Sürüklersen araç oraya o yöne bakarak varır.",
    go: "Gitmek istediğin yere tıkla." }[navTool]);
}
document.querySelectorAll("#navTool button").forEach((b) => (b.onclick = () => setNavTool(b.dataset.t)));
function canvasToMap(e) {
  const cv = $("lid"), r = cv.getBoundingClientRect(), kc = r.width / mapSize, v = mapView;
  return { x: v.cx + (e.clientX - r.left - r.width / 2) / (v.sc * kc), y: v.cy + (e.clientY - r.top - r.height / 2) / (v.sc * kc) };
}
$("lid").addEventListener("pointerdown", (e) => {
  if (!navTool || lidView !== "map") return;
  const p = canvasToMap(e);
  if (navTool === "pose") { poseDrag = { x1: p.x, y1: p.y, x2: p.x + 1, y2: p.y }; $("lid").setPointerCapture(e.pointerId); lidDirty = true; return; }
  if (navTool === "A" || navTool === "B") {
    poseDrag = { x1: p.x, y1: p.y, x2: p.x, y2: p.y, point: navTool }; $("lid").setPointerCapture(e.pointerId); lidDirty = true; return;
  }
  if (navTool === "go") {
    const t = navTool; setNavTool(null);
    ask("Araç seçtiğin noktaya kendi kendine gidecek. Yol açık ve güvenli mi?", "Git", () => send({ type: "nav_go", px: p.x, py: p.y }));
  }
});
$("lid").addEventListener("pointermove", (e) => { if (poseDrag) { const p = canvasToMap(e); poseDrag.x2 = p.x; poseDrag.y2 = p.y; lidDirty = true; } });
$("lid").addEventListener("pointerup", () => {
  if (!poseDrag) return;
  const d = poseDrag; poseDrag = null;
  const deg = (Math.atan2(d.y2 - d.y1, d.x2 - d.x1) * 180) / Math.PI;
  if (d.point) {
    const dragged = Math.hypot(d.x2 - d.x1, d.y2 - d.y1) * mapView.sc > 3;   // kısa tık = yönsüz nokta
    send({ type: "point_set", name: d.point, px: d.x1, py: d.y1, ...(dragged ? { screen_deg: deg } : {}) });
  } else send({ type: "set_pose", px: d.x1, py: d.y1, screen_deg: deg });
  setNavTool(null); lidDirty = true;
});
function goTo(target, shuttle) {
  if (!S) return;
  if (S.drive.estop) { toast("Önce E-STOP kilidini aç."); return; }
  const pts = (S.map && S.map.points) || {};
  const need = shuttle || [target];
  const miss = need.filter((n) => !pts[n]);
  if (miss.length) { toast(`Önce haritada ${miss.join(", ")} noktasını işaretle (${miss.map((n) => n + " koy").join(" / ")}).`); return; }
  const warn = S.map.localize ? "" : "\n\nUyarı: kayıtlı harita yüklü değil (haritalama sürerken gidilecek).";
  ask((shuttle ? `Araç ${shuttle.join(" ↔ ")} arasında sürekli gidip gelecek.` : `Araç ${target} noktasına kendi kendine gidecek.`)
      + " Yol açık ve güvenli mi?" + warn, "Başlat", () => send({ type: "nav_go", target, shuttle }));
}
$("navGoA").onclick = () => goTo("A");
$("navGoB").onclick = () => goTo("B");
$("navShuttle").onclick = () => goTo("A", ["A", "B"]);
$("navStop").onclick = () => send({ type: "nav_stop" });

function drawNavLayer(ctx, k, dpr) {
  const n = S.nav, pts = (S.map && S.map.points) || {};
  if (n && n.path_px && n.path_px.length > 1) {
    ctx.strokeStyle = "#22c55e"; ctx.lineWidth = 3 * dpr; ctx.setLineDash([8 * dpr, 6 * dpr]); ctx.beginPath();
    n.path_px.forEach(([x, y], i) => (i ? ctx.lineTo(x * k, y * k) : ctx.moveTo(x * k, y * k))); ctx.stroke(); ctx.setLineDash([]);
  }
  if (n && n.goal && !pts[n.goal.name]) {
    const [gx, gy] = n.goal.px; ctx.strokeStyle = "#22c55e"; ctx.lineWidth = 2 * dpr;
    ctx.beginPath(); ctx.arc(gx * k, gy * k, 7 * dpr, 0, Math.PI * 2); ctx.stroke();
  }
  for (const [name, xy] of Object.entries(pts)) {
    const [px, py] = mToPx(xy[0], xy[1]);
    const col = name === "A" ? "#f59e0b" : name === "B" ? "#a78bfa" : "#e2e8f0";
    if (xy.length > 2 && xy[2] != null) {                 // varış yönü oku
      const a = (-xy[2] * Math.PI) / 180, L = 22 * dpr;
      ctx.strokeStyle = col; ctx.fillStyle = col; ctx.lineWidth = 3 * dpr; ctx.beginPath();
      ctx.moveTo(px * k, py * k); ctx.lineTo(px * k + Math.cos(a) * L, py * k + Math.sin(a) * L); ctx.stroke();
      ctx.beginPath(); ctx.moveTo(px * k + Math.cos(a) * (L + 6 * dpr), py * k + Math.sin(a) * (L + 6 * dpr));
      ctx.lineTo(px * k + Math.cos(a + 2.5) * 8 * dpr + Math.cos(a) * L, py * k + Math.sin(a + 2.5) * 8 * dpr + Math.sin(a) * L);
      ctx.lineTo(px * k + Math.cos(a - 2.5) * 8 * dpr + Math.cos(a) * L, py * k + Math.sin(a - 2.5) * 8 * dpr + Math.sin(a) * L);
      ctx.fill();
    }
    ctx.fillStyle = col; ctx.beginPath(); ctx.arc(px * k, py * k, 9 * dpr, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = "#0b0f14"; ctx.font = `800 ${11 * dpr}px system-ui`; ctx.textAlign = "center"; ctx.textBaseline = "middle";
    ctx.fillText(name.slice(0, 2), px * k, py * k + 0.5 * dpr); ctx.textAlign = "start"; ctx.textBaseline = "alphabetic";
  }
}
function mToPx(x, y) {
  const m = S.map, half = m.size_m / 2, res = m.size_px / m.size_m;
  return [(x + half) * res, m.size_px - (y + half) * res];
}
const NAV_TXT = { idle: "beklemede", planning: "yol hesaplanıyor", driving: "gidiyor", rotating: "yerinde dönüyor", aligning: "varış yönüne dönüyor",
  blocked: "ENGEL — bekliyor", waiting: "noktada bekliyor", arrived: "vardı", error: "HATA" };
function navRender() {
  const n = S.nav, m = S.map;
  if (!n || !m) return;
  const mode = $("navMode");
  mode.textContent = m.localize ? `harita: ${m.loaded} (donduruldu, konum bulunuyor)` : (m.slam ? "haritalama sürüyor (kayıtlı harita yüklü değil)" : "SLAM yok");
  mode.className = "navmode" + (m.localize ? " loc" : "");
  const st = $("navSt");
  const cls = { driving: "run", rotating: "run", aligning: "run", planning: "run", arrived: "ok", error: "bad", blocked: "wait", waiting: "wait" }[n.state] || "";
  const extra = (n.state === "driving" && n.corner < 0.98 ? ` · viraj ×${n.corner.toFixed(2)}` : "")
    + (n.active && n.shuttle.length ? ` · mekik ${n.shuttle.join("↔")} · ${n.trips} varış` : "");
  const txt = n.state === "idle" && !n.msg ? st._h0 || st.textContent : `${NAV_TXT[n.state] || n.state}${n.msg ? " · " + n.msg : ""}${extra}`;
  if (!st._h0) st._h0 = st.innerHTML;
  if (n.state === "idle" && !n.msg) { if (st.innerHTML !== st._h0) st.innerHTML = st._h0; st.className = "navst"; }
  else { if (st.textContent !== txt) st.textContent = txt; st.className = "navst " + cls; }
  $("navStop").disabled = !n.active;
}

// ---------------------------------------------------------------- Sürüş ayarları penceresi (PID & ivme)
const tpHist = [];
function tuneBuild() {
  if (!CFG || !CFG.tune_spec) return;
  const groups = { control: "İvme & yön tutma (elle ve otonom sürüşte)", nav: "Otonom sürüş (rota PID, hız, güvenlik)" };
  let html = "", last = null;
  for (const sp of CFG.tune_spec) {
    if (sp.group !== last) { html += `<div class="tp-g">${esc(groups[sp.group] || sp.group)}</div>`; last = sp.group; }
    const id = (sp.group + "_" + sp.key).replace(/\W/g, "_");
    html += `<div class="tp-r" title="${esc(sp.help)}"><span>${esc(sp.label)}</span>
      <input type="range" id="r_${id}" data-k="${sp.group}.${sp.key}" min="${sp.min}" max="${sp.max}" step="${sp.step}">
      <input type="number" id="n_${id}" data-k="${sp.group}.${sp.key}" min="${sp.min}" max="${sp.max}" step="${sp.step}">
      <small>${esc(sp.help)}</small></div>`;
  }
  $("tpBody").innerHTML = html;
  $("tpBody").querySelectorAll("input").forEach((el) => {
    el.addEventListener("input", () => {
      const k = el.dataset.k, v = +el.value, id = k.replace(/\W/g, "_");
      $((el.type === "range" ? "n_" : "r_") + id).value = v;
      send({ type: "tune", key: k, value: v });
      $("tpSt").textContent = "değişti — kalıcı olması için Kaydet";
    });
    el.addEventListener("keydown", (e) => e.stopPropagation());   // WASD sürüşü tetiklemesin
  });
  tuneSet(CFG.tune || {});
}
function tuneSet(vals) {
  for (const [k, v] of Object.entries(vals || {})) {
    if (v == null) continue;
    const id = k.replace(/\W/g, "_");
    if ($("r_" + id)) { $("r_" + id).value = v; $("n_" + id).value = v; }
  }
}
$("tuneBtn").onclick = () => { $("tunePanel").classList.toggle("hidden"); tpDraw(); };
$("tpClose").onclick = () => $("tunePanel").classList.add("hidden");
$("tpSave").onclick = () => send({ type: "tune_save" });
$("tpReset").onclick = () => ask("Tüm sürüş ayarları config.yaml değerlerine dönsün mü?", "Dön", () => send({ type: "tune_reset" }));
(function dragPanel() {
  const p = $("tunePanel"), h = $("tpHead"); let d = null;
  h.addEventListener("pointerdown", (e) => { if (e.target.closest("button")) return; const r = p.getBoundingClientRect(); d = { dx: e.clientX - r.left, dy: e.clientY - r.top }; h.setPointerCapture(e.pointerId); });
  h.addEventListener("pointermove", (e) => { if (!d) return; p.style.left = Math.max(0, e.clientX - d.dx) + "px"; p.style.top = Math.max(0, e.clientY - d.dy) + "px"; p.style.right = "auto"; });
  h.addEventListener("pointerup", () => (d = null));
})();
function tunePush() {
  const d = S.drive; if (!d) return;
  const now = performance.now() / 1000;
  tpHist.push([now, (d.out[0] + d.out[1]) / 2, (d.target[0] + d.target[1]) / 2, (d.out[0] - d.out[1]) / 2, (d.target[0] - d.target[1]) / 2]);
  while (tpHist.length && tpHist[0][0] < now - 12) tpHist.shift();
  if (!$("tunePanel").classList.contains("hidden")) tpDraw();
}
function tpDraw() {
  const cv = $("tpChart"), r = cv.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  if (!r.width) return;
  if (cv.width !== Math.round(r.width * dpr)) { cv.width = Math.round(r.width * dpr); cv.height = Math.round(r.height * dpr); }
  const ctx = cv.getContext("2d"), W = cv.width, H = cv.height, now = performance.now() / 1000;
  ctx.fillStyle = "#05080c"; ctx.fillRect(0, 0, W, H);
  const Y = (v) => H / 2 - v * (H / 2 - 6 * dpr), X = (t) => ((t - now + 10) / 10) * W;
  ctx.strokeStyle = "#1e293b"; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(0, Y(0)); ctx.lineTo(W, Y(0)); ctx.stroke();
  ctx.fillStyle = "#475569"; ctx.font = `${10 * dpr}px monospace`; ctx.fillText("+1", 3 * dpr, 11 * dpr); ctx.fillText("−1", 3 * dpr, H - 3 * dpr); ctx.fillText("son 10 sn", W - 62 * dpr, 11 * dpr);
  [[2, "#86efac", true], [4, "#7dd3fc", true], [1, "#22c55e", false], [3, "#38bdf8", false]].forEach(([k, c, dash]) => {
    ctx.strokeStyle = c; ctx.lineWidth = (dash ? 1.2 : 2) * dpr; ctx.setLineDash(dash ? [4 * dpr, 4 * dpr] : []);
    ctx.beginPath(); tpHist.forEach((h, i) => (i ? ctx.lineTo(X(h[0]), Y(h[k])) : ctx.moveTo(X(h[0]), Y(h[k])))); ctx.stroke();
  });
  ctx.setLineDash([]);
}
