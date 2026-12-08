// LARC WebUI: vanilla JS, no build step. State arrives on /ws (10 Hz), video on /ws/video.
"use strict";
const $ = (s, r = document) => r.querySelector(s);
const $$ = (s, r = document) => [...r.querySelectorAll(s)];
const el = (tag, attrs = {}, ...kids) => {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "class") e.className = v; else if (k.startsWith("on")) e.addEventListener(k.slice(2), v);
    else if (v !== undefined && v !== null) e.setAttribute(k, v);
  }
  for (const k of kids) e.append(k instanceof Node ? k : document.createTextNode(String(k)));
  return e;
};
const fmt = (v, d = 2) => (v === null || v === undefined || Number.isNaN(v)) ? "-" : (typeof v === "number" ? v.toFixed(d) : String(v));
const deg = r => r * 180 / Math.PI;

let S = null;          // latest state
let G = null;          // field geometry
let CFG = null;        // config snapshot
let editRound = null;  // operator edits to the bean map
const COLORS = ["red", "orange", "yellow", "blue", "black", "green", "empty"];
const BEAN_FILL = { red: "#dc2626", orange: "#f97316", yellow: "#facc15", blue: "#2563eb", black: "#111", green: "#16a34a", empty: "transparent" };
const ROWS = ["low", "middle", "high"];
const SERVO_IDS = { intake_upper: 0, intake_lower: 1, separator: 2, benefit1: 3, benefit2: 4 };
const WHEELS = ["UL", "UR", "LL", "LR"];
const TOF = [["FL", "front_left"], ["FR", "front_right"], ["RL", "rear_left"], ["RR", "rear_right"]];

// ---------------------------------------------------------------- helpers
async function api(path, body, method) {
  const opt = { method: method || (body === undefined ? "GET" : "POST"), headers: {} };
  if (body !== undefined) { opt.headers["Content-Type"] = "application/json"; opt.body = JSON.stringify(body); }
  try {
    const r = await fetch(path, opt);
    const j = await r.json().catch(() => ({}));
    if (!r.ok) { toast(j.detail || j.message || `${r.status}`, true); return { ok: false, ...j }; }
    return j;
  } catch (e) { toast(String(e), true); return { ok: false, message: String(e) }; }
}
let toastT = 0;
function toast(msg, err = false) {
  const t = $("#toast"); t.textContent = msg; t.className = "toast show" + (err ? " err" : "");
  clearTimeout(toastT); toastT = setTimeout(() => t.className = "toast", 3500);
}
async function test(name, args = [], quiet = false) {
  const r = await api("/api/test", { test: name, args });
  if (!quiet || !r.ok) toast(`${name}: ${r.message ?? (r.ok ? "ok" : "failed")}`, !r.ok);
  return r;
}
function kv(target, pairs) {
  const t = typeof target === "string" ? $(target) : target;
  t.replaceChildren(...pairs.flatMap(([k, v, cls]) => [el("span", {}, k), el("span", { class: cls || "" }, v)]));
}

// ---------------------------------------------------------------- tabs, e-stop
$$(".tab").forEach(b => b.addEventListener("click", () => {
  $$(".tab").forEach(x => x.classList.toggle("active", x === b));
  $$(".view").forEach(v => v.classList.toggle("active", v.id === "view-" + b.dataset.view));
  try { localStorage.setItem("larc-tab", b.dataset.view); } catch (e) { /* private mode */ }
  if (b.dataset.view === "tests") { loadConfig(); fwPoll(); }
}));
try { const t = localStorage.getItem("larc-tab"); if (t) $(`.tab[data-view="${t}"]`)?.click(); } catch (e) { /* ignore */ }

$("#estop").addEventListener("click", async () => {
  const on = !(S && S.link.estop);
  if (on) { stopJog(); releaseKeys(); }
  const r = await api("/api/estop", { on });
  toast(r.message || "", !r.ok);
});
document.addEventListener("keydown", e => {
  if (e.code === "Space" && !/INPUT|SELECT|TEXTAREA|BUTTON/.test(document.activeElement.tagName)) {
    e.preventDefault(); stopJog(); releaseKeys(); api("/api/estop", { on: true }).then(r => toast(r.message || "e-stop"));
  }
});

// ---------------------------------------------------------------- websockets
function wsUrl(p) { return (location.protocol === "https:" ? "wss://" : "ws://") + location.host + p; }
function connectState() {
  const ws = new WebSocket(wsUrl("/ws"));
  ws.onopen = () => setChip("#chip-ws", "live", "ok");
  ws.onmessage = ev => { S = JSON.parse(ev.data); render(); };
  ws.onclose = () => { setChip("#chip-ws", "offline", "bad"); setTimeout(connectState, 1000); };
}
let vidUrl = null, vidLast = 0;
function connectVideo() {
  const ws = new WebSocket(wsUrl("/ws/video"));
  ws.binaryType = "blob";
  ws.onmessage = ev => {
    const u = URL.createObjectURL(ev.data);
    $("#video").src = u; if (vidUrl) URL.revokeObjectURL(vidUrl); vidUrl = u;
    vidLast = performance.now(); $("#video-none").style.display = "none";
  };
  ws.onclose = () => setTimeout(connectVideo, 1500);
}
setInterval(() => { if (performance.now() - vidLast > 3000) $("#video-none").style.display = "flex"; }, 1000);
function setChip(sel, text, cls) { const c = $(sel); c.textContent = text; c.className = "chip " + (cls || ""); }

// ---------------------------------------------------------------- field map
const cv = $("#map"), ctx = cv.getContext("2d");
let MAPT = null;
function mapTransform() {
  const m = 18, [FX, FY] = G.size;
  const s = Math.min((cv.width - 2 * m) / FY, (cv.height - 2 * m) / FX);
  const ox = (cv.width - FY * s) / 2, oy = (cv.height - FX * s) / 2;
  // top view: x (processing -> trees) up the screen, y to the LEFT (right-handed, z out of the screen)
  return { s, P: (x, y) => [ox + (FY - y) * s, oy + (FX - x) * s], W: (u, v) => [FX - (v - oy) / s, FY - (u - ox) / s] };
}
function css(name) { return getComputedStyle(document.documentElement).getPropertyValue(name).trim(); }
function rectPath(r) {
  const [a, b] = MAPT.P(r.x1, r.y1), [c, d] = MAPT.P(r.x0, r.y0);
  return [Math.min(a, c), Math.min(b, d), Math.abs(c - a), Math.abs(d - b)];
}
function beanXY(slot) {   // schematic: rows stacked behind the tree front, real y
  const tr = G.trees[slot.tree];
  return [tr.x0 + 0.07 + 0.09 * ROWS.indexOf(slot.row), slot.y];
}
function currentRound() { return editRound || (S && S.round); }

function drawMap() {
  if (!G) return;
  MAPT = mapTransform();
  const { s, P } = MAPT;
  ctx.clearRect(0, 0, cv.width, cv.height);
  ctx.fillStyle = css("--field"); ctx.fillRect(...rectPath({ x0: 0, x1: G.size[0], y0: 0, y1: G.size[1] }));
  const rnd = currentRound();
  // boxes and pools for this round
  if (rnd && rnd.box_sectors) {
    for (const [colr, sec] of Object.entries(rnd.box_sectors)) {
      ctx.fillStyle = colr === "red" ? "rgba(220,38,38,.35)" : "rgba(37,99,235,.35)";
      ctx.fillRect(...rectPath(G.boxes[sec]));
    }
  }
  if (rnd && rnd.pools) for (const p of rnd.pools) { ctx.fillStyle = css("--pool"); ctx.fillRect(...rectPath(G.pools[p])); }
  const ss = rnd?.start_sector ?? S?.sim?.start_sector;
  if (ss !== undefined && ss !== null) {
    const sec = G.sectors[ss]; ctx.setLineDash([6, 4]); ctx.strokeStyle = css("--accent"); ctx.lineWidth = 2;
    ctx.strokeRect(...rectPath({ x0: G.processing_x[0], x1: G.processing_x[1], y0: sec.y0, y1: sec.y1 })); ctx.setLineDash([]);
  }
  // tape
  ctx.fillStyle = css("--tape");
  for (const r of G.tape) ctx.fillRect(...rectPath(r));
  // sector labels
  ctx.fillStyle = css("--dim"); ctx.font = "11px system-ui"; ctx.textAlign = "center";
  for (const sec of G.sectors) { const [u, v] = P(0.08, (sec.y0 + sec.y1) / 2); ctx.fillText("S" + sec.i, u, v); }
  // trees + beans
  for (const [i, t] of G.trees.entries()) {
    ctx.fillStyle = css("--tree"); ctx.fillRect(...rectPath(t));
    const [u, v] = P(t.x0 - 0.05, (t.y0 + t.y1) / 2); ctx.fillStyle = css("--dim"); ctx.fillText("tree " + i, u, v);
  }
  const picks = {};
  for (const p of (S?.picks || [])) picks[p.slot.join(":")] = p;
  const cur = S?.mission?.current ? S.mission.current.join(":") : null;
  const r0 = Math.max(4.5, 0.021 * s);
  for (const sl of G.slots) {
    const colr = rnd?.beans?.trees?.[sl.tree]?.[sl.row]?.[sl.i] ?? "empty";
    const [u, v] = P(...beanXY(sl));
    ctx.beginPath(); ctx.arc(u, v, r0, 0, 2 * Math.PI);
    ctx.fillStyle = BEAN_FILL[colr] || "#888"; ctx.fill();
    ctx.lineWidth = 1; ctx.strokeStyle = css("--dim"); ctx.stroke();
    const key = `${sl.tree}:${sl.row}:${sl.i}`, pk = picks[key];
    if (pk) {
      ctx.lineWidth = 2.5;
      if (pk.veto) { ctx.strokeStyle = css("--bad"); ctx.beginPath(); ctx.moveTo(u - r0, v - r0); ctx.lineTo(u + r0, v + r0); ctx.moveTo(u + r0, v - r0); ctx.lineTo(u - r0, v + r0); ctx.stroke(); }
      else { // confirmed: null = not (yet) seen by the separator camera, else the class it saw
        const good = pk.confirmed === "ripe" || pk.confirmed === "overripe";
        ctx.strokeStyle = good ? css("--ok") : pk.confirmed ? css("--bad") : css("--warn");
        ctx.beginPath(); ctx.arc(u, v, r0 + 3, 0, 2 * Math.PI); ctx.stroke(); }
    }
    if (key === cur) { ctx.strokeStyle = css("--accent"); ctx.lineWidth = 2; ctx.beginPath(); ctx.arc(u, v, r0 + 6, 0, 2 * Math.PI); ctx.stroke(); }
  }
  ctx.fillStyle = css("--dim"); ctx.textAlign = "left";
  { const t = G.trees[2]; const [u, v] = P(t.x0 + 0.07, t.y0 - 0.02); ctx.fillText("low", u + 4, v); const [u2, v2] = P(t.x0 + 0.25, t.y0 - 0.02); ctx.fillText("high", u2 + 4, v2); }
  if (!S) return;
  // plan
  if (S.plan?.length) {
    ctx.strokeStyle = css("--plan"); ctx.lineWidth = 1.2; ctx.setLineDash([3, 3]); ctx.beginPath();
    S.plan.forEach((w, i) => { const [u, v] = P(w[0], w[1]); i ? ctx.lineTo(u, v) : ctx.moveTo(u, v); });
    ctx.stroke(); ctx.setLineDash([]);
  }
  const trail = (pts, color, w) => {
    if (!pts?.length) return; ctx.strokeStyle = color; ctx.lineWidth = w; ctx.beginPath();
    pts.forEach((p, i) => { const [u, v] = P(p[0], p[1]); i ? ctx.lineTo(u, v) : ctx.moveTo(u, v); }); ctx.stroke();
  };
  trail(S.truth_trail, css("--truth"), 2.5);
  trail(S.trail, css("--ekf"), 1.5);
  if (S.truth) drawRobot(S.truth, css("--truth"), false);
  if (S.pose) {
    const ekf = (S.pose.kind || "ekf") === "ekf";     // estimate / init scan: dashed, not filled
    drawRobot(S.pose, css("--ekf"), ekf, !ekf);
    if (S.pose.sd) {
      const [u, v] = P(S.pose.x, S.pose.y), k = 3 * 20 * s;
      ctx.strokeStyle = css("--ekf"); ctx.lineWidth = 1; ctx.beginPath();
      ctx.ellipse(u, v, Math.max(1, S.pose.sd[1] * k), Math.max(1, S.pose.sd[0] * k), 0, 0, 2 * Math.PI); ctx.stroke();
    }
  }
  if (SP.drag) drawRobot(SP.drag, css("--accent"), true, true);
}
function drawRobot(p, color, filled, dashed = false) {
  const { s, P } = MAPT, h = 0.15, c = Math.cos(p.yaw), sn = Math.sin(p.yaw);
  ctx.setLineDash(dashed ? [5, 4] : []);
  const corner = (dx, dy) => P(p.x + c * dx - sn * dy, p.y + sn * dx + c * dy);
  ctx.beginPath();
  [[h, h], [h, -h], [-h, -h], [-h, h]].forEach(([dx, dy], i) => { const [u, v] = corner(dx, dy); i ? ctx.lineTo(u, v) : ctx.moveTo(u, v); });
  ctx.closePath();
  ctx.lineWidth = 2; ctx.strokeStyle = color; ctx.stroke();
  if (filled) { ctx.globalAlpha = 0.15; ctx.fillStyle = color; ctx.fill(); ctx.globalAlpha = 1; }
  const [u0, v0] = P(p.x, p.y), [u1, v1] = corner(h + 0.08, 0);
  ctx.beginPath(); ctx.moveTo(u0, v0); ctx.lineTo(u1, v1); ctx.stroke();
  ctx.setLineDash([]);
}
// "Set pose": the operator's estimate of where the robot is (map frame). Before the camera has a fix the
// robot dead-reckons from it (drawn dashed) and the start scan searches around it.
const SP = { on: false, drag: null, doneT: 0 };
function canvasXY(ev) {
  const b = cv.getBoundingClientRect();
  return [(ev.clientX - b.left) * cv.width / b.width, (ev.clientY - b.top) * cv.height / b.height];
}
function setPoseMode(on) {
  SP.on = on; SP.drag = null;
  $("#set-pose").setAttribute("aria-pressed", String(on));
  $(".map-wrap").classList.toggle("setting", on);
  renderHint(); drawMap();
}
function renderHint() {
  const noPose = !!S && !S.pose;
  const txt = SP.on ? "Click the robot's centre, drag towards its front (+x), release. Esc cancels."
    : noPose ? "No position yet: Set pose, or Start (the init scan finds the robot in its start sector)." : "";
  const h = $("#map-hint");
  h.hidden = !txt; h.textContent = txt; h.classList.toggle("warnb", !SP.on);
  $("#set-pose").classList.toggle("attn", !SP.on && noPose);
}
$("#set-pose").addEventListener("click", () => setPoseMode(!SP.on));
$("#clear-pose").addEventListener("click", async () => {
  const r = await api("/api/localization/estimate", { clear: true }); toast(r.message || "", !r.ok);
});
document.addEventListener("keydown", e => { if (e.code === "Escape" && SP.on) setPoseMode(false); });
cv.addEventListener("pointerdown", ev => {
  if (!SP.on || !MAPT) return;
  ev.preventDefault(); cv.setPointerCapture(ev.pointerId);
  const [u, v] = canvasXY(ev), [x, y] = MAPT.W(u, v);
  SP.drag = { x, y, yaw: S?.pose?.yaw ?? 0, u, v };
  drawMap();
});
cv.addEventListener("pointermove", ev => {
  if (!SP.drag) return;
  const [u, v] = canvasXY(ev);
  if (Math.hypot(u - SP.drag.u, v - SP.drag.v) > 8) {
    const [x, y] = MAPT.W(u, v); SP.drag.yaw = Math.atan2(y - SP.drag.y, x - SP.drag.x);
  }
  drawMap();
});
cv.addEventListener("pointerup", async () => {
  if (!SP.drag) return;
  const d = SP.drag, [FX, FY] = G.size;
  setPoseMode(false); SP.doneT = performance.now();
  const x = Math.min(FX, Math.max(0, d.x)), y = Math.min(FY, Math.max(0, d.y)), yaw = deg(d.yaw);
  const r = await api("/api/localization/estimate", { x, y, yaw_deg: yaw });
  toast(r.ok ? `pose estimate x ${fmt(x, 2)} y ${fmt(y, 2)} m, yaw ${fmt(yaw, 0)}° · ${r.message}` : (r.message || r.detail), !r.ok);
});
cv.addEventListener("pointercancel", () => { if (SP.drag) setPoseMode(false); });
cv.addEventListener("click", ev => {
  if (SP.on || performance.now() - SP.doneT < 500) return;      // that click placed the robot
  if (!G || !MAPT || !S?.round) return;
  if (!["IDLE", "STOPPED", "DONE"].includes(S.mission.state)) { toast("bean map is editable only while the mission is idle", true); return; }
  const b = cv.getBoundingClientRect(), u = (ev.clientX - b.left) * cv.width / b.width, v = (ev.clientY - b.top) * cv.height / b.height;
  let best = null, bd = 12;
  for (const sl of G.slots) { const [a, c] = MAPT.P(...beanXY(sl)); const d = Math.hypot(a - u, c - v); if (d < bd) { bd = d; best = sl; } }
  if (!best) return;
  if (!editRound) editRound = JSON.parse(JSON.stringify(S.round));
  const row = editRound.beans.trees[best.tree][best.row];
  row[best.i] = COLORS[(COLORS.indexOf(row[best.i]) + 1) % COLORS.length];
  $("#send-round").textContent = "Send round *";
  drawMap();
});

// ---------------------------------------------------------------- operations panels
function render() {
  if (!S) return;
  setChip("#chip-mode", S.mode, "");
  setChip("#chip-link", S.link.up ? "link up" : "link down", S.link.up ? "ok" : "bad");
  setChip("#chip-loc", "loc " + S.loc.state, S.loc.initialized ? "ok" : "warn");
  const m = S.mission;
  setChip("#chip-mission", m.state + (m.paused ? " (paused)" : "") + (m.abort_reason ? ` (${m.abort_reason})` : ""), m.faults?.length ? "bad" : "");
  renderControl();
  $("#estop").classList.toggle("engaged", !!S.link.estop);
  $("#estop").textContent = S.link.estop ? "RELEASE E-STOP" : "E-STOP";
  drawMap();
  renderHint();
  if (S.pose) {
    const lbl = { ekf: "EKF", estimate: "estimate (dead reckoning)", init: "init scan" }[S.pose.kind || "ekf"] || S.pose.kind;
    $("#pose-txt").textContent = `${lbl} x ${fmt(S.pose.x, 3)} y ${fmt(S.pose.y, 3)} yaw ${fmt(deg(S.pose.yaw), 1)}°`;
    if (S.truth) {
      const ex = (S.pose.x - S.truth.x) * 1000, ey = (S.pose.y - S.truth.y) * 1000;
      $("#err-txt").textContent = `err ${fmt(ex, 1)}, ${fmt(ey, 1)} mm`;
    }
  } else { $("#pose-txt").textContent = "pose -"; $("#err-txt").textContent = ""; }
  // video stats
  const vi = S.vision;
  $("#vid-stats").textContent = `${vi.backend || "-"} · det ${fmt(vi.fps, 1)} Hz · infer ${fmt(vi.infer_ms, 1)} ms · total ${fmt(vi.total_ms, 1)} ms · latency ${fmt(vi.latency_ms, 0)} ms · view ${fmt(vi.overlay_fps, 1)} fps`;
  // mission
  $("#m-state").textContent = m.state;
  kv("#m-kv", [["elapsed", `${fmt(m.elapsed, 1)} s`], ["held", `ripe ${m.held?.ripe ?? 0} · overripe ${m.held?.overripe ?? 0}`],
    ["deposited", `ripe ${m.deposited?.ripe ?? 0} · overripe ${m.deposited?.overripe ?? 0}`],
    ["score (robot)", m.score_estimate], ["abort reason", m.abort_reason || "-", m.abort_reason ? "bad" : ""],
    ["faults", (m.faults || []).join(", ") || "none", m.faults?.length ? "bad" : "ok"]]);
  $("#m-detail").textContent = m.detail || "";
  const evs = (m.events || []).slice(-30).reverse();
  $("#m-events").replaceChildren(...evs.map(e => el("li", {}, `${fmt(e[0], 1)} s  ${e[1]}`)));
  $("#t-sim").textContent = `t = ${fmt(S.t, 1)} s`;
  // status
  const se = S.sensors;
  $("#tof-bars").replaceChildren(...TOF.map(([lbl, k]) => {
    const v = se.tof?.[k]; const pct = v == null ? 0 : Math.min(100, v / 1.2 * 100);
    return el("div", { class: "bar" }, el("span", {}, lbl), el("div", { class: "track" }, el("div", { class: "fill", style: `width:${pct}%` })),
      el("span", { class: "mono" }, v == null ? "none" : fmt(v, 3)));
  }));
  kv("#imu-kv", [["pitch", `${fmt(se.imu?.pitch_deg, 2)}°`], ["roll", `${fmt(se.imu?.roll_deg, 2)}°`], ["yaw rate", `${fmt(se.imu?.rate_dps, 2)} °/s`],
    ["BNO085 yaw", `${fmt(se.bno_yaw_deg, 1)}°`], ["ZED tilt cal", `${fmt(S.loc.tilt_pitch_deg, 2)}° / ${fmt(S.loc.tilt_roll_deg, 2)}°`]]);
  const wt = $("#wheel-tbl");
  wt.replaceChildren(el("tr", {}, el("th", {}, ""), ...WHEELS.map(w => el("th", {}, w))),
    el("tr", {}, el("td", {}, "rpm"), ...S.wheels.rpm.map(r => el("td", {}, fmt(r, 1)))),
    el("tr", {}, el("td", {}, "ticks"), ...S.wheels.ticks.map(r => el("td", {}, r))));
  const h = S.health || {};
  kv("#robot-kv", [["link", S.link.up ? "up" : "DOWN", S.link.up ? "ok" : "bad"], ["e-stop", S.link.estop ? "ENGAGED" : "off", S.link.estop ? "bad" : "ok"],
    ["battery", se.battery_v == null ? "-" : `${fmt(se.battery_v, 2)} V`], ["elevator", se.elevator],
    ["limits", `top ${se.limits?.top ? "●" : "○"} bottom ${se.limits?.bottom ? "●" : "○"}`],
    ["firmware", S.link.firmware || "-"], ["reset cause", h.reset_cause || "-"],
    ["BNO085", `${h.bno_state || "-"} · resets ${h.bno_resets ?? "-"}`], ["brownouts", h.brownouts ?? "-"],
    ["ToF ok", h.tof_ok_mask == null ? "-" : h.tof_ok_mask.toString(2).padStart(4, "0")], ["PCA9685", h.pca_ok == null ? "-" : (h.pca_ok ? "ok" : "FAIL")],
    ["loop max", h.loop_us_max == null ? "-" : `${h.loop_us_max} µs`], ["bad CRC", S.link.rx_bad_crc]]);
  const l = S.loc;
  kv("#loc-kv", [["state", l.state], ["fixes", l.fixes], ["rejected", l.rejected], ["ToF fixes", `${l.tof_fixes} (+${l.edge_fixes} edge)`],
    ["odom gains", (l.gains || []).map(g => fmt(g, 3)).join(" / ")],
    ["σ x/y/yaw", S.pose?.sd ? `${fmt(S.pose.sd[0] * 1000, 1)} / ${fmt(S.pose.sd[1] * 1000, 1)} mm / ${fmt(deg(S.pose.sd[2]), 2)}°` : "-"]]);
  if (S.sim) kv("#sim-kv", [["score", S.sim.score], ["robot thinks", m.score_estimate], ["picks ok", S.sim.picks_ok],
    ["violations", Object.entries(S.sim.violations || {}).filter(([, v]) => v).map(([k, v]) => `${k} ${v}`).join(", ") || "none"]]);
  else kv("#sim-kv", [["", "real robot (no ground truth)"]]);
  renderRoutine(m);
  renderTests();
}

// ---------------------------------------------------------------- robot tests (mission routines)
const RT_LABEL = { odom_close_mm: "odometry closure", odom_yaw_deg: "odometry yaw drift", max_heading_err_deg: "max heading error",
  camera_close_mm: "camera closure", camera_yaw_deg: "camera yaw drift", corners: "corners reached", waypoints: "pick poses",
  visited: "visited", reached: "reached", max_sd_mm: "max σ", time_s: "time", abort_reason: "abort reason" };
const RT_UNIT = { _mm: " mm", _deg: "°", _s: " s" };
function rtValue(k, v) {
  if (v === null || v === undefined) return "-";
  if (Array.isArray(v)) return v.length <= 3 && v.every(x => typeof x === "number") ? v.map(x => fmt(x, 3)).join(", ") : `${v.length}`;
  if (typeof v === "object") return JSON.stringify(v);
  if (typeof v === "boolean") return v ? "yes" : "no";
  const u = Object.entries(RT_UNIT).find(([s]) => k.endsWith(s));
  return typeof v === "number" ? (Number.isInteger(v) ? String(v) : fmt(v, 1)) + (u ? u[1] : "") : String(v);
}
function renderRoutine(m) {
  const r = m.routine, card = $("#routines-card");
  card.classList.toggle("running", r?.status === "running");
  $("#zc-apply").hidden = !(r?.name === "zed_cal" && r.result && r.result.x !== undefined);
  if (!r) { $("#rt-state").textContent = "-"; $("#rt-detail").textContent = ""; kv("#rt-kv", []); $("#rt-warn").replaceChildren(); return; }
  $("#rt-state").textContent = `${r.name} · ${r.status}`;
  $("#rt-state").className = "mono " + ({ done: "ok", running: "", stopped: "warnc" }[r.status] ?? "bad");
  $("#rt-detail").textContent = r.status === "running" ? (m.detail || "") : "";
  const res = r.result || {}, pairs = [], warn = [...(res.warnings || [])];
  if (res.error) warn.unshift(res.error);
  if (r.name === "zed_cal" && res.x !== undefined) {
    const mm = v => fmt(v * 1000, 1);
    pairs.push(["ZED centre x / y / z", `${mm(res.x)} / ${mm(res.y)} / ${mm(res.z)} mm${res.assume_centered ? " (y fixed)" : ""}`],
      ["pitch / roll", `${fmt(res.pitch_deg, 2)}° / ${fmt(res.roll_deg, 2)}°`],
      ["yaw", `${fmt(res.yaw_deg, 2)}° ${res.yaw_measured ? "(measured by the drive)" : "(nominal, no drive)"}`],
      ["CCW x, y", res.ccw_xy ? res.ccw_xy.map(mm).join(", ") + " mm" : "-"], ["CW x, y", res.cw_xy ? res.cw_xy.map(mm).join(", ") + " mm" : "-"],
      ["CCW-CW spread", res.spread_mm == null ? "-" : `${fmt(res.spread_mm, 1)} mm`, res.spread_mm > 15 ? "bad" : "ok"],
      ["fit residual", `${fmt(res.residual_mm, 1)} mm`], ["turned", `${fmt(res.turned_deg, 0)}°`], ["ZED poses", res.samples]);
  } else {
    for (const [k, v] of Object.entries(res)) {
      if (["warnings", "error", "ok", "visits", "boxes"].includes(k)) continue;
      pairs.push([RT_LABEL[k] || k.replace(/_/g, " "), rtValue(k, v)]);
    }
    if (res.visits) pairs.push(["pick poses (reached)", `${res.visits.filter(x => x.reached).length} / ${res.visits.length}`]);
    if (res.boxes) pairs.push(["box poses", res.boxes.length]);
  }
  kv("#rt-kv", pairs);
  $("#rt-warn").replaceChildren(...warn.map(w => el("li", {}, w)));
}
$$("[data-routine]").forEach(b => b.addEventListener("click", async () => {
  const name = b.dataset.routine, num = id => Number($(id).value);
  if (name === "game_path" && editRound) return toast("Send round first (the bean map has unsent edits)", true);
  const params = name === "square" ? { side: num("#sq-side"), speed: num("#sq-speed"), laps: num("#sq-laps"), direction: $("#sq-dir").value }
    : name === "zed_cal" ? { spin_rate: num("#zc-rate"), turns: num("#zc-turns"), drive_m: num("#zc-drive"), assume_centered: $("#zc-centered").checked }
      : {};
  releaseKeys();
  const r = await api("/api/routine", { name, params });
  toast(r.message || r.detail || name, !r.ok);
}));
$("#zc-apply").addEventListener("click", async () => {
  const res = S?.mission?.routine?.result;
  if (!res || res.x === undefined) return;
  const body = { x: res.x, y: res.y, z: res.z, pitch_deg: res.pitch_deg, yaw_deg: res.yaw_deg };
  const warn = res.warnings?.length ? `\n\nWarnings:\n- ${res.warnings.join("\n- ")}` : "";
  if (!confirm(`Store the ZED centre x ${fmt(res.x, 3)} y ${fmt(res.y, 3)} z ${fmt(res.z, 3)} m, pitch ${fmt(res.pitch_deg, 2)}°, ` +
    `yaw ${fmt(res.yaw_deg, 2)}° in robot.yaml (localization, vision, mission)?${warn}`)) return;
  const r = await api("/api/zed_calibration/apply", body);
  toast(r.ok ? `${r.written.length} parameters stored: Save YAML, then restart the nodes` : (r.message || r.detail), !r.ok);
  if ($("#view-tests").classList.contains("active")) loadConfig(); else CFG = null;
});
$$("[data-mission]").forEach(b => b.addEventListener("click", async () => {
  const command = b.dataset.mission;
  if (command === "reset") { editRound = null; $("#send-round").textContent = "Send round"; }
  const r = await api("/api/mission", { command }); toast(r.message || command, !r.ok);
}));
$("#send-round").addEventListener("click", async () => {
  const rnd = editRound || S?.round;
  if (!rnd) return toast("no round to send", true);
  const r = await api("/api/round", { round: { beans: rnd.beans, pools: rnd.pools, box_sectors: rnd.box_sectors } });
  toast(r.message || "", !r.ok);
  if (r.ok) { editRound = null; $("#send-round").textContent = "Send round"; }
});
$("#new-seed").addEventListener("click", async () => {
  editRound = null;
  const r = await api("/api/round", { seed: Number($("#seed").value) }); toast(r.message || "", !r.ok);
});

// ---------------------------------------------------------------- omni jog (deadman)
let jogVec = [0, 0, 0], jogTimer = 0;
const keys = new Set();
const KEYMAP = { KeyW: [1, 0, 0], KeyS: [-1, 0, 0], KeyA: [0, 1, 0], KeyD: [0, -1, 0], KeyQ: [0, 0, 1], KeyE: [0, 0, -1] };
$("#jog-speed").addEventListener("input", e => $("#jog-speed-v").textContent = Number(e.target.value).toFixed(2));
function jogSend() {
  const v = Number($("#jog-speed").value);
  api("/api/drive", { vx: jogVec[0] * v, vy: jogVec[1] * v, wz: jogVec[2] * v * 4 }).then(r => { if (r && !r.ok && r.message) toast(r.message, true); });
}
function startJog(vec) {
  jogVec = vec;
  if (!vec.some(x => x)) return stopJog();
  jogSend(); clearInterval(jogTimer); jogTimer = setInterval(jogSend, 100);
}
function stopJog() {
  clearInterval(jogTimer); jogTimer = 0;
  if (jogVec.some(x => x)) { jogVec = [0, 0, 0]; api("/api/drive", { vx: 0, vy: 0, wz: 0 }); }
  $$(".jog-b").forEach(b => b.classList.remove("held"));
}
$$(".jog-b").forEach(b => {
  b.addEventListener("pointerdown", e => { e.preventDefault(); b.setPointerCapture(e.pointerId); b.classList.add("held"); startJog(b.dataset.jog.split(",").map(Number)); });
  ["pointerup", "pointercancel", "lostpointercapture"].forEach(t => b.addEventListener(t, stopJog));
});
function keyVec() { const v = [0, 0, 0]; for (const k of keys) KEYMAP[k].forEach((x, i) => v[i] += x); return v.map(x => Math.max(-1, Math.min(1, x))); }
// ---------------------------------------------------------------- manual teleop (heading lock)
// MANUAL mode: W/A/S/D/Q/E on any tab -> /api/teleop -> /teleop/cmd_vel -> mission_node (heading lock) -> /cmd_vel.
// AUTO mode: the keys keep their old meaning (raw omni jog on the tests tab).
let ctlMode = "auto", ctlPendingUntil = 0, teleTimer = 0, teleVec = [0, 0, 0], hintT = 0;
const isManual = () => ctlMode === "manual";
const typing = () => /INPUT|SELECT|TEXTAREA/.test(document.activeElement.tagName);
$("#tele-speed").addEventListener("input", e => $("#tele-speed-v").textContent = Number(e.target.value).toFixed(2));
$("#tele-spin").addEventListener("input", e => $("#tele-spin-v").textContent = Number(e.target.value).toFixed(1));
function teleSend() {
  api("/api/teleop", { fx: teleVec[0], fy: teleVec[1], spin: teleVec[2], speed: Number($("#tele-speed").value),
    spin_speed: Number($("#tele-spin").value) }).then(r => { if (r && !r.ok && r.message) toast(r.message, true); });
}
function teleUpdate() {
  teleVec = keyVec();
  $$(".keys kbd").forEach(k => k.classList.toggle("held", keys.has(k.dataset.k)));
  clearInterval(teleTimer); teleTimer = 0;
  teleSend();                                                          // send the change now (release sends the zero)
  if (teleVec.some(x => x)) teleTimer = setInterval(teleSend, 100);   // keep the 0.3 s deadman fed
}
function releaseKeys() {
  const had = keys.size > 0 || teleTimer; keys.clear();
  $$(".keys kbd").forEach(k => k.classList.remove("held"));
  if (isManual() && had) teleUpdate(); else { clearInterval(teleTimer); teleTimer = 0; }
  stopJog();
}
async function setControl(mode) {
  releaseKeys();
  ctlMode = mode; ctlPendingUntil = performance.now() + 1500; renderControl();
  const r = await api("/api/control", { mode });
  toast(r.message || mode, !r.ok);
  if (r.mode) ctlMode = r.mode;
  renderControl();
}
$("#ctl-mode").addEventListener("click", () => setControl(isManual() ? "auto" : "manual"));
$$("[data-ctl]").forEach(b => b.addEventListener("click", () => setControl(b.dataset.ctl)));
document.addEventListener("keydown", e => {
  if (typing() || e.ctrlKey || e.metaKey || e.altKey) return;
  if (e.code === "KeyM" && !e.repeat) { e.preventDefault(); setControl(isManual() ? "auto" : "manual"); return; }
  if (!KEYMAP[e.code]) return;
  if (isManual()) {
    e.preventDefault();
    if (e.repeat || keys.has(e.code)) return;
    keys.add(e.code); teleUpdate(); return;
  }
  if ($("#view-tests").classList.contains("active")) {
    if (e.repeat) return;
    keys.add(e.code); startJog(keyVec()); return;
  }
  if (performance.now() - hintT > 4000) { hintT = performance.now(); toast("AUTO mode: press M (or MANUAL) to drive with W/A/S/D + Q/E"); }
});
document.addEventListener("keyup", e => {
  if (!keys.delete(e.code)) return;
  if (isManual()) return teleUpdate();
  const v = keyVec(); v.some(x => x) ? startJog(v) : stopJog();
});
window.addEventListener("blur", releaseKeys);
document.addEventListener("visibilitychange", () => { if (document.hidden) releaseKeys(); });

function renderControl() {
  const c = (S && S.control) || {};
  if (S && performance.now() > ctlPendingUntil && c.mode && c.mode !== ctlMode) {   // the robot is the source of truth
    ctlMode = c.mode;
    if (ctlMode !== "manual") releaseKeys();
  }
  const man = isManual();
  const b = $("#ctl-mode");
  b.textContent = man ? "MANUAL" : "AUTO"; b.classList.toggle("manual", man); b.setAttribute("aria-pressed", String(man));
  $$("[data-ctl]").forEach(x => x.classList.toggle("on", x.dataset.ctl === ctlMode));
  $("#teleop-card").classList.toggle("manual", man);
  $(".keys").classList.toggle("off", !man);
  const lk = man ? (c.lock || "idle") : "off";
  const label = { locked: "LOCKED", spinning: "released (spinning)", settling: "settling", idle: "idle", no_yaw: "no yaw source", off: "off (auto)" }[lk] || lk;
  const lb = $("#lock-badge"); lb.textContent = "heading lock: " + label; lb.className = "lock " + lk;
  const cmd = c.cmd || [0, 0, 0];
  kv("#tele-kv", [["mode", man ? `MANUAL${S?.mission?.paused ? " · mission paused" : ""}` : "AUTO", man ? "warnc" : ""],
    ["yaw / target", `${fmt(c.yaw_deg, 1)}° / ${fmt(c.target_deg, 1)}°`], ["error", c.error_deg == null ? "-" : `${fmt(c.error_deg, 2)}°`],
    ["yaw source", c.source || "-"], ["cmd vx vy wz", `${fmt(cmd[0])} ${fmt(cmd[1])} ${fmt(cmd[2])}`]]);
}

// ---------------------------------------------------------------- component tests
function buildMotors() {
  const tb = $("#motor-tbl tbody");
  tb.replaceChildren(...WHEELS.map((w, i) => {
    const pwm = el("input", { type: "number", value: 120, min: -255, max: 255, step: 5 });
    const ms = el("input", { type: "number", value: 1000, min: 50, max: 5000, step: 50 });
    return el("tr", {}, el("td", {}, `M${i + 1} ${w}`), el("td", {}, pwm), el("td", {}, ms),
      el("td", {}, el("button", { class: "btn small", onclick: () => test("motor_pwm", [i, Number(pwm.value), Number(ms.value)]) }, "spin"), " ",
        el("button", { class: "btn small", onclick: () => test("motor_pwm", [i, -Number(pwm.value), Number(ms.value)]) }, "rev"), " ",
        el("button", { class: "btn small", onclick: () => test("motor_rpm", [i, 30, Number(ms.value)]) }, "30 rpm")),
      el("td", { class: "mono", id: `m-rpm-${i}` }, "-"), el("td", { class: "mono", id: `m-tick-${i}` }, "-"),
      el("td", {}, el("button", { class: "btn small", onclick: () => signCheck(i) }, "check"), " ", el("span", { id: `m-sign-${i}`, class: "mono" }, "")));
  }));
}
async function signCheck(i) {
  const t0 = S?.wheels?.ticks?.[i] ?? 0;
  const r = await test("motor_pwm", [i, 100, 500], true);
  const out = $(`#m-sign-${i}`);
  if (!r.ok) { out.textContent = r.message; out.className = "mono bad"; return; }
  await new Promise(res => setTimeout(res, 800));
  const d = (S?.wheels?.ticks?.[i] ?? 0) - t0;
  out.textContent = d > 5 ? `ok (+${d})` : d < -5 ? `INVERTED (${d})` : `no motion (${d})`;
  out.className = "mono " + (d > 5 ? "ok" : "bad");
}
$("#enc-zero").addEventListener("click", () => api("/api/zero", { what: "enc" }).then(r => toast(r.message || "", !r.ok)));

// The Teensy has no servo position feedback: the bar shows the last commanded angle (unknown until the
// first move from this page). Moves send servo_us over the full 0-180 deg range, so a limit can be found
// past the stored one; the mission's servo_pose commands are clamped to the limits by the firmware.
const SERVO = { pos: {}, sendT: {}, calPose: {} };
async function setCalibration(path, value, apply = true) {
  const r = await api("/api/config", { kind: "calibration", path, value, apply });
  toast(r.ok ? `${path.join(".")} = ${JSON.stringify(r.value)} · ${r.message}` : (r.detail || r.message), !r.ok || r.applied === false && apply);
  await loadConfig();
  return r;
}
function servoCard(name, c) {
  const id = SERVO_IDS[name], poses = Object.entries(c.poses || {});
  const toUs = d => Math.round(c.min_us + (c.max_us - c.min_us) * d / 180);
  const pct = d => `${Math.max(0, Math.min(180, d)) / 1.8}%`;
  const readout = el("span", { class: "mono sv-read" }), warn = el("span", { class: "small warnc" });
  const fill = el("div", { class: "sv-fill" }), knob = el("div", { class: "sv-knob" });
  const band = el("div", { class: "sv-band", title: `limits ${c.min_deg}-${c.max_deg}°`,
    style: `left:${pct(c.min_deg)};width:calc(${pct(c.max_deg)} - ${pct(c.min_deg)})` });
  const marks = poses.map(([p, d]) => el("div", { class: "sv-mark", style: `left:${pct(d)}`, title: `${p} ${d}°` },
    el("span", {}, p)));
  const range = el("input", { type: "range", min: 0, max: 180, step: 1, class: "sv-range", "aria-label": `${name} angle` });
  const num = el("input", { type: "number", min: 0, max: 180, step: 1, class: "sv-num" });
  const render = () => {
    const d = SERVO.pos[name];
    const known = d !== undefined;
    fill.style.width = known ? pct(d) : "0"; knob.style.left = known ? pct(d) : "0"; knob.hidden = !known;
    range.value = known ? d : (poses[0]?.[1] ?? 90);
    num.value = known ? d : "";
    readout.textContent = known ? `${d}° · ${toUs(d)} µs` : "position unknown";
    const out = known && (d < c.min_deg || d > c.max_deg);
    warn.textContent = out ? `outside limits ${c.min_deg}-${c.max_deg}°` : "";
    fill.classList.toggle("out", out);
    calBtn.textContent = `Calibrate ${calSel.value} = ${known ? d + "°" : "current"}`;
    calBtn.disabled = !known; minBtn.disabled = maxBtn.disabled = !known;
  };
  const move = (d, now = false) => {
    d = Math.round(Math.max(0, Math.min(180, Number(d))));
    if (!Number.isFinite(d)) return;
    SERVO.pos[name] = d; render();
    clearTimeout(SERVO.sendT[name]);
    SERVO.sendT[name] = setTimeout(() => test("servo_us", [c.channel, toUs(d)], true), now ? 0 : 60);
  };
  range.addEventListener("input", () => move(range.value));
  num.addEventListener("change", () => move(num.value, true));
  const nudge = k => el("button", { class: "btn small", onclick: () => move((SERVO.pos[name] ?? Number(range.value)) + k, true) },
    k > 0 ? `+${k}` : `${k}`);
  const goPose = (p, k, d) => el("button", { class: "btn small", title: `servo_pose ${id} ${k} (clamped to the limits)`,
    onclick: async () => { const r = await test("servo_pose", [id, k], true); if (r.ok) { SERVO.pos[name] = Math.max(c.min_deg, Math.min(c.max_deg, d)); render(); } } },
    `${p} ${d}°`);
  const calSel = el("select", { "aria-label": `${name} pose to calibrate` },
    ...poses.map(([p]) => el("option", { value: p }, p)));
  if (SERVO.calPose[name]) calSel.value = SERVO.calPose[name];
  calSel.addEventListener("change", () => { SERVO.calPose[name] = calSel.value; render(); });
  const calBtn = el("button", { class: "btn small primary", onclick: () => setCalibration(["servos", name, "poses", calSel.value], SERVO.pos[name]) });
  const minBtn = el("button", { class: "btn small", onclick: () => setCalibration(["servos", name, "min_deg"], SERVO.pos[name]) }, "set min");
  const maxBtn = el("button", { class: "btn small", onclick: () => setCalibration(["servos", name, "max_deg"], SERVO.pos[name]) }, "set max");
  const card = el("div", { class: "servo" },
    el("div", { class: "row" }, el("strong", {}, name), el("span", { class: "dim small" }, `PCA ch ${c.channel}`), readout),
    el("div", { class: "sv-track" }, band, fill, ...marks, knob, range),
    el("div", { class: "sv-scale dim small mono" }, el("span", {}, "0°"), el("span", {}, "90°"), el("span", {}, "180°")),
    el("div", { class: "row" }, nudge(-5), nudge(-1), num, nudge(1), nudge(5), warn),
    el("div", { class: "row" }, el("span", { class: "dim small" }, "go to"), ...poses.map(([p, d], k) => goPose(p, k, d))),
    el("div", { class: "row" }, calSel, calBtn, minBtn, maxBtn));
  render();
  return card;
}
function buildServos() {
  const servos = CFG?.calibration?.servos || {};
  $("#servos").replaceChildren(...Object.entries(servos).map(([name, c]) => servoCard(name, c)));
}
$("#servo-safe").addEventListener("click", async () => {
  for (const id of Object.values(SERVO_IDS)) await test("servo_pose", [id, 0], true);
  for (const [name, c] of Object.entries(CFG?.calibration?.servos || {})) {
    const d = Object.values(c.poses || {})[0];
    if (d !== undefined) SERVO.pos[name] = Math.max(c.min_deg, Math.min(c.max_deg, d));
  }
  buildServos();
  toast("all servos at pose 0 (home / closed / neutral)");
});
$("#elev-up").addEventListener("click", () => test("elevator", [Number($("#elev-pwm").value), 9000]));
$("#elev-down").addEventListener("click", () => test("elevator", [-Number($("#elev-pwm").value), 9000]));
$("#elev-stop").addEventListener("click", () => test("elevator", [0, 0]));
$("#tof-rescan").addEventListener("click", () => test("tof_rescan"));
$("#bno-reset").addEventListener("click", () => api("/api/zero", { what: "bno" }).then(r => toast(r.message || "", !r.ok)));
$("#zero-tilt").addEventListener("click", async () => {
  const r = await api("/api/zero", { what: "tilt" });
  toast(r.ok ? `tilt zero pitch ${fmt(r.pitch_deg, 3)}° roll ${fmt(r.roll_deg, 3)}° (Save to keep)` : r.message, !r.ok);
  loadConfig();
});

function renderTests() {
  if (!S || !$("#view-tests").classList.contains("active")) return;
  S.wheels.rpm.forEach((r, i) => { const a = $(`#m-rpm-${i}`); if (a) a.textContent = fmt(r, 1); });
  S.wheels.ticks.forEach((t, i) => { const a = $(`#m-tick-${i}`); if (a) a.textContent = t; });
  const se = S.sensors, h = S.health || {};
  $("#elev-state").textContent = se.elevator;
  kv("#elev-kv", [["limit top", se.limits?.top ? "pressed" : "open"], ["limit bottom", se.limits?.bottom ? "pressed" : "open"]]);
  const tz = CFG?.calibration?.imu?.zed_tilt_zero || {};
  kv("#sens-kv", [...TOF.map(([l, k]) => [`ToF ${l}`, se.tof?.[k] == null ? "none" : `${fmt(se.tof[k], 3)} m`]),
    ["ZED pitch / roll", `${fmt(se.imu?.pitch_deg, 2)}° / ${fmt(se.imu?.roll_deg, 2)}°`],
    ["tilt zero (stored)", `${fmt(tz.pitch_deg, 3)}° / ${fmt(tz.roll_deg, 3)}°`],
    ["EKF tilt residual", `${fmt(S.loc.tilt_pitch_deg, 2)}° / ${fmt(S.loc.tilt_roll_deg, 2)}°`],
    ["BNO085", `${fmt(se.bno_yaw_deg, 1)}° · ${h.bno_state || "-"}`]]);
  kv("#jog-kv", [["cmd", `vx ${fmt(S.jog?.vx)} vy ${fmt(S.jog?.vy)} wz ${fmt(S.jog?.wz)}`], ["active", S.jog?.active ? "yes" : "no"],
    ["mission", S.mission.state]]);
}

// ---------------------------------------------------------------- config forms
function input(value, onchange, opts = {}) {
  let e;
  if (opts.choices) {
    e = el("select", {}, ...opts.choices.map(c => { const o = el("option", { value: c }, c); if (c === value) o.selected = true; return o; }));
    e.addEventListener("change", () => onchange(e.value));
  } else if (typeof value === "boolean") {
    e = el("input", { type: "checkbox" }); e.checked = value; e.addEventListener("change", () => onchange(e.checked));
  } else if (typeof value === "number") {
    e = el("input", { type: "number", step: opts.step || "any", value }); e.addEventListener("change", () => onchange(Number(e.value)));
  } else if (Array.isArray(value)) {
    e = el("input", { type: "text", value: JSON.stringify(value) }); e.addEventListener("change", () => onchange(e.value));
  } else {
    e = el("input", { type: "text", value: value ?? "" }); e.addEventListener("change", () => onchange(e.value));
  }
  return e;
}
async function setParam(node, name, value, quiet) {
  const r = await api("/api/config", { kind: "param", node, name, value });
  if (!quiet) toast(r.ok ? `${node}.${name} = ${JSON.stringify(r.value)} (${r.live ? (r.applied ? "applied live" : r.message) : r.message})` : (r.detail || r.message), !r.ok);
  return r;
}
async function loadConfig() {
  CFG = await api("/api/config");
  if (!CFG || CFG.ok === false) return;
  const P = CFG.params;
  // camera extrinsics: the ZED centre in base_link (localization + vision share them; mission uses pitch / yaw).
  // Robot tests -> ZED position calibration measures x / y / z.
  const cam = $("#cam-form"); cam.replaceChildren();
  for (const k of ["cam_x", "cam_y", "cam_z", "cam_pitch_deg", "cam_yaw_deg", "cam_fovy_deg"]) {
    const v = P.localization?.[k]; if (v === undefined) continue;
    cam.append(el("label", {}, k), input(v, async nv => {
      const nodes = ["localization", "vision", "mission"].filter(n => P[n] && k in P[n]);
      for (const n of nodes) await setParam(n, k, nv, true);
      toast(`${k} = ${nv} (${nodes.join(" + ")}; applies on restart)`);
    }, { step: 0.001 }));
  }
  const ai = $("#ai-form"); ai.replaceChildren();
  const choices = { detector: ["ai", "classical"], backend: ["auto", "tensorrt", "onnx-cuda", "onnx-cpu", "torch"] };
  for (const k of ["detector", "backend", "tape_thr", "base_thr", "use_base", "imu_level", "fp16", "bean_min_fraction", "bean_s_min", "bean_v_min", "bean_v_black_max"]) {
    const v = P.vision?.[k]; if (v === undefined) continue;
    const live = (CFG.live.vision || []).includes(k);
    ai.append(el("label", {}, k + (live ? "" : " *")), input(v, nv => setParam("vision", k, nv), { choices: choices[k], step: 0.01 }));
  }
  ai.append(el("span", { class: "dim small" }, "* restart"), el("span"));
  // sorting
  const so = CFG.sorting || {}, sf = $("#sort-form"); sf.replaceChildren();
  const setSort = async (key, sub, value) => { const r = await api("/api/config", { kind: "sorting", key, sub, value }); toast(r.message || r.detail || "", !r.ok); loadConfig(); };
  for (const [key, opts] of [["class_box", ["red", "blue"]], ["class_side", ["left", "right"]]])
    for (const sub of ["ripe", "overripe"]) sf.append(el("label", {}, `${key}.${sub}`), input(so[key]?.[sub], v => setSort(key, sub, v), { choices: opts }));
  for (const sub of ["left", "right"]) sf.append(el("label", {}, `side_door.${sub}`), input(so.side_door?.[sub], v => setSort("side_door", sub, v), { choices: ["benefit1", "benefit2"] }));
  sf.append(el("label", {}, "verified on robot"), input(!!so.verified, v => setSort("verified", "", v)));
  $("#sort-chain").replaceChildren(...["ripe", "overripe"].map(c => {
    const side = so.class_side?.[c], door = so.side_door?.[side], box = so.class_box?.[c];
    return el("li", {}, `${c} → separator ${side} → ${door} → ${box} box`);
  }));
  buildTuning();
  // all params
  const pr = $("#params"); pr.replaceChildren();
  for (const [node, vals] of Object.entries(P)) {
    const f = el("div", { class: "form" });
    for (const [k, v] of Object.entries(vals)) f.append(el("label", { class: "small" }, k), input(v, nv => setParam(node, k, nv)));
    pr.append(el("fieldset", {}, el("legend", {}, node), f));
  }
  $("#cfg-paths").textContent = Object.entries(CFG.paths).map(([k, p]) => `${k}: ${p}`).join("  ·  ") + (CFG.dirty.length ? `  ·  unsaved: ${CFG.dirty.join(", ")}` : "");
  buildServos();
}
// PID & tunables: one place for every loop gain. "live" values apply as soon as they change (mission
// teleop_* through the ROS parameter callback, Teensy values through the matching TEST command);
// Save YAML keeps them, Push to Teensy also writes the Teensy ones to its EEPROM.
const TUNE = {
  teleop: [["teleop_kp", 0.05], ["teleop_ki", 0.05], ["teleop_kd", 0.01], ["teleop_max_corr", 0.05],
    ["teleop_max_lin", 0.05], ["teleop_max_spin", 0.1], ["teleop_deadman_s", 0.05]],
  yaw: [["kp", 0.05, true], ["ki", 0.001, true], ["kd", 0.01, true], ["omega_max", 0.01, true], ["omega_min", 0.01], ["deadband_deg", 0.1]],
  wheel: [["kp", true], ["ki", true], ["kd", true], ["ff_slope", true], ["ff_offset", false]],
  mission: [["travel_speed", 0.01], ["near_speed", 0.01], ["flap_hold_m", 0.001], ["green_veto_m", 0.001], ["fault_grace_s", 0.05],
    ["link_timeout_s", 0.05], ["camera_timeout_s", 0.05], ["imu_timeout_s", 0.05]],
};
function tuneField(form, label, live, inp) {
  form.append(el("label", { class: "small", title: live ? "applies live" : "applies on restart / reflash" }, label + (live ? "" : " *")), inp);
}
function buildTuning() {
  const P = CFG.params || {}, cal = CFG.calibration || {};
  const tl = $("#tune-teleop"); tl.replaceChildren();
  const liveM = CFG.live?.mission || [];
  for (const [k, step] of TUNE.teleop) if (P.mission?.[k] !== undefined)
    tuneField(tl, k.slice(7), liveM.includes(k), input(P.mission[k], v => setParam("mission", k, v), { step }));
  const ty = $("#tune-yaw"); ty.replaceChildren();
  for (const [k, step, live] of TUNE.yaw) if (cal.yaw_pid?.[k] !== undefined)
    tuneField(ty, k, live, input(cal.yaw_pid[k], v => setCalibration(["yaw_pid", k], v, live), { step }));
  const g = cal.wheels || {};
  $("#gain-tbl").replaceChildren(el("tr", {}, el("th", {}, ""), ...TUNE.wheel.map(([c, live]) => el("th", { title: live ? "live" : "firmware compile-time" }, c + (live ? "" : " *")))),
    ...WHEELS.map(w => el("tr", {}, el("td", {}, w), ...TUNE.wheel.map(([c, live]) => el("td", {}, input(g[w]?.[c] ?? 0,
      v => setCalibration(["wheels", w, c], v, live), { step: 0.01 }))))));
  const tm = $("#tune-mission"); tm.replaceChildren();
  for (const [k, step] of TUNE.mission) if (P.mission?.[k] !== undefined)
    tuneField(tm, k, liveM.includes(k), input(P.mission[k], v => setParam("mission", k, v), { step }));
}
$("#cfg-save").addEventListener("click", async () => { const r = await api("/api/config/save", {}); toast(r.ok ? "saved: " + Object.values(r.written).join(", ") : r.message, !r.ok); loadConfig(); });
$("#cfg-push").addEventListener("click", async () => {
  const r = await api("/api/config/push", {});
  const bad = (r.results || []).filter(x => !x.ok);
  toast(r.ok ? "calibration pushed and saved to EEPROM" : `push failed: ${bad.map(b => (b.item || "save") + " " + b.message).join("; ")}`, !r.ok);
});

// ---------------------------------------------------------------- Teensy firmware
const FW = { next: 0, timer: 0, running: false, hex: null };
async function fwPoll() {
  clearTimeout(FW.timer);
  let r;
  try { r = await (await fetch(`/api/firmware?since=${FW.next}`)).json(); } catch (e) { r = null; }
  if (r) fwRender(r);
  if (r?.running) FW.timer = setTimeout(fwPoll, 500);
}
function fwRender(r) {
  if (r.next < FW.next) { $("#fw-log").textContent = ""; }            // server restarted: log starts over
  if (r.log.length) {
    const pre = $("#fw-log"), atEnd = pre.scrollTop + pre.clientHeight >= pre.scrollHeight - 4;
    pre.textContent += r.log.join("\n") + "\n";
    if (atEnd) pre.scrollTop = pre.scrollHeight;
  }
  FW.next = r.next;
  const wasRunning = FW.running;
  FW.running = r.running; FW.hex = r.hex;
  $("#fw-avail").textContent = r.available ? "" : r.reason;
  $("#fw-avail").className = "small " + (r.available ? "dim" : "warnc");
  $("#fw-hex").textContent = r.hex ? `${r.hex.name} · ${(r.hex.bytes / 1024).toFixed(1)} KiB image · ${r.hex.start}-${r.hex.end} · sha256 ${r.hex.sha256}` : "no .hex uploaded";
  const pct = r.running ? (r.steps ? 100 * Math.max(r.step - 0.5, 0) / r.steps : 2) : (r.result ? 100 : 0);
  const fill = $("#fw-fill");
  fill.style.width = pct + "%"; fill.className = "fw-fill " + (r.result === "ok" ? "ok" : r.result === "fail" ? "bad" : "");
  $("#fw-phase").textContent = r.running ? `${r.step}/${r.steps || "?"} ${r.phase}` : (r.result ? `${r.result === "ok" ? "Done" : "Failed"}: ${r.message}` : "");
  $("#fw-phase").className = "small " + (r.result === "ok" ? "ok" : r.result === "fail" ? "bad" : "");
  const dis = !r.available || r.running;
  $("#fw-upload").disabled = r.running;
  $("#fw-flash-hex").disabled = dis || !r.hex;
  $("#fw-flash-build").disabled = dis;
  if (wasRunning && !r.running) toast(r.result === "ok" ? "firmware flashed; e-stop still ON" : `flash failed: ${r.message}`, r.result !== "ok");
}
$("#fw-upload").addEventListener("click", async () => {
  const f = $("#fw-file").files[0];
  if (!f) { toast("choose a .hex file first", true); return; }
  try {
    const resp = await fetch(`/api/firmware/hex?name=${encodeURIComponent(f.name)}`, { method: "POST", body: f, headers: { "Content-Type": "application/octet-stream" } });
    const j = await resp.json().catch(() => ({}));
    toast(resp.ok ? `uploaded ${j.hex.name} (${(j.hex.bytes / 1024).toFixed(1)} KiB)` : (j.detail || j.message || resp.status), !resp.ok);
  } catch (e) { toast(String(e), true); }
  fwPoll();
});
async function fwFlash(source) {
  const what = source === "hex" ? `flash ${FW.hex?.name}` : "build the firmware and flash it";
  if (!confirm(`This e-stops the robot and stops the mission, then will ${what}. Continue?`)) return;
  $("#fw-log").textContent = ""; FW.next = 0;
  const r = await api("/api/firmware/flash", { source });
  if (r.ok) { toast("flashing: robot e-stopped"); releaseKeys(); }
  fwPoll();
}
$("#fw-flash-hex").addEventListener("click", () => fwFlash("hex"));
$("#fw-flash-build").addEventListener("click", () => fwFlash("build"));

// ---------------------------------------------------------------- boot
(async function boot() {
  G = await api("/api/field");
  buildMotors();
  connectState(); connectVideo();
  if ($("#view-tests").classList.contains("active")) loadConfig();
  fwPoll();
  window.matchMedia("(prefers-color-scheme: dark)").addEventListener("change", drawMap);
})();
