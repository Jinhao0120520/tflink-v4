#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
雙機即時 3D 位置、P2P UWB 測距與 ESP-NOW 遙控轉傳上位機
- 被動連線所有已接入的 XIAO ESP32-S3 (dtr=False, rts=False 不重置序列埠)
- 同時接上 COM10 + COM22 時分別顯示雙機即時數據；僅接單板時自動以 ESP-NOW peer 欄位補齊另一機
- 修正為右手座標系俯視投影（俯視從天花板往下看機頂，絕不從機腹往上看）
"""

import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time
import webbrowser

import serial
import serial.tools.list_ports

HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>雙機即時 3D 位置與遙控轉傳上位機</title>
<style>
  :root {
    --bg: #0f172a; --card: #1e293b; --border: #334155; --fg: #f1f5f9;
    --muted: #94a3b8; --cA: #38bdf8; --cB: #34d399; --warn: #f59e0b; --err: #ef4444;
  }
  * { box-sizing: border-box; }
  body { margin: 0; font-family: system-ui, -apple-system, sans-serif; background: var(--bg); color: var(--fg); }
  header { display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between; gap: 10px;
           padding: 10px 16px; border-bottom: 1px solid var(--border); background: var(--card); }
  header h1 { margin: 0; font-size: 16px; font-weight: 600; }
  .btns { display: flex; flex-wrap: wrap; gap: 8px; }
  button { background: #0f172a; color: var(--fg); border: 1px solid var(--border); border-radius: 6px;
           padding: 6px 12px; font-size: 12px; cursor: pointer; }
  button:hover { border-color: var(--cA); }
  main { display: grid; grid-template-columns: 1fr 340px; gap: 12px; padding: 12px; height: calc(100vh - 58px); }
  @media (max-width: 900px) { main { grid-template-columns: 1fr; height: auto; } }
  .panel { background: var(--card); border: 1px solid var(--border); border-radius: 10px; overflow: hidden; display: flex; flex-direction: column; }
  #canvasWrap { position: relative; flex: 1; min-height: 420px; }
  canvas { display: block; width: 100%; height: 100%; cursor: grab; }
  canvas:active { cursor: grabbing; }
  .hud { position: absolute; top: 10px; left: 12px; font-size: 12px; color: var(--muted); pointer-events: none; }
  .badge { position: absolute; top: 10px; right: 12px; font-size: 12px; font-family: monospace;
           padding: 3px 8px; border-radius: 6px; background: rgba(15,23,42,.85); border: 1px solid var(--border); }
  .side { padding: 12px; gap: 10px; overflow-y: auto; }
  .box { border: 1px solid var(--border); border-radius: 8px; padding: 10px; background: #0f172a; font-size: 12px; }
  .box h2 { margin: 0 0 6px; font-size: 13px; display: flex; justify-content: space-between; }
  .kv { display: flex; justify-content: space-between; font-family: monospace; margin: 2px 0; }
  .rc-row { display: grid; grid-template-columns: 44px 1fr 48px; align-items: center; gap: 6px; margin: 4px 0; font-family: monospace; font-size: 12px; }
  .bar-bg { height: 10px; background: #1e293b; border-radius: 4px; position: relative; overflow: hidden; }
  .bar-a { position: absolute; top: 0; bottom: 0; background: var(--cA); opacity: 0.85; }
  .bar-b { position: absolute; top: 2px; bottom: 2px; background: var(--cB); opacity: 0.9; }
</style>
</head>
<body>
<header>
  <h1>雙機即時 3D 位置 · P2P UWB · ESP-NOW 遙控轉傳</h1>
  <div class="btns">
    <button onclick="setView(0)">斜視</button>
    <button onclick="setView(1)">俯視 (機頂朝下看)</button>
    <button onclick="setView(2)">側視</button>
    <button onclick="alignYaw()">對齊航向 (軟體歸零)</button>
    <button onclick="resetVisYaw()">重設視覺航向 (VIS_RESET)</button>
    <button id="ajBtn" onclick="toggleAntiJitter()">防抖鎖定: ON</button>
    <button onclick="clearTrails()">清除軌跡</button>
    <button onclick="resetPos()">歸零 DR 座標 (POS_RESET)</button>
  </div>
</header>
<main>
  <div class="panel">
    <div id="canvasWrap">
      <canvas id="c3d"></canvas>
      <div class="hud">拖曳旋轉 · 滾輪縮放 · 雙擊重設視角</div>
      <div id="connBadge" class="badge">連線中...</div>
    </div>
  </div>
  <div class="panel side">
    <div class="box">
      <h2><span style="color:var(--cA)">A 主機 (NODE 5 · Leader)</span><span id="aPort">-</span></h2>
      <div class="kv"><span>UWB / ANTD</span><span id="aUwb">-</span></div>
      <div class="kv"><span>實測距離 / ΔP</span><span id="aDist">-</span></div>
      <div class="kv"><span>OK / REJ / Cam</span><span id="aCnt">-</span></div>
      <div class="kv"><span>ESP TX / RX / 丟包</span><span id="aEsp">-</span></div>
      <div class="kv"><span>RC 封包 / 航向</span><span id="aYaw">-</span></div>
      <div class="kv"><span>姿態 (R / P)</span><span id="aAtt">-</span></div>
      <div class="kv"><span>NED (m) / Src</span><span id="aPos">-</span></div>
    </div>
    <div class="box">
      <h2><span style="color:var(--cB)">B 從機 (NODE 6 · Follower)</span><span id="bPort">-</span></h2>
      <div class="kv"><span>UWB / ANTD</span><span id="bUwb">-</span></div>
      <div class="kv"><span>實測距離 / 水平</span><span id="bDist">-</span></div>
      <div class="kv"><span>OK / REJ / Cam</span><span id="bCnt">-</span></div>
      <div class="kv"><span>TX / RX / OVR / 丟包</span><span id="bEsp">-</span></div>
      <div class="kv"><span>航向 / Δψ / 偏置</span><span id="bYaw">-</span></div>
      <div class="kv"><span>姿態 (R / P)</span><span id="bAtt">-</span></div>
      <div class="kv"><span>NED (m) / Guard</span><span id="bPos">-</span></div>
    </div>
    <div class="box">
      <h2><span>RC CH1–CH8 (藍=A / 綠=B飛控實收)</span><span id="relayMode">-</span></h2>
      <div id="rcBars"></div>
    </div>
  </div>
</main>
<script>
const canvas = document.getElementById('c3d');
const wrap = document.getElementById('canvasWrap');
const ctx = canvas.getContext('2d');
const ROOM = { x: 5.0, y: 5.0, z: 2.4 };
const ORIGIN_A = { x: 1.25, y: 2.5 };
const PRESETS = [
  { yaw: -0.68, pitch: 0.44, dist: 8.2 },
  { yaw: -1.57, pitch: 1.48, dist: 7.8 },
  { yaw: 0.0, pitch: 0.14, dist: 8.2 }
];
let cam = { ...PRESETS[0] };
let W = 640, H = 420;
let data = { leader_a: null, follower_b: null, ports: [] };
let trailA = [], trailB = [];
let yawOffsetB = 0; try { localStorage.removeItem('yawOffsetB'); } catch (e) {}
let antiJitter = true;
let smoothPose = { a: null, b: null };
let heldUwb = null;
let refNed = { a: [0, 0, 0], b: [0, 0, 0] };
let uwbBaseX = null;
function toggleAntiJitter() {
  antiJitter = !antiJitter;
  document.getElementById('ajBtn').textContent = `防抖鎖定: ${antiJitter ? 'ON' : 'OFF'}`;
  if (!antiJitter) { smoothPose = { a: null, b: null }; heldUwb = null; }
}
function getStabilizedUwb(raw) {
  if (raw == null || !Number.isFinite(raw)) return heldUwb;
  if (!antiJitter || heldUwb == null) { heldUwb = raw; return raw; }
  if (Math.abs(raw - heldUwb) > 0.025) heldUwb = raw;
  return heldUwb;
}
function wrap180(d) { let x = ((d + 180) % 360 + 360) % 360 - 180; return x; }
function getRawYaw(role, d) {
  const la = d.leader_a, fb = d.follower_b;
  if (role === 'a') return la ? (la.vis_valid ? (la.vis_yaw_d || 0) : (la.vis_yaw_d || 0)) : (fb ? (fb.peer_yaw_d || 0) : 0);
  if (fb) return fb.vis_valid ? (fb.vis_yaw_d || 0) : (la && la.peer_yaw_d != null ? la.peer_yaw_d : (fb.vis_yaw_d || 0));
  return la ? (la.peer_yaw_d || 0) : 0;
}
function alignYaw() {
  const yA = getRawYaw('a', data), yB = getRawYaw('b', data);
  yawOffsetB = wrap180(yA - yB);
  updateHud();
}
function resetVisYaw() { fetch('/api/vis_reset', { method: 'POST' }); yawOffsetB = 0; }

function resize() {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  W = Math.max(280, wrap.clientWidth); H = Math.max(280, wrap.clientHeight);
  canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr);
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
}
new ResizeObserver(resize).observe(wrap); resize();

function setView(i) { cam = { ...PRESETS[i] }; }
function getRawNed(role, d) {
  const la = d.leader_a, fb = d.follower_b;
  const srcObj = role === 'a' ? la : fb;
  const peerObj = role === 'a' ? fb : la;
  if (srcObj && Array.isArray(srcObj.pos_ned)) return srcObj.pos_ned;
  if (peerObj && Array.isArray(peerObj.peer_pos_ned)) return peerObj.peer_pos_ned;
  return [0, 0, 0];
}
function clearTrails() { trailA = []; trailB = []; }
function resetPos() {
  refNed.a = [...getRawNed('a', data)];
  refNed.b = [...getRawNed('b', data)];
  smoothPose = { a: null, b: null };
  heldUwb = null;
  uwbBaseX = null;
  fetch('/api/pos_reset', { method: 'POST' }).then(() => { trailA = []; trailB = []; });
}

// Fixed right-handed projection: top-down view looks cleanly DOWN from ceiling (+Z toward camera)
function project(x, y, z) {
  const cx = x - ROOM.x * 0.5, cy = y - ROOM.y * 0.5, cz = z - 0.85;
  const cY = Math.cos(cam.yaw), sY = Math.sin(cam.yaw);
  const cP = Math.cos(cam.pitch), sP = Math.sin(cam.pitch);
  const rx = cY * cx - sY * cy;
  const ry = sY * cx + cY * cy;
  const rz = cz;
  const px = rx;
  const py = -(sP * ry + cP * rz);
  const pz = cP * ry - sP * rz + cam.dist;
  const fov = Math.min(W, H) * 1.15;
  const scale = fov / Math.max(1.2, pz);
  return { x: W * 0.5 + px * scale, y: H * 0.52 + py * scale, z: pz };
}

function line3(a, b, color, lw, dash) {
  const p = project(a.x, a.y, a.z), q = project(b.x, b.y, b.z);
  ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = lw;
  if (dash) ctx.setLineDash(dash);
  ctx.beginPath(); ctx.moveTo(p.x, p.y); ctx.lineTo(q.x, q.y); ctx.stroke(); ctx.restore();
}

function circle3(cx, cy, cz, r, color, lw, dash, alpha) {
  ctx.save(); ctx.beginPath();
  for (let i = 0; i <= 40; i++) {
    const th = (i / 40) * Math.PI * 2;
    const p = project(cx + Math.cos(th) * r, cy + Math.sin(th) * r, cz);
    if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
  }
  if (alpha) { ctx.fillStyle = color; ctx.globalAlpha = alpha; ctx.fill(); ctx.globalAlpha = 1; }
  ctx.strokeStyle = color; ctx.lineWidth = lw;
  if (dash) ctx.setLineDash(dash);
  ctx.stroke(); ctx.restore();
}

function bodyToEnu(fb, rb, db, rollDeg, pitchDeg, yawDeg) {
  // Exact aerospace FRD->NED DCM (R = Rz(yaw)*Ry(pitch)*Rx(roll)) converted to room ENU (x=E, y=N, z=-D)
  const r = (rollDeg || 0) * Math.PI / 180;
  const p = (pitchDeg || 0) * Math.PI / 180;
  const y = (yawDeg || 0) * Math.PI / 180;
  const cr = Math.cos(r), sr = Math.sin(r);
  const cp = Math.cos(p), sp = Math.sin(p);
  const cy = Math.cos(y), sy = Math.sin(y);
  const n = (cp * cy) * fb + (sr * sp * cy - cr * sy) * rb + (cr * sp * cy + sr * sy) * db;
  const e = (cp * sy) * fb + (sr * sp * sy + cr * cy) * rb + (cr * sp * sy - sr * cy) * db;
  const d = (-sp) * fb + (sr * cp) * rb + (cr * cp) * db;
  return { x: e, y: n, z: -d };
}

function rotorCircle3(cx, cy, cz, uAxis, vAxis, r, color, lw, alpha) {
  ctx.save(); ctx.beginPath();
  for (let i = 0; i <= 24; i++) {
    const th = (i / 24) * Math.PI * 2;
    const ct = Math.cos(th) * r, st = Math.sin(th) * r;
    const p = project(
      cx + uAxis.x * ct + vAxis.x * st,
      cy + uAxis.y * ct + vAxis.y * st,
      cz + uAxis.z * ct + vAxis.z * st
    );
    if (i === 0) ctx.moveTo(p.x, p.y); else ctx.lineTo(p.x, p.y);
  }
  if (alpha) { ctx.fillStyle = color; ctx.globalAlpha = alpha; ctx.fill(); ctx.globalAlpha = 1; }
  ctx.strokeStyle = color; ctx.lineWidth = lw;
  ctx.stroke(); ctx.restore();
}

function drawDrone(pos, yawDeg, rollDeg, pitchDeg, color, label, lidar) {
  const dp = project(pos.x, pos.y, pos.z);
  line3(pos, { x: pos.x, y: pos.y, z: 0 }, color, 1.2, [3, 3]);
  if (lidar && pos.z > 0.05) {
    const rf = Math.min(0.24, 0.08 + pos.z * 0.08);
    circle3(pos.x, pos.y, 0.005, rf, color, 1.1, null, 0.14);
  } else {
    circle3(pos.x, pos.y, 0.005, 0.11, color, 1.0, null, 0.12);
  }
  const arm = 0.18;
  const fwd = bodyToEnu(1, 0, 0, rollDeg, pitchDeg, yawDeg);
  const rgt = bodyToEnu(0, 1, 0, rollDeg, pitchDeg, yawDeg);
  const at = (f, r) => {
    const v = bodyToEnu(f, r, 0, rollDeg, pitchDeg, yawDeg);
    return { x: pos.x + v.x, y: pos.y + v.y, z: pos.z + v.z };
  };
  const d = arm * Math.SQRT1_2;
  const tips = [at(d, d), at(d, -d), at(-d, -d), at(-d, d)];
  line3(tips[0], tips[2], color, 2.8);
  line3(tips[1], tips[3], color, 2.8);
  tips.forEach((t, idx) => rotorCircle3(t.x, t.y, t.z, fwd, rgt, 0.085, idx < 2 ? '#f8fafc' : color, 1.4, 0.18));
  line3(pos, at(0.30, 0), '#f8fafc', 2.8);
  ctx.save();
  ctx.fillStyle = color; ctx.beginPath(); ctx.arc(dp.x, dp.y, 4.5, 0, Math.PI * 2); ctx.fill();
  ctx.font = '600 12px system-ui, sans-serif'; ctx.fillStyle = '#f8fafc'; ctx.textAlign = 'center';
  ctx.fillText(label, dp.x, dp.y - 16);
  ctx.restore();
}

function isStale(obj) {
  return !obj || (obj._offline === true) || ((obj._age_ms ?? obj.age_ms ?? 0) > 1500);
}
function getLidarH(role, srcObj) {
  if (!srcObj) return null;
  if (role === 'a') {
    if (Number.isFinite(srcObj.rng_m) && srcObj.rng_m > 0.01) return Math.max(0, srcObj.rng_m);
    if (Number.isFinite(srcObj.baro_z_m) && srcObj.baro_z_m > 0.01) return Math.max(0, srcObj.baro_z_m);
    return null;
  }
  if (role === 'b') {
    if (Number.isFinite(srcObj.rng_m) && srcObj.rng_m > 0.01) return Math.max(0, srcObj.rng_m);
    return null;
  }
  return null;
}

function getPose(role, d) {
  // Convert NED [N, E, D] -> shared room ENU with B horizontally offset from A by UWB distance
  const la = d.leader_a, fb = d.follower_b;
  const srcObj = role === 'a' ? la : fb;
  const rawNed = getRawNed(role, d);
  const off = refNed[role] || [0, 0, 0];
  const ned = [rawNed[0] - off[0], rawNed[1] - off[1], rawNed[2] - off[2]];
  let yaw = getRawYaw(role, d);
  if (role === 'b') yaw = wrap180(yaw + yawOffsetB);

  const aRaw = getRawNed('a', d), bRaw = getRawNed('b', d);
  const aLidar = getLidarH('a', la), bLidar = getLidarH('b', fb);
  const zA = (aLidar != null) ? aLidar : Math.max(0.0, -(aRaw[2] - (refNed.a[2] || 0)));
  const zB = (bLidar != null) ? bLidar : Math.max(0.0, -(bRaw[2] - (refNed.b[2] || 0)));

  const uwbRaw = (fb && fb.uwb_filt_m != null) ? fb.uwb_filt_m : ((la && la.uwb_filt_m != null) ? la.uwb_filt_m : null);
  const uwb = getStabilizedUwb(uwbRaw);
  const uwbHoriz = (uwb != null && uwb > 0.02) ? Math.sqrt(Math.max(0, uwb * uwb - (zB - zA) * (zB - zA))) : null;
  const bothDisarmed = !(la && la.armed) && !(fb && fb.armed);
  if (uwbHoriz != null && (uwbBaseX == null || bothDisarmed)) {
    if (uwbBaseX == null) { trailA = []; trailB = []; }
    uwbBaseX = Math.min(ROOM.x - ORIGIN_A.x - 0.35, uwbHoriz);
  }
  const sepX = (uwbBaseX != null) ? uwbBaseX : 1.0;

  let x = (role === 'a') ? (ORIGIN_A.x + ned[1]) : (ORIGIN_A.x + sepX + ned[1]);
  let y = ORIGIN_A.y + ned[0];
  let z = (role === 'a') ? zA : zB;
  const roll = (srcObj && Number.isFinite(srcObj.roll_d)) ? Number(srcObj.roll_d) : 0;
  const pitch = (srcObj && Number.isFinite(srcObj.pitch_d)) ? Number(srcObj.pitch_d) : 0;
  const target = { x: Math.max(0.2, Math.min(ROOM.x - 0.2, x)), y: Math.max(0.2, Math.min(ROOM.y - 0.2, y)), z: Math.max(0, Math.min(2.3, z)), yaw, roll, pitch };
  if (!antiJitter) return target;
  const prev = smoothPose[role];
  if (!prev) {
    smoothPose[role] = { ...target };
    return smoothPose[role];
  }
  const armed = Boolean(srcObj && srcObj.armed);
  const deadM = armed ? 0.025 : 0.04;
  const delta = Math.hypot(target.x - prev.x, target.y - prev.y, target.z - prev.z);
  const dyaw = Math.abs(wrap180(target.yaw - prev.yaw));
  const drp = Math.max(Math.abs(target.roll - (prev.roll || 0)), Math.abs(target.pitch - (prev.pitch || 0)));
  if (delta < deadM && dyaw < 1.5 && drp < 1.0) {
    return prev;
  }
  const alpha = 0.22;
  const aAtt = 0.35;
  smoothPose[role] = {
    x: prev.x + alpha * (target.x - prev.x),
    y: prev.y + alpha * (target.y - prev.y),
    z: prev.z + alpha * (target.z - prev.z),
    yaw: wrap180(prev.yaw + alpha * wrap180(target.yaw - prev.yaw)),
    roll: (prev.roll || 0) + aAtt * (target.roll - (prev.roll || 0)),
    pitch: (prev.pitch || 0) + aAtt * (target.pitch - (prev.pitch || 0))
  };
  return smoothPose[role];
}

function draw() {
  ctx.clearRect(0, 0, W, H);
  for (let g = 0; g <= 10; g++) {
    const v = g * 0.5, c = g % 2 === 0 ? 'rgba(148,163,184,0.28)' : 'rgba(148,163,184,0.12)';
    line3({ x: v, y: 0, z: 0 }, { x: v, y: ROOM.y, z: 0 }, c, g % 2 === 0 ? 1 : 0.7);
    line3({ x: 0, y: v, z: 0 }, { x: ROOM.x, y: v, z: 0 }, c, g % 2 === 0 ? 1 : 0.7);
  }
  const corners = [{x:0,y:0},{x:ROOM.x,y:0},{x:ROOM.x,y:ROOM.y},{x:0,y:ROOM.y}];
  corners.forEach((c, i) => {
    line3({x:c.x,y:c.y,z:0},{x:c.x,y:c.y,z:ROOM.z},'rgba(148,163,184,0.16)',1,[3,4]);
    const n = corners[(i+1)%4];
    line3({x:c.x,y:c.y,z:ROOM.z},{x:n.x,y:n.y,z:ROOM.z},'rgba(148,163,184,0.16)',1,[3,4]);
  });
  line3({x:0,y:0,z:0},{x:0.8,y:0,z:0},'#ef4444',2);
  line3({x:0,y:0,z:0},{x:0,y:0.8,z:0},'#22c55e',2);
  line3({x:0,y:0,z:0},{x:0,y:0,z:0.8},'#38bdf8',2);
  {
    const pE = project(0.92, 0, 0), pN = project(0, 0.92, 0), pU = project(0, 0, 0.92);
    ctx.save(); ctx.font = '600 12px monospace'; ctx.textAlign = 'center';
    ctx.fillStyle = '#ef4444'; ctx.fillText('E (+X)', pE.x, pE.y + 4);
    ctx.fillStyle = '#22c55e'; ctx.fillText('N (+Y)', pN.x, pN.y + 4);
    ctx.fillStyle = '#38bdf8'; ctx.fillText('Up (+Z)', pU.x, pU.y - 4);
    ctx.restore();
  }

  const pA = getPose('a', data), pB = getPose('b', data);
  circle3(pA.x, pA.y, pA.z, 1.0, '#f59e0b', 1.2, [5,4], 0.04);
  circle3(pA.x, pA.y, pA.z, 0.7, '#ef4444', 1.2, [3,3], 0.06);

  const offlineA = isStale(data.leader_a), offlineB = isStale(data.follower_b);
  const uwbRaw = (!offlineA && !offlineB)
    ? ((data.leader_a && data.leader_a.uwb_filt_m != null) ? data.leader_a.uwb_filt_m :
      ((data.follower_b && data.follower_b.uwb_filt_m != null) ? data.follower_b.uwb_filt_m : null))
    : null;
  if (offlineA || offlineB) heldUwb = null;
  const uwb = uwbRaw != null ? getStabilizedUwb(uwbRaw) : null;
  const beamC = uwb != null && uwb < 0.7 ? '#ef4444' : (uwb != null && uwb < 1.0 ? '#f59e0b' : '#34d399');
  if (uwb != null) {
    line3(pA, pB, beamC, 2.2, [6, 3]);
    const mid = project((pA.x+pB.x)/2, (pA.y+pB.y)/2, (pA.z+pB.z)/2);
    ctx.save(); ctx.font = '600 12px monospace'; ctx.textAlign = 'center';
    const txt = `UWB ${uwb.toFixed(3)}m`;
    const tw = ctx.measureText(txt).width + 12;
    ctx.fillStyle = '#0f172a'; ctx.strokeStyle = beamC; ctx.lineWidth = 1.2;
    ctx.beginPath(); ctx.roundRect(mid.x - tw/2, mid.y - 11, tw, 20, 4); ctx.fill(); ctx.stroke();
    ctx.fillStyle = beamC; ctx.fillText(txt, mid.x, mid.y + 3.5); ctx.restore();
  }

  for (let i = 1; i < trailA.length; i++) line3(trailA[i-1], trailA[i], 'rgba(56,189,248,0.82)', 2.2);
  for (let i = 1; i < trailB.length; i++) line3(trailB[i-1], trailB[i], 'rgba(52,211,153,0.82)', 2.2);

  const labelA = ((data.leader_a && data.leader_a.lidar) ? 'A 主機 (LiDAR)' : 'A 主機') + (offlineA && data.leader_a ? ' [失聯]' : '');
  const labelB = 'B 從機 (LiDAR)' + (offlineB && data.follower_b ? ' [失聯]' : '');
  const colA = offlineA && data.leader_a ? '#ef4444' : '#38bdf8';
  const colB = offlineB && data.follower_b ? '#ef4444' : '#34d399';
  if (project(pA.x,pA.y,pA.z).z > project(pB.x,pB.y,pB.z).z) {
    drawDrone(pA, pA.yaw, pA.roll, pA.pitch, colA, labelA, Boolean(data.leader_a && data.leader_a.lidar));
    drawDrone(pB, pB.yaw, pB.roll, pB.pitch, colB, labelB, true);
  } else {
    drawDrone(pB, pB.yaw, pB.roll, pB.pitch, colB, labelB, true);
    drawDrone(pA, pA.yaw, pA.roll, pA.pitch, colA, labelA, Boolean(data.leader_a && data.leader_a.lidar));
  }
  requestAnimationFrame(draw);
}
requestAnimationFrame(draw);

function fmt(v, d=2) { return v == null ? '-' : Number(v).toFixed(d); }
function statusTag(obj) {
  if (!obj) return '無訊號';
  const ageMs = obj._age_ms != null ? obj._age_ms : (obj.age_ms ?? 0);
  if (obj._offline || ageMs > 1500) return `失聯 ${(ageMs/1000).toFixed(1)}s`;
  return obj._port || '-';
}
function updateHud() {
  const la = data.leader_a, fb = data.follower_b;
  const offParts = [];
  if (la && (la._offline || (la._age_ms ?? la.age_ms ?? 0) > 1500)) offParts.push('A失聯');
  if (fb && (fb._offline || (fb._age_ms ?? fb.age_ms ?? 0) > 1500)) offParts.push('B失聯');
  const badge = document.getElementById('connBadge');
  badge.textContent = data.ports.length
    ? (`已連線: ${data.ports.join(', ')}` + (offParts.length ? ` · ${offParts.join(' / ')}` : ''))
    : '等待 ESP32 USB...';
  badge.style.color = offParts.length ? '#f87171' : '#f1f5f9';
  badge.style.borderColor = offParts.length ? '#ef4444' : '#334155';
  if (la) {
    const aPortEl = document.getElementById('aPort');
    const aOff = la._offline || (la._age_ms ?? la.age_ms ?? 0) > 1500;
    aPortEl.textContent = statusTag(la);
    aPortEl.style.color = aOff ? '#f87171' : '#94a3b8';
    const lossA = la._loss_pct != null ? `${fmt(la._loss_pct,1)}%` : '-';
    document.getElementById('aUwb').textContent = `${la.uwb_ok?'OK':'ERR'} ${la.uwb_id} / ${la.ant_delay}`;
    document.getElementById('aDist').textContent = `${fmt(la.uwb_filt_m,3)}m / ${fmt(la.uwb_delta_db,1)}dB`;
    document.getElementById('aCnt').textContent = `${la.uwb_ok_cnt} / ${la.uwb_rej_cnt} / ${la.cam}(Q${la.qual})`;
    document.getElementById('aEsp').textContent = `${la.esp_tx} / ${la.esp_rx} (${lossA})`;
    document.getElementById('aYaw').textContent = `${la.rc_cnt ?? '-'} (${la.rc_age_ms ?? '-'}ms) / ${fmt(getRawYaw('a',data),1)}°`;
    document.getElementById('aAtt').textContent = `R ${fmt(la.roll_d,1)}° / P ${fmt(la.pitch_d,1)}°`;
    const hA = getLidarH('a', la);
    document.getElementById('aPos').textContent = `${(la.pos_ned||[]).map(x=>fmt(x,2)).join(',')} (s${la.pos_src})` + (hA != null ? ` H=${fmt(hA,2)}m` : '');
  }
  if (fb) {
    const yA = getRawYaw('a', data), yBraw = getRawYaw('b', data), yB = wrap180(yBraw + yawOffsetB);
    const dy = wrap180(yB - yA);
    const bPortEl = document.getElementById('bPort');
    const bOff = fb._offline || (fb._age_ms ?? fb.age_ms ?? 0) > 1500;
    bPortEl.textContent = statusTag(fb);
    bPortEl.style.color = bOff ? '#f87171' : '#94a3b8';
    const lossB = fb._loss_pct != null ? `${fmt(fb._loss_pct,1)}%` : '-';
    document.getElementById('bUwb').textContent = `${fb.uwb_ok?'OK':'ERR'} ${fb.uwb_id} / ${fb.ant_delay}`;
    document.getElementById('bDist').textContent = `${fmt(fb.uwb_filt_m,3)}m / ${fmt(fb.horiz_m,3)}m`;
    document.getElementById('bCnt').textContent = `${fb.uwb_ok_cnt} / ${fb.uwb_rej_cnt} / ${fb.cam}(Q${fb.qual})`;
    document.getElementById('bEsp').textContent = `${fb.esp_tx} / ${fb.esp_rx} / ${fb.rc_ovr_tx} (${lossB})`;
    document.getElementById('bYaw').textContent = `${fmt(yB,1)}° / Δ${fmt(dy,1)}° (${fmt(yawOffsetB,1)}°)`;
    document.getElementById('bAtt').textContent = `R ${fmt(fb.roll_d,1)}° / P ${fmt(fb.pitch_d,1)}°`;
    const hB = getLidarH('b', fb);
    document.getElementById('bPos').textContent = `${(fb.pos_ned||[]).map(x=>fmt(x,2)).join(',')} (${fb.guard})` + (hB != null ? ` H=${fmt(hB,2)}m` : '');
    document.getElementById('relayMode').textContent = bOff ? 'B失聯' : (fb.relay_mode ? 'RC轉傳 ON' : 'GUIDED 鏡像');
  }
  const rcA = (la && la.rc8) ? la.rc8 : [0,0,0,0,0,0,0,0];
  const rcB = (fb && Array.isArray(fb.fc_rc8)) ? fb.fc_rc8 : ((fb && fb.rc8) ? fb.rc8 : [0,0,0,0,0,0,0,0]);
  const wrapRc = document.getElementById('rcBars');
  wrapRc.innerHTML = rcA.map((va, idx) => {
    const vb = rcB[idx] || 0;
    const pa = va >= 900 ? Math.max(0, Math.min(100, (va - 1000) / 10)) : 0;
    const pb = vb >= 900 ? Math.max(0, Math.min(100, (vb - 1000) / 10)) : 0;
    return `<div class="rc-row"><span>CH${idx+1}</span><div class="bar-bg"><div class="bar-a" style="width:${pa}%"></div><div class="bar-b" style="width:${pb}%"></div></div><span>${va}/${vb}</span></div>`;
  }).join('');
}

let drag=false, lx=0, ly=0;
canvas.addEventListener('pointerdown', e => { drag=true; lx=e.clientX; ly=e.clientY; canvas.setPointerCapture(e.pointerId); });
canvas.addEventListener('pointermove', e => {
  if (!drag) return;
  cam.yaw -= (e.clientX - lx) * 0.009;
  cam.pitch = Math.max(0.05, Math.min(1.52, cam.pitch + (e.clientY - ly) * 0.008));
  lx = e.clientX; ly = e.clientY;
});
canvas.addEventListener('pointerup', () => drag=false);
canvas.addEventListener('wheel', e => { e.preventDefault(); cam.dist = Math.max(3.5, Math.min(12, cam.dist + e.deltaY * 0.004)); }, { passive: false });
canvas.addEventListener('dblclick', () => setView(0));

let prevSess = { a: { offline: true, espTx: null }, b: { offline: true, espTx: null } };
function checkPowerCycle(role, obj) {
  const nowOff = isStale(obj);
  const seq = (obj && Number.isFinite(obj.esp_tx)) ? Number(obj.esp_tx) : null;
  const prev = prevSess[role];
  const cycled = !nowOff && (prev.offline || (seq != null && prev.espTx != null && seq + 3 < prev.espTx));
  if (cycled) {
    trailA = [];
    trailB = [];
    smoothPose = { a: null, b: null };
    yawOffsetB = 0;
    heldUwb = null;
    uwbBaseX = null;
    refNed[role] = [...getRawNed(role, data)];
    const otherRole = role === 'a' ? 'b' : 'a';
    const otherObj = otherRole === 'a' ? data.leader_a : data.follower_b;
    if (!isStale(otherObj) && !(otherObj && otherObj.armed)) {
      refNed[otherRole] = [...getRawNed(otherRole, data)];
    }
  }
  prevSess[role] = { offline: nowOff, espTx: seq };
}

async function poll() {
  try {
    const r = await fetch('/api/state');
    data = await r.json();
    checkPowerCycle('a', data.leader_a);
    checkPowerCycle('b', data.follower_b);
    const pA = getPose('a', data), pB = getPose('b', data);
    const pushTrail = (arr, pt) => {
      if (!arr.length || Math.hypot(pt.x - arr[arr.length-1].x, pt.y - arr[arr.length-1].y, pt.z - arr[arr.length-1].z) >= 0.015) {
        arr.push(pt);
        if (arr.length > 400) arr.shift();
      }
    };
    if (!isStale(data.leader_a)) pushTrail(trailA, pA);
    if (!isStale(data.follower_b)) pushTrail(trailB, pB);
    updateHud();
  } catch (e) {}
  setTimeout(poll, 160);
}
poll();
</script>
</body>
</html>
"""


class SwarmStore:
    def __init__(self):
        self.lock = threading.Lock()
        self.leader_a = None
        self.follower_b = None
        self.active_ports = {}  # port -> serial.Serial
        self._win = {}  # role -> [(ts, seq, rx)]

    def _calc_loss(self, role, obj, now_ts):
        seq = obj.get("esp_tx")
        rx = obj.get("esp_rx")
        if seq is None or rx is None:
            return None
        hist = self._win.setdefault(role, [])
        if hist and (seq < hist[-1][1] or rx < hist[-1][2]):
            hist.clear()
        if not hist or seq != hist[-1][1] or rx != hist[-1][2]:
            hist.append((now_ts, int(seq), int(rx)))
        cutoff = now_ts - 5.0
        while len(hist) > 2 and hist[0][0] < cutoff:
            hist.pop(0)
        if len(hist) >= 2:
            dseq = hist[-1][1] - hist[0][1]
            drx = hist[-1][2] - hist[0][2]
            if dseq >= 5:
                return max(0.0, min(100.0, (1.0 - drx / dseq) * 100.0))
        return None

    def update(self, port, obj):
        now_ts = time.time()
        obj["_port"] = port
        obj["_rx_ts"] = now_ts
        role = obj.get("role")
        with self.lock:
            if role in ("leader_a", "follower_b"):
                loss = self._calc_loss(role, obj, now_ts)
                if loss is not None:
                    obj["_loss_pct"] = round(loss, 2)
                if role == "leader_a":
                    self.leader_a = obj
                else:
                    self.follower_b = obj

    def _annotate_freshness(self, obj, now_ts):
        if obj is None:
            return None
        out = dict(obj)
        usb_age_ms = max(0, int((now_ts - out.get("_rx_ts", now_ts)) * 1000))
        rf_age_ms = out.get("age_ms")
        eff_age_ms = max(usb_age_ms, int(rf_age_ms)) if rf_age_ms is not None else usb_age_ms
        out["_age_ms"] = eff_age_ms
        out["_offline"] = eff_age_ms > 1500
        return out

    def snapshot(self):
        now_ts = time.time()
        with self.lock:
            return {
                "ports": sorted(self.active_ports.keys()),
                "leader_a": self._annotate_freshness(self.leader_a, now_ts),
                "follower_b": self._annotate_freshness(self.follower_b, now_ts),
            }

    def send_cmd(self, cmd: str):
        with self.lock:
            ports = list(self.active_ports.values())
        data = (cmd.strip() + "\n").encode("ascii")
        for s in ports:
            try:
                s.write(data)
            except Exception:
                pass


STORE = SwarmStore()


def serial_worker(port_name: str):
    s = None
    try:
        s = serial.Serial()
        s.port = port_name
        s.baudrate = 115200
        s.timeout = 0.25
        s.dtr = False
        s.rts = False
        s.open()
        with STORE.lock:
            STORE.active_ports[port_name] = s
        while True:
            raw = s.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if line.startswith("{") and line.endswith("}"):
                try:
                    obj = json.loads(line)
                    if obj.get("type") == "dual_swarm":
                        STORE.update(port_name, obj)
                except Exception:
                    pass
    except Exception:
        pass
    finally:
        with STORE.lock:
            STORE.active_ports.pop(port_name, None)
        if s:
            try:
                s.close()
            except Exception:
                pass


def port_scanner(forced_ports):
    while True:
        if forced_ports:
            candidates = forced_ports
        else:
            candidates = [
                p.device for p in serial.tools.list_ports.comports()
                if "303A:1001" in p.hwid and "BTHENUM" not in p.hwid
            ]
        with STORE.lock:
            running = set(STORE.active_ports.keys())
        for dev in candidates:
            if dev not in running:
                t = threading.Thread(target=serial_worker, args=(dev,), daemon=True)
                t.start()
        time.sleep(1.5)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def do_GET(self):
        if self.path == "/api/state":
            body = json.dumps(STORE.snapshot()).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            body = HTML_PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

    def do_POST(self):
        if self.path == "/api/pos_reset":
            STORE.send_cmd("POS_RESET")
            body = b'{"ok":true}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/api/vis_reset":
            STORE.send_cmd("VIS_RESET")
            body = b'{"ok":true}'
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        else:
            self.send_response(404)
            self.end_headers()


def main():
    ap = argparse.ArgumentParser(description="Dual-Drone 3D Position & RC Relay Viewer")
    ap.add_argument("--http-port", type=int, default=8766)
    ap.add_argument("--ports", type=str, default="", help="Comma-separated COM ports (default: auto-detect 303A:1001)")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    forced = [x.strip() for x in args.ports.split(",") if x.strip()]
    threading.Thread(target=port_scanner, args=(forced,), daemon=True).start()

    srv = ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler)
    url = f"http://127.0.0.1:{args.http_port}/"
    print(f"Dual-Drone 3D Viewer running at {url}")
    if not args.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()


if __name__ == "__main__":
    main()
