#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
三機虛擬剛體 (VRB) 手機精準無線遙控介面與即時遙測伺服器
- 同時支援：
  1. USB 三機直連模式（自動掃描 COM10/COM22/COM14，以 dtr=False, rts=False 開啟，絕不重置 S3）
  2. ESP32-C3 地面無線橋接模式（偵測到 ground_observer_c3 時透過 ESP-NOW Ch1 收發 VrbGroundCmd）
- 安全鐵則：
  - 絕不提供任何解鎖馬達 (ARM) 的端點或按鈕
  - 虛擬搖桿採 dead-man 放手自動歸零煞停 + 450 ms 斷線看門狗自動 HOLD
  - 實體遙控器 CH7 緊急斷電 / CH6 降落永遠擁有最高優先權
"""

import argparse
import asyncio
import json
import math
import socket
import threading
import time
from typing import Dict, List, Optional, Set, Tuple

import serial
import serial.tools.list_ports
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, JSONResponse
from pydantic import BaseModel


# ---------------------------------------------------------------------------
# Protocol / Geometry Constants (must stay aligned with dual_swarm_protocol.h)
# ---------------------------------------------------------------------------
GND_VRB_ENABLE = 1 << 0
GND_UWB_TRIM_EN = 1 << 1
GND_VEL_ACTIVE = 1 << 2
GND_HOLD_ZERO = 1 << 3
GND_LAND_REQ = 1 << 4
GND_SLUNG_LOAD = 1 << 5

NODE_TO_ROLE = {7: "C", 5: "A", 6: "B"}
ROLE_TO_NODE = {"C": 7, "A": 5, "B": 6}
VTX_TO_ROLE = {0: "C", 1: "A", 2: "B"}
ROLE_TO_VTX = {"C": 0, "A": 1, "B": 2}
ROLE_ORDER = ("C", "A", "B")

MODE_NAMES = {
    0: "STABILIZE",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    9: "LAND",
    16: "POSHOLD",
    21: "FLOWHOLD",
}


def clampf(x: float, lo: float, hi: float) -> float:
    if not math.isfinite(x):
        return lo
    return max(lo, min(hi, x))


def detect_lan_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


def safe_float(val, default=None) -> Optional[float]:
    if val is None:
        return default
    try:
        f = float(val)
        return f if math.isfinite(f) else default
    except (TypeError, ValueError):
        return default


def reconstruct_triangle(
    ab: Optional[float], ac: Optional[float], bc: Optional[float]
) -> Dict:
    """
    Top-down geometry (all noses +N, centroid at (0,0)):
      C = front apex (+N), A = right-rear (+E, -N), B = left-rear (-E, -N)
    Using pure law of cosines from scalar UWB edges AB, AC, BC.
    """
    out = {
        "ab": round(ab, 3) if ab is not None else None,
        "ac": round(ac, 3) if ac is not None else None,
        "bc": round(bc, 3) if bc is not None else None,
        "tri_ok": False,
        "ang_a_d": None,
        "ang_b_d": None,
        "ang_c_d": None,
        "max_err_m": None,
        "vertices": None,
    }
    if ab is None or ac is None or bc is None:
        return out
    if ab <= 0.15 or ac <= 0.15 or bc <= 0.15:
        return out
    if not (ab + ac > bc + 0.05 and ab + bc > ac + 0.05 and ac + bc > ab + 0.05):
        return out

    cos_a = clampf((ab * ab + ac * ac - bc * bc) / (2.0 * ab * ac), -1.0, 1.0)
    cos_b = clampf((ab * ab + bc * bc - ac * ac) / (2.0 * ab * bc), -1.0, 1.0)
    cos_c = clampf((ac * ac + bc * bc - ab * ab) / (2.0 * ac * bc), -1.0, 1.0)

    ang_a = math.degrees(math.acos(cos_a))
    ang_b = math.degrees(math.acos(cos_b))
    ang_c = math.degrees(math.acos(cos_c))

    # Build local coordinates with B-A horizontal along +E (A right-rear, B left-rear, C front apex)
    b_n, b_e = 0.0, -ab * 0.5
    a_n, a_e = 0.0, ab * 0.5
    # From B toward C: angle B forward (+N) from B->A (+E)
    c_e = b_e + bc * cos_b
    sin_b = math.sqrt(max(0.0, 1.0 - cos_b * cos_b))
    c_n = b_n + bc * sin_b

    # Shift centroid to (0, 0)
    cn = (a_n + b_n + c_n) / 3.0
    ce = (a_e + b_e + c_e) / 3.0
    out["tri_ok"] = True
    out["ang_a_d"] = round(ang_a, 1)
    out["ang_b_d"] = round(ang_b, 1)
    out["ang_c_d"] = round(ang_c, 1)
    out["vertices"] = {
        "C": [round(c_n - cn, 3), round(c_e - ce, 3)],
        "A": [round(a_n - cn, 3), round(a_e - ce, 3)],
        "B": [round(b_n - cn, 3), round(b_e - ce, 3)],
    }
    return out


# ---------------------------------------------------------------------------
# Hardware Serial Bridge & Safety Watchdog Manager
# ---------------------------------------------------------------------------
class PortConn:
    def __init__(self, port: str, ser: serial.Serial):
        self.port = port
        self.ser = ser
        self.write_lock = threading.Lock()
        self.rx_buf = bytearray()
        self.kind: str = "unknown"  # "s3" | "ground_c3" | "unknown"
        self.role: Optional[str] = None
        self.last_rx_ts: float = time.time()
        self.last_poll_ts: float = 0.0
        self.poll_step: int = 0
        self.alive: bool = True

    def send_line(self, line: str) -> bool:
        if not self.alive:
            return False
        data = (line.strip() + "\n").encode("ascii", errors="ignore")
        try:
            with self.write_lock:
                self.ser.write(data)
            return True
        except Exception:
            self.alive = False
            return False


class SwarmManager:
    def __init__(self, port: int):
        self.http_port = port
        self.lan_ip = detect_lan_ip()
        self.lan_url = f"http://{self.lan_ip}:{self.http_port}"
        self.local_url = f"http://127.0.0.1:{self.http_port}"
        self.lock = threading.Lock()
        self.running = True

        self.conns: Dict[str, PortConn] = {}
        self.role_port: Dict[str, str] = {}
        self.ground_c3_port: Optional[str] = None
        self.ground_c3_info: Dict = {}
        self.ground_c3_last_ts: float = 0.0

        self.drones: Dict[str, Dict] = {
            r: {
                "role": r,
                "node": ROLE_TO_NODE[r],
                "vtx": ROLE_TO_VTX[r],
                "port": None,
                "online": False,
                "last_ts": 0.0,
                "cam": "unknown",
                "cam_pid": None,
                "qual": 0,
                "rng_m": None,
                "baro_z_m": None,
                "temp_c": None,
                "focal": None,
                "uwb_ok": False,
                "uwb_valid": False,
                "uwb_filt_m": None,
                "uwb_ok_cnt": 0,
                "uwb_rej_cnt": 0,
                "uwb_tri": None,
                "esp_ok": False,
                "esp_tx": 0,
                "esp_rx": 0,
                "peer_age_ms": None,
                "armed": False,
                "fc_sys": 0,
                "fc_mode": None,
                "fc_mode_name": "--",
                "prearm": None,
                "arm_mask": None,
                "rc_ovr_tx": 0,
                "rc_cnt": 0,
                "rc_age_ms": None,
                "rc8": [],
                "swarm_en": None,
                "relay_mode": None,
                "vrb_en": None,
                "uwb_trim": None,
                "vrb_tx": 0,
                "L_t": None,
                "omega": None,
                "z_t": None,
                "theta_d": None,
                "load_kg": None,
                "tether_m": None,
                "out_v": None,
                "roll_d": None,
                "pitch_d": None,
                "vis_yaw_d": None,
                "vis_valid": None,
                "source": "none",
            }
            for r in ROLE_ORDER
        }

        # Command state (dead-man safe defaults: pure optical flow hold!)
        self.cmd = {
            "mode": "flow_only",  # "flow_only" | "loiter_uwb" | "vrb"
            "vn": 0.0,
            "ve": 0.0,
            "omega": 0.0,
            "target_L": 1.00,
            "target_z": 1.00,
            "slung_en": False,
            "payload_kg": 0.0,
            "tether_m": 0.80,
            "drone_mass_kg": 1.20,
            "speed_cap": 0.50,
            "last_joy_ts": 0.0,
            "last_land_ts": 0.0,
            "land_active": False,
            "ws_clients": 0,
            "tx_seq": 0,
            "last_tx_note": "待命",
            "watchdog_trips": 0,
        }
        self._gnd_last_tx_ts = 0.0
        self._usb_vel_last_tx_ts = 0.0
        self._last_scan_ts = 0.0
        self._threads: List[threading.Thread] = []

    def start(self):
        t_io = threading.Thread(target=self._io_loop, name="swarm-io", daemon=True)
        t_wd = threading.Thread(target=self._watchdog_loop, name="swarm-wd", daemon=True)
        self._threads = [t_io, t_wd]
        t_io.start()
        t_wd.start()

    def stop(self):
        self.running = False
        self.hold_zero("shutdown")
        with self.lock:
            for conn in list(self.conns.values()):
                try:
                    conn.ser.close()
                except Exception:
                    pass
            self.conns.clear()

    def _list_candidate_ports(self) -> List[str]:
        ports = []
        for p in serial.tools.list_ports.comports():
            desc = (p.description or "").lower()
            hwid = (p.hwid or "").lower()
            if "ardupilot" in desc or "bluetooth" in desc or "藍牙" in desc:
                continue
            if "usb" in desc or "cp210" in desc or "ch340" in desc or "jtag" in desc or "303a" in hwid or "10c4" in hwid:
                ports.append(p.device)
        return sorted(ports)

    def _open_passive(self, dev: str) -> Optional[PortConn]:
        try:
            ser = serial.Serial()
            ser.port = dev
            ser.baudrate = 115200
            ser.timeout = 0.05
            ser.write_timeout = 0.25
            ser.dtr = False
            ser.rts = False
            ser.open()
            try:
                ser.dtr = False
                ser.rts = False
            except Exception:
                pass
            conn = PortConn(dev, ser)
            conn.send_line("STATUS")
            return conn
        except Exception:
            return None

    def _scan_ports(self):
        candidates = set(self._list_candidate_ports())
        with self.lock:
            dead = [p for p, c in self.conns.items() if not c.alive or p not in candidates]
            for p in dead:
                c = self.conns.pop(p)
                try:
                    c.ser.close()
                except Exception:
                    pass
                if self.ground_c3_port == p:
                    self.ground_c3_port = None
                for r, rp in list(self.role_port.items()):
                    if rp == p:
                        del self.role_port[r]
                        if self.drones[r]["port"] == p:
                            self.drones[r]["port"] = None
            existing = set(self.conns.keys())

        for dev in sorted(candidates - existing):
            conn = self._open_passive(dev)
            if conn:
                with self.lock:
                    self.conns[dev] = conn

    def _handle_json_line(self, conn: PortConn, raw_line: str):
        s = raw_line.strip()
        if not s.startswith("{") or not s.endswith("}"):
            return
        try:
            msg = json.loads(s)
        except Exception:
            return
        mtype = msg.get("type")
        now = time.time()
        conn.last_rx_ts = now

        with self.lock:
            if mtype == "ground_observer":
                conn.kind = "ground_c3"
                self.ground_c3_port = conn.port
                self.ground_c3_last_ts = now
                self.ground_c3_info = msg
                return

            if mtype == "vrb_gnd_peers":
                conn.kind = "ground_c3"
                self.ground_c3_port = conn.port
                self.ground_c3_last_ts = now
                for node in msg.get("nodes", []):
                    vtx = node.get("vtx")
                    role = VTX_TO_ROLE.get(vtx)
                    age_ms = node.get("age_ms", 999999)
                    if not role or age_ms > 2000:
                        continue
                    d = self.drones[role]
                    # Only fill from Ground C3 if no direct fresh USB connection for this role
                    if d["source"] == "usb" and (now - d["last_ts"] < 1.5):
                        continue
                    flags = int(node.get("flags", 0))
                    cam_pid = int(node.get("cam_pid", 0))
                    d["source"] = "espnow_c3"
                    d["online"] = True
                    d["last_ts"] = now
                    d["armed"] = bool(flags & 0x01)
                    d["fc_mode"] = 4 if (flags & 0x02) else d["fc_mode"]
                    d["fc_mode_name"] = MODE_NAMES.get(d["fc_mode"], "--") if d["fc_mode"] is not None else "--"
                    d["uwb_ok"] = bool(flags & 0x10)
                    d["prearm"] = bool(flags & 0x80)
                    d["qual"] = int(node.get("qual", 0))
                    d["rng_m"] = safe_float(node.get("z_m"))
                    d["cam_pid"] = f"0x{cam_pid:02X}00" if cam_pid else "0x0000"
                    d["cam"] = "running" if cam_pid else "cam_init_fail"
                    dab = safe_float(node.get("d_ab"))
                    dac = safe_float(node.get("d_ac"))
                    dbc = safe_float(node.get("d_bc"))
                    if any(x is not None for x in (dab, dac, dbc)):
                        d["uwb_tri"] = {
                            "ab_raw": dab, "ac_raw": dac, "bc_raw": dbc,
                            "ab_filt": dab, "ac_filt": dac, "bc_filt": dbc,
                            "tri_ok": (dab is not None and dac is not None and dbc is not None),
                        }
                return

            if mtype == "dual_swarm":
                node = msg.get("uwb_node")
                role = NODE_TO_ROLE.get(node)
                if not role:
                    return
                is_gnd = bool(msg.get("ground_c3", False))
                if not is_gnd:
                    conn.kind = "s3"
                    conn.role = role
                    self.role_port[role] = conn.port
                d = self.drones[role]
                if is_gnd and d["source"] == "usb" and (now - d["last_ts"] < 1.5):
                    return
                d["port"] = conn.port if not is_gnd else f"C3:{conn.port}"
                d["source"] = "espnow_c3" if is_gnd else "usb"
                d["online"] = True
                d["last_ts"] = now
                cam_in = msg.get("cam")
                if cam_in and cam_in != "unknown":
                    d["cam"] = cam_in
                d["qual"] = int(msg.get("qual", 0))
                d["rng_m"] = safe_float(msg.get("rng_m"))
                d["baro_z_m"] = safe_float(msg.get("baro_z_m"))
                d["temp_c"] = safe_float(msg.get("temp_c"), d["temp_c"])
                d["uwb_ok"] = bool(msg.get("uwb_ok", False))
                d["uwb_valid"] = bool(msg.get("uwb_valid", False))
                d["uwb_filt_m"] = safe_float(msg.get("uwb_filt_m"))
                if is_gnd and d["uwb_filt_m"] is not None:
                    ut = d.get("uwb_tri") or {"tri_ok": False}
                    if role == "A":
                        ut["ab_filt"] = d["uwb_filt_m"]
                    elif role == "B":
                        ut["ab_filt"] = d["uwb_filt_m"]
                    elif role == "C":
                        ut["ac_filt"] = d["uwb_filt_m"]
                    d["uwb_tri"] = ut
                d["uwb_ok_cnt"] = int(msg.get("uwb_ok_cnt", 0))
                d["uwb_rej_cnt"] = int(msg.get("uwb_rej_cnt", 0))
                d["esp_ok"] = bool(msg.get("esp_ok", False))
                d["esp_tx"] = int(msg.get("esp_tx", 0))
                d["esp_rx"] = int(msg.get("esp_rx", 0))
                d["peer_age_ms"] = int(msg.get("peer_age_ms", 999999))
                d["armed"] = bool(msg.get("armed", False))
                d["fc_sys"] = int(msg.get("fc_sys", 0))
                fc_mode = int(msg.get("fc_mode", 0))
                d["fc_mode"] = fc_mode
                d["fc_mode_name"] = MODE_NAMES.get(fc_mode, f"M{fc_mode}")
                d["rc_ovr_tx"] = int(msg.get("rc_ovr_tx", 0))
                d["rc_cnt"] = int(msg.get("rc_cnt", 0))
                d["rc_age_ms"] = int(msg.get("rc_age_ms", 999999))
                d["rc8"] = msg.get("rc8", [])
                d["swarm_en"] = bool(msg.get("swarm_en", False))
                d["relay_mode"] = bool(msg.get("relay_mode", False))
                d["roll_d"] = safe_float(msg.get("roll_d"))
                d["pitch_d"] = safe_float(msg.get("pitch_d"))
                d["vis_yaw_d"] = safe_float(msg.get("vis_yaw_d"))
                d["vis_valid"] = bool(msg.get("vis_valid", False))
                return

            if mtype == "uwb_tri":
                role = NODE_TO_ROLE.get(msg.get("node"))
                if role:
                    self.drones[role]["uwb_tri"] = msg
                return

            if mtype == "vrb_status":
                role = NODE_TO_ROLE.get(msg.get("node"))
                if role:
                    d = self.drones[role]
                    d["vrb_en"] = bool(msg.get("vrb_en", False))
                    if "uwb_trim" in msg:
                        d["uwb_trim"] = bool(msg.get("uwb_trim", False))
                    d["cam_pid"] = msg.get("cam_pid")
                    d["focal"] = safe_float(msg.get("focal"))
                    d["L_t"] = safe_float(msg.get("L_t"))
                    d["omega"] = safe_float(msg.get("omega"))
                    d["z_t"] = safe_float(msg.get("z_t"))
                    d["load_kg"] = safe_float(msg.get("load_kg"))
                    d["tether_m"] = safe_float(msg.get("tether_m"))
                    d["theta_d"] = safe_float(msg.get("theta_d"))
                    d["arm_mask"] = msg.get("arm_mask")
                    d["prearm"] = bool(msg.get("prearm", False))
                    d["out_v"] = msg.get("out_v")
                    d["vrb_tx"] = int(msg.get("vrb_tx", 0))
                return

    def _io_loop(self):
        while self.running:
            now = time.time()
            if now - self._last_scan_ts >= 2.5:
                self._last_scan_ts = now
                self._scan_ports()

            with self.lock:
                conns = list(self.conns.values())

            for conn in conns:
                if not conn.alive:
                    continue
                try:
                    waiting = conn.ser.in_waiting
                    chunk = conn.ser.read(waiting if waiting > 0 else 1)
                except Exception:
                    conn.alive = False
                    continue
                if chunk:
                    conn.rx_buf.extend(chunk)
                    if len(conn.rx_buf) > 16384:
                        conn.rx_buf = conn.rx_buf[-8192:]
                    while b"\n" in conn.rx_buf:
                        idx = conn.rx_buf.index(b"\n")
                        line = conn.rx_buf[:idx].decode("utf-8", errors="ignore")
                        del conn.rx_buf[: idx + 1]
                        if line:
                            self._handle_json_line(conn, line)

                # Poll UWB_TRI & VRB_STATUS staggered at ~2.5 Hz per USB S3
                if conn.kind == "s3" and (now - conn.last_poll_ts >= 0.40):
                    conn.last_poll_ts = now
                    cmd_str = "UWB_TRI" if (conn.poll_step % 2 == 0) else "VRB_STATUS"
                    conn.poll_step += 1
                    conn.send_line(cmd_str)
                elif conn.kind == "unknown" and (now - conn.last_poll_ts >= 1.20):
                    conn.last_poll_ts = now
                    conn.send_line("STATUS")

            # Mark stale drones offline
            with self.lock:
                for d in self.drones.values():
                    if d["online"] and (now - d["last_ts"] > 2.5):
                        d["online"] = False

            time.sleep(0.015)

    def _build_gnd_flags(self, force_hold: bool = False, force_land: bool = False) -> int:
        f = 0
        if self.cmd["mode"] == "vrb":
            f |= GND_VRB_ENABLE
        if self.cmd["mode"] == "loiter_uwb":
            f |= GND_UWB_TRIM_EN
        if self.cmd["slung_en"] and self.cmd["payload_kg"] > 0.01:
            f |= GND_SLUNG_LOAD
        if force_hold:
            f |= GND_HOLD_ZERO
        elif abs(self.cmd["vn"]) > 0.005 or abs(self.cmd["ve"]) > 0.005:
            f |= GND_VEL_ACTIVE
        if force_land or self.cmd["land_active"]:
            f |= GND_LAND_REQ
        return f

    def _send_gnd_vrb(self, force_hold: bool = False, force_land: bool = False) -> bool:
        with self.lock:
            p = self.ground_c3_port
            conn = self.conns.get(p) if p else None
            if not conn or not conn.alive:
                return False
            flags = self._build_gnd_flags(force_hold=force_hold, force_land=force_land)
            vn = 0.0 if force_hold else self.cmd["vn"]
            ve = 0.0 if force_hold else self.cmd["ve"]
            om = 0.0 if force_hold else self.cmd["omega"]
            L = self.cmd["target_L"]
            z = self.cmd["target_z"]
            p_kg = self.cmd["payload_kg"] if self.cmd["slung_en"] else 0.0
            t_m = self.cmd["tether_m"]
            d_kg = self.cmd["drone_mass_kg"]
            self.cmd["tx_seq"] += 1
        line = f"GND_VRB {flags} {vn:.3f} {ve:.3f} {om:.3f} {L:.2f} {z:.2f} {p_kg:.2f} {t_m:.2f} {d_kg:.2f}"
        return conn.send_line(line)

    def _broadcast_usb(self, line: str) -> int:
        sent = 0
        with self.lock:
            targets = [c for c in self.conns.values() if c.kind == "s3" and c.alive]
        for c in targets:
            if c.send_line(line):
                sent += 1
        return sent

    def _send_leader_usb(self, line: str) -> bool:
        with self.lock:
            p = self.role_port.get("A")
            conn = self.conns.get(p) if p else None
        return conn.send_line(line) if conn else False

    def _watchdog_loop(self):
        while self.running:
            now = time.time()
            need_hold = False
            send_gnd = False
            send_usb_vel = False

            with self.lock:
                vel_nonzero = (abs(self.cmd["vn"]) > 0.005 or abs(self.cmd["ve"]) > 0.005)
                joy_stale = vel_nonzero and (now - self.cmd["last_joy_ts"] > 0.45)
                no_ws = vel_nonzero and (self.cmd["ws_clients"] <= 0)
                if joy_stale or no_ws:
                    self.cmd["vn"] = 0.0
                    self.cmd["ve"] = 0.0
                    self.cmd["watchdog_trips"] += 1
                    self.cmd["last_tx_note"] = "看門狗自動煞停"
                    need_hold = True

                if self.cmd["land_active"] and (now - self.cmd["last_land_ts"] > 2.0):
                    self.cmd["land_active"] = False

                has_gnd = self.ground_c3_port is not None and (now - self.ground_c3_last_ts < 2.5)
                if has_gnd:
                    if (
                        self.cmd["mode"] == "vrb"
                        or self.cmd["land_active"]
                        or abs(self.cmd["vn"]) > 0.005
                        or abs(self.cmd["ve"]) > 0.005
                        or (now - self._gnd_last_tx_ts >= 0.25)
                    ):
                        if now - self._gnd_last_tx_ts >= 0.05:
                            self._gnd_last_tx_ts = now
                            send_gnd = True
                elif self.cmd["mode"] == "vrb" and (abs(self.cmd["vn"]) > 0.005 or abs(self.cmd["ve"]) > 0.005):
                    if now - self._usb_vel_last_tx_ts >= 0.10:
                        self._usb_vel_last_tx_ts = now
                        send_usb_vel = True

            if need_hold:
                self._send_gnd_vrb(force_hold=True)
                self._send_leader_usb("VRB_HOLD")
            elif send_gnd:
                self._send_gnd_vrb()
            elif send_usb_vel:
                with self.lock:
                    vn, ve = self.cmd["vn"], self.cmd["ve"]
                self._send_leader_usb(f"VRB_VEL {vn:.2f} {ve:.2f}")

            time.sleep(0.05)

    # ---- Public Control Actions (NO MOTOR ARMING ALLOWED!) ----
    def hold_zero(self, reason: str = "手動急停歸零") -> Dict:
        with self.lock:
            self.cmd["vn"] = 0.0
            self.cmd["ve"] = 0.0
            self.cmd["omega"] = 0.0
            self.cmd["last_joy_ts"] = time.time()
            self.cmd["tx_seq"] += 1
            self.cmd["last_tx_note"] = reason
        gnd_ok = self._send_gnd_vrb(force_hold=True)
        usb_cnt = self._broadcast_usb("VRB_HOLD")
        return {"ok": True, "action": "hold", "gnd_ok": gnd_ok, "usb_cnt": usb_cnt}

    def land_all(self) -> Dict:
        with self.lock:
            self.cmd["vn"] = 0.0
            self.cmd["ve"] = 0.0
            self.cmd["omega"] = 0.0
            self.cmd["land_active"] = True
            self.cmd["last_land_ts"] = time.time()
            self.cmd["tx_seq"] += 1
            self.cmd["last_tx_note"] = "已下發全隊迫降 LAND"
        gnd_ok = self._send_gnd_vrb(force_hold=True, force_land=True)
        usb_cnt = self._broadcast_usb("VRB_LAND")
        return {"ok": True, "action": "land", "gnd_ok": gnd_ok, "usb_cnt": usb_cnt}

    def set_joystick(self, vn: float, ve: float) -> Dict:
        with self.lock:
            cap = clampf(self.cmd["speed_cap"], 0.15, 0.90)
            mag = math.hypot(vn, ve)
            if mag > 1.0:
                vn /= mag
                ve /= mag
            self.cmd["vn"] = round(clampf(vn * cap, -cap, cap), 3)
            self.cmd["ve"] = round(clampf(ve * cap, -cap, cap), 3)
            self.cmd["last_joy_ts"] = time.time()
            vn_out, ve_out = self.cmd["vn"], self.cmd["ve"]
            mode = self.cmd["mode"]
        if mode == "vrb":
            if not self._send_gnd_vrb():
                self._send_leader_usb(f"VRB_VEL {vn_out:.2f} {ve_out:.2f}")
        return {"ok": True, "action": "joy", "vn": vn_out, "ve": ve_out}

    def set_params(self, data: Dict) -> Dict:
        lines_usb_all: List[str] = []
        lines_usb_leader: List[str] = []
        with self.lock:
            if "speed_cap" in data:
                self.cmd["speed_cap"] = round(clampf(float(data["speed_cap"]), 0.20, 0.85), 2)
            if "omega" in data:
                self.cmd["omega"] = round(clampf(float(data["omega"]), -0.40, 0.40), 2)
                lines_usb_leader.append(f"VRB_OMEGA {self.cmd['omega']:.2f}")
            if "target_L" in data:
                self.cmd["target_L"] = round(clampf(float(data["target_L"]), 0.95, 1.80), 2)
                lines_usb_all.append(f"VRB_L {self.cmd['target_L']:.2f}")
            if "target_z" in data:
                self.cmd["target_z"] = round(clampf(float(data["target_z"]), 0.50, 1.80), 2)
                lines_usb_all.append(f"VRB_Z {self.cmd['target_z']:.2f}")
            if any(k in data for k in ("slung_en", "payload_kg", "tether_m", "drone_mass_kg")):
                if "slung_en" in data:
                    self.cmd["slung_en"] = bool(data["slung_en"])
                if "payload_kg" in data:
                    self.cmd["payload_kg"] = round(clampf(float(data["payload_kg"]), 0.0, 2.0), 2)
                if "tether_m" in data:
                    self.cmd["tether_m"] = round(clampf(float(data["tether_m"]), 0.30, 2.50), 2)
                if "drone_mass_kg" in data:
                    self.cmd["drone_mass_kg"] = round(clampf(float(data["drone_mass_kg"]), 0.50, 3.00), 2)
                pkg = self.cmd["payload_kg"] if self.cmd["slung_en"] else 0.0
                lines_usb_all.append(
                    f"VRB_LOAD {pkg:.2f} {self.cmd['tether_m']:.2f} {self.cmd['drone_mass_kg']:.2f}"
                )
            self.cmd["tx_seq"] += 1
            self.cmd["last_tx_note"] = "參數已更新"

        gnd_ok = self._send_gnd_vrb()
        for ln in lines_usb_all:
            self._broadcast_usb(ln)
        for ln in lines_usb_leader:
            self._send_leader_usb(ln)
        return {"ok": True, "action": "set_params", "gnd_ok": gnd_ok}

    def set_mode(self, mode: str) -> Dict:
        if mode not in ("flow_only", "loiter_uwb", "vrb"):
            return {"ok": False, "reason": "invalid_mode"}
        with self.lock:
            self.cmd["mode"] = mode
            self.cmd["vn"] = 0.0
            self.cmd["ve"] = 0.0
            if mode != "vrb":
                self.cmd["omega"] = 0.0
            self.cmd["tx_seq"] += 1
            labels = {
                "flow_only": "純光流定點 (UWB 僅監測)",
                "loiter_uwb": "LOITER + UWB 鎖三角",
                "vrb": "VRB 虛擬剛體",
            }
            self.cmd["last_tx_note"] = f"模式: {labels[mode]}"

        gnd_ok = self._send_gnd_vrb(force_hold=True)
        if mode == "flow_only":
            self._broadcast_usb("VRB_EN 0")
            self._broadcast_usb("UWB_TRIM 0")
            self._broadcast_usb("VRB_HOLD")
        elif mode == "loiter_uwb":
            self._broadcast_usb("VRB_EN 0")
            self._broadcast_usb("UWB_TRIM 1")
            self._broadcast_usb("VRB_HOLD")
        elif mode == "vrb":
            self._broadcast_usb("UWB_TRIM 0")
            self._broadcast_usb("VRB_EN 1")
        return {"ok": True, "action": "set_mode", "mode": mode, "gnd_ok": gnd_ok}

    def reset_cmd(self, kind: str) -> Dict:
        if kind == "pos_reset":
            cnt = self._broadcast_usb("POS_RESET")
            note = "DR 座標歸零"
        elif kind == "vis_reset":
            cnt = self._broadcast_usb("VIS_RESET")
            note = "視覺航向重設"
        else:
            return {"ok": False, "reason": "bad_reset"}
        with self.lock:
            self.cmd["last_tx_note"] = note
        return {"ok": True, "action": kind, "usb_cnt": cnt}

    def set_ws_clients(self, delta: int):
        with self.lock:
            self.cmd["ws_clients"] = max(0, self.cmd["ws_clients"] + delta)

    def _compute_best_edges(self) -> Tuple[Optional[float], Optional[float], Optional[float]]:
        def pick(key_raw: str, key_filt: str, sources: List[str]) -> Optional[float]:
            vals = []
            for r in sources:
                t = self.drones[r].get("uwb_tri")
                if not t:
                    continue
                v = safe_float(t.get(key_filt))
                if v is None:
                    v = safe_float(t.get(key_raw))
                if v is not None and v > 0.10:
                    vals.append(v)
            if not vals:
                return None
            return sum(vals) / len(vals)

        ab = pick("ab_raw", "ab_filt", ["A", "B", "C"])
        ac = pick("ac_raw", "ac_filt", ["A", "C", "B"])
        bc = pick("bc_raw", "bc_filt", ["B", "C", "A"])
        return ab, ac, bc

    def get_snapshot(self) -> Dict:
        now = time.time()
        with self.lock:
            has_gnd = self.ground_c3_port is not None and (now - self.ground_c3_last_ts < 2.5)
            online_usb = sum(
                1 for r in ROLE_ORDER if self.drones[r]["online"] and self.drones[r]["source"] == "usb"
            )
            online_any = sum(1 for r in ROLE_ORDER if self.drones[r]["online"])

            if has_gnd and online_usb == 0:
                transport = "ground_c3_espnow"
                transport_label = f"C3 無線橋接 ({self.ground_c3_port})"
            elif has_gnd and online_usb > 0:
                transport = "hybrid"
                transport_label = f"USB×{online_usb} + C3 無線橋接"
            elif online_usb > 0:
                transport = "usb_direct"
                transport_label = f"USB 直連 ({online_usb}/3)"
            else:
                transport = "disconnected"
                transport_label = "未偵測到裝置"

            ab, ac, bc = self._compute_best_edges()
            tri = reconstruct_triangle(ab, ac, bc)

            # Decode Arming Check 2x2 panel (prefer C's arm_mask, fallback to live drone flags)
            arm_panel = {}
            c_mask_str = self.drones["C"].get("arm_mask")
            parsed_mask = None
            if isinstance(c_mask_str, str) and c_mask_str.startswith("0x"):
                try:
                    parsed_mask = int(c_mask_str, 16)
                except ValueError:
                    parsed_mask = None
            for r in ROLE_ORDER:
                d = self.drones[r]
                vtx = ROLE_TO_VTX[r]
                if parsed_mask is not None and self.drones["C"]["online"]:
                    nib = (parsed_mask >> (vtx * 4)) & 0xF
                    arm_panel[r] = {
                        "online": bool(nib & 1),
                        "s3_ok": bool(nib & 2),
                        "prearm": bool(nib & 4),
                        "armed": bool(nib & 8),
                    }
                else:
                    s3_ok = bool(d["online"] and d["cam"] == "running" and d["uwb_ok"])
                    arm_panel[r] = {
                        "online": bool(d["online"]),
                        "s3_ok": s3_ok,
                        "prearm": bool(d["prearm"]),
                        "armed": bool(d["armed"]),
                    }

            # Honest live safety alerts
            alerts: List[Dict] = []
            for r in ROLE_ORDER:
                d = self.drones[r]
                if not d["online"]:
                    alerts.append({"level": "warn", "msg": f"{r} 機離線（未收到遙測）"})
                    continue
                if d["cam"] != "running":
                    alerts.append({
                        "level": "crit",
                        "msg": f"{r} 機鏡頭異常 ({d['cam']}) — 無光流與水平定位，禁止起飛",
                    })
                if d["focal"] is not None and d["cam_pid"] == "0x3660" and d["focal"] < 130.0:
                    alerts.append({
                        "level": "warn",
                        "msg": f"{r} 機 OV3660 焦距仍為 {d['focal']:.0f} px（C 機實測需 180 px，試飛 LOITER 前請確認鏡頭是否同款）",
                    })
                if d["temp_c"] is not None and d["temp_c"] >= 75.0:
                    alerts.append({
                        "level": "crit" if d["temp_c"] >= 85.0 else "warn",
                        "msg": f"{r} 機 S3 晶片溫度偏高 ({d['temp_c']:.1f}°C)",
                    })
            if online_any >= 2 and not tri["tri_ok"]:
                alerts.append({"level": "warn", "msg": "UWB 三角形邊長不足或違反不等式"})

            # Slung-load rope angle sweet spot (25..35 deg)
            theta_d = None
            t_len = self.cmd["tether_m"]
            r_circ = self.cmd["target_L"] / math.sqrt(3.0)
            if t_len > r_circ + 0.01:
                theta_d = round(math.degrees(math.asin(clampf(r_circ / t_len, 0.0, 1.0))), 1)

            # Copy drones cleanly without raw huge nested arrays
            drones_out = {}
            for r in ROLE_ORDER:
                d = self.drones[r]
                drones_out[r] = {
                    k: v
                    for k, v in d.items()
                    if k != "last_ts"
                }
                drones_out[r]["age_s"] = round(now - d["last_ts"], 2) if d["last_ts"] else None

            return {
                "ts": round(now, 3),
                "lan_url": self.lan_url,
                "local_url": self.local_url,
                "transport": transport,
                "transport_label": transport_label,
                "online_cnt": online_any,
                "ground_c3": {
                    "connected": has_gnd,
                    "port": self.ground_c3_port,
                    "rssi_a": self.ground_c3_info.get("a_rssi"),
                    "rssi_b": self.ground_c3_info.get("b_rssi"),
                    "temp_c": self.ground_c3_info.get("temp_c"),
                    "mgmt_rx": self.ground_c3_info.get("mgmt_rx"),
                    "espnow_rx": self.ground_c3_info.get("espnow_rx"),
                    "a_rx": self.ground_c3_info.get("a_rx"),
                    "b_rx": self.ground_c3_info.get("b_rx"),
                    "vrb_rx": self.ground_c3_info.get("vrb_rx"),
                },
                "triangle": tri,
                "arm_panel": arm_panel,
                "drones": drones_out,
                "cmd": {
                    "mode": self.cmd["mode"],
                    "vn": self.cmd["vn"],
                    "ve": self.cmd["ve"],
                    "omega": self.cmd["omega"],
                    "target_L": self.cmd["target_L"],
                    "target_z": self.cmd["target_z"],
                    "slung_en": self.cmd["slung_en"],
                    "payload_kg": self.cmd["payload_kg"],
                    "tether_m": self.cmd["tether_m"],
                    "drone_mass_kg": self.cmd["drone_mass_kg"],
                    "speed_cap": self.cmd["speed_cap"],
                    "theta_d": theta_d,
                    "land_active": self.cmd["land_active"],
                    "ws_clients": self.cmd["ws_clients"],
                    "tx_seq": self.cmd["tx_seq"],
                    "last_tx_note": self.cmd["last_tx_note"],
                    "watchdog_trips": self.cmd["watchdog_trips"],
                },
                "alerts": alerts,
                "arming_supported": False,
            }


# ---------------------------------------------------------------------------
# Mobile-First Single-Page Touch Cockpit HTML (zero external CDN dependencies)
# ---------------------------------------------------------------------------
HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-Hant">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover" />
<meta name="theme-color" content="#0b1220" />
<meta name="apple-mobile-web-app-capable" content="yes" />
<title>VRB 三機手機精準遙控 · swarm_mobile_rc</title>
<style>
  :root {
    --bg: #0b1220; --panel: #131c31; --card: #18233c; --border: #2a3958;
    --fg: #f1f5f9; --muted: #94a3b8; --accent: #38bdf8;
    --cC: #f87171; --cA: #34d399; --cB: #60a5fa;
    --ok: #22c55e; --warn: #f59e0b; --crit: #ef4444;
  }
  * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
  html, body {
    margin: 0; padding: 0; background: var(--bg); color: var(--fg);
    font-family: system-ui, -apple-system, "Segoe UI", Roboto, "Noto Sans TC", sans-serif;
    overscroll-behavior: none;
  }
  body { padding-bottom: 108px; }
  header {
    position: sticky; top: 0; z-index: 20;
    display: flex; align-items: center; justify-content: space-between; gap: 8px;
    padding: 10px 12px; background: rgba(19,28,49,0.95); backdrop-filter: blur(8px);
    border-bottom: 1px solid var(--border);
  }
  .title-wrap h1 { margin: 0; font-size: 15px; font-weight: 700; letter-spacing: 0.2px; }
  .sub { font-size: 11px; color: var(--muted); display: flex; gap: 8px; align-items: center; margin-top: 2px; }
  .pill {
    display: inline-flex; align-items: center; gap: 4px;
    padding: 2px 8px; border-radius: 999px; font-size: 11px; font-weight: 600;
    border: 1px solid var(--border); background: #0f172a; white-space: nowrap;
  }
  .pill.ok { color: #86efac; border-color: #166534; background: rgba(22,101,52,.25); }
  .pill.warn { color: #fde68a; border-color: #92400e; background: rgba(146,64,14,.25); }
  .pill.crit { color: #fca5a5; border-color: #991b1b; background: rgba(153,27,27,.30); }
  button {
    font-family: inherit; font-weight: 600; color: var(--fg);
    background: var(--card); border: 1px solid var(--border); border-radius: 10px;
    padding: 8px 12px; cursor: pointer; touch-action: manipulation;
  }
  button:active { transform: scale(0.97); }
  .wrap { max-width: 980px; margin: 0 auto; padding: 10px; display: flex; flex-direction: column; gap: 10px; }
  #alertsBox { display: flex; flex-direction: column; gap: 6px; }
  .alert-item {
    padding: 8px 10px; border-radius: 10px; font-size: 12px; font-weight: 600;
    display: flex; align-items: center; gap: 8px;
  }
  .alert-item.crit { background: rgba(239,68,68,.18); border: 1px solid #ef4444; color: #fecaca; }
  .alert-item.warn { background: rgba(245,158,11,.16); border: 1px solid #f59e0b; color: #fde68a; }
  .grid-main { display: grid; grid-template-columns: 1fr; gap: 10px; }
  @media (min-width: 780px) { .grid-main { grid-template-columns: 1.05fr 1fr; } }
  .panel { background: var(--panel); border: 1px solid var(--border); border-radius: 14px; padding: 10px; }
  .panel h2 {
    margin: 0 0 8px; font-size: 13px; color: #cbd5e1;
    display: flex; align-items: center; justify-content: space-between;
  }
  .radar-wrap { position: relative; width: 100%; aspect-ratio: 1.18 / 1; max-height: 330px; background: #0a101d; border-radius: 10px; border: 1px solid #1f2d47; overflow: hidden; }
  canvas#radar { width: 100%; height: 100%; display: block; }
  .tri-stats {
    display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; margin-top: 8px;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 11px;
  }
  .tri-stat { background: #0e1628; border: 1px solid #22304c; border-radius: 8px; padding: 6px 8px; text-align: center; }
  .tri-stat b { display: block; font-size: 14px; color: #e2e8f0; margin-top: 2px; }
  .drones-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 7px; }
  @media (max-width: 520px) { .drones-grid { grid-template-columns: 1fr; } }
  .dcard { background: var(--card); border: 1px solid var(--border); border-radius: 11px; padding: 8px 10px; font-size: 11.5px; }
  .dcard .dh { display: flex; justify-content: space-between; align-items: center; margin-bottom: 6px; font-weight: 700; font-size: 12.5px; }
  .kv { display: flex; justify-content: space-between; font-family: ui-monospace, monospace; margin: 2px 0; color: #cbd5e1; }
  .kv span:first-child { color: var(--muted); }
  .mode-row { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; }
  .mode-btn { font-size: 11.5px; padding: 9px 6px; text-align: center; line-height: 1.25; }
  .mode-btn.active { border-color: var(--accent); background: rgba(56,189,248,.18); color: #e0f2fe; }
  .mode-btn.active.vrb { border-color: #a78bfa; background: rgba(167,139,250,.22); color: #f5f3ff; }
  .joy-section { display: flex; flex-direction: column; align-items: center; gap: 8px; }
  .joy-pad {
    position: relative; width: 210px; height: 210px; border-radius: 50%;
    background: radial-gradient(circle at center, #16223a 0%, #0d1527 72%, #0a101d 100%);
    border: 2px solid #33486e; touch-action: none; user-select: none;
    box-shadow: inset 0 0 24px rgba(0,0,0,.45);
  }
  .joy-cross-h, .joy-cross-v { position: absolute; background: rgba(148,163,184,.18); pointer-events: none; }
  .joy-cross-h { left: 12px; right: 12px; top: 50%; height: 1px; }
  .joy-cross-v { top: 12px; bottom: 12px; left: 50%; width: 1px; }
  .joy-ring { position: absolute; inset: 24%; border-radius: 50%; border: 1px dashed rgba(148,163,184,.25); pointer-events: none; }
  .joy-lbl { position: absolute; font-size: 10px; font-weight: 700; color: var(--muted); pointer-events: none; }
  .joy-knob {
    position: absolute; width: 66px; height: 66px; border-radius: 50%;
    left: 50%; top: 50%; transform: translate(-50%, -50%);
    background: radial-gradient(circle at 35% 30%, #7dd3fc, #0284c7);
    border: 2px solid #e0f2fe; box-shadow: 0 6px 18px rgba(2,132,199,.45);
    pointer-events: none;
  }
  .speed-row { display: flex; gap: 6px; width: 100%; justify-content: center; }
  .speed-row button { flex: 1; max-width: 96px; padding: 6px 4px; font-size: 11.5px; }
  .speed-row button.active { border-color: var(--accent); background: rgba(56,189,248,.18); }
  .ctrl-block { background: #0f172a; border: 1px solid #22304c; border-radius: 10px; padding: 9px 10px; margin-top: 8px; }
  .ctrl-hdr { display: flex; justify-content: space-between; align-items: center; font-size: 12px; margin-bottom: 6px; }
  .ctrl-hdr strong { font-family: ui-monospace, monospace; color: #7dd3fc; font-size: 13px; }
  input[type=range] { width: 100%; height: 28px; accent-color: #38bdf8; touch-action: none; }
  .quick-row { display: flex; gap: 6px; margin-top: 4px; }
  .quick-row button { flex: 1; padding: 7px 4px; font-size: 11.5px; }
  details.slung { margin-top: 8px; background: #0f172a; border: 1px solid #22304c; border-radius: 10px; padding: 8px 10px; }
  details.slung summary { cursor: pointer; font-size: 12px; font-weight: 600; color: #cbd5e1; }
  .slung-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-top: 8px; }
  .slung-grid label { font-size: 11px; color: var(--muted); display: flex; flex-direction: column; gap: 4px; }
  .slung-grid input[type=number] {
    width: 100%; padding: 6px; border-radius: 6px; border: 1px solid var(--border);
    background: #18233c; color: var(--fg); font-family: ui-monospace, monospace;
  }
  .led-mini { display: grid; grid-template-columns: repeat(2, 14px); gap: 3px; }
  .led-dot { width: 14px; height: 14px; border-radius: 4px; background: #334155; border: 1px solid #475569; }
  .bottom-bar {
    position: fixed; left: 0; right: 0; bottom: 0; z-index: 30;
    background: rgba(11,18,32,0.96); backdrop-filter: blur(8px);
    border-top: 1px solid var(--border);
    padding: 8px 10px calc(8px + env(safe-area-inset-bottom));
  }
  .bottom-inner { max-width: 980px; margin: 0 auto; display: flex; flex-direction: column; gap: 5px; }
  .safety-btns { display: grid; grid-template-columns: 1.25fr 1fr; gap: 8px; }
  #btnHold {
    background: #b91c1c; border-color: #ef4444; color: #fff;
    font-size: 15px; padding: 13px 10px; border-radius: 12px;
  }
  #btnLand {
    background: #92400e; border-color: #f59e0b; color: #fff;
    font-size: 14px; padding: 13px 10px; border-radius: 12px;
  }
  #btnLand.armed-confirm { background: #dc2626; border-color: #fca5a5; animation: pulse 0.6s infinite alternate; }
  @keyframes pulse { from { opacity: 1; } to { opacity: 0.72; } }
  .safety-note { text-align: center; font-size: 10.5px; color: var(--muted); }
  .modal-bg {
    display: none; position: fixed; inset: 0; z-index: 60;
    background: rgba(0,0,0,.7); align-items: center; justify-content: center; padding: 16px;
  }
  .modal-bg.open { display: flex; }
  .modal {
    background: var(--panel); border: 1px solid var(--border); border-radius: 16px;
    padding: 18px; max-width: 340px; width: 100%; text-align: center;
  }
  .modal h3 { margin: 0 0 8px; font-size: 16px; }
  #qrBox { background: #fff; padding: 12px; border-radius: 10px; display: inline-block; margin: 8px 0; }
  .mono-url { font-family: ui-monospace, monospace; font-size: 13px; color: #7dd3fc; word-break: break-all; }
</style>
</head>
<body>
<header>
  <div class="title-wrap">
    <h1>VRB 三機手機精準遙控</h1>
    <div class="sub">
      <span id="transportPill" class="pill warn">連線中...</span>
      <span id="rttLbl">RTT --</span>
      <span id="noteLbl">待命</span>
    </div>
  </div>
  <div style="display:flex;gap:6px;">
    <button onclick="openQrModal()" style="font-size:12px;padding:7px 10px;">📱 手機 QR</button>
    <button onclick="sendCmd('pos_reset')" style="font-size:12px;padding:7px 9px;">DR歸零</button>
  </div>
</header>

<div class="wrap">
  <div id="alertsBox"></div>

  <div class="grid-main">
    <!-- Left: Top-Down Triangle Radar & Arming 2x2 Panel -->
    <div class="panel">
      <h2>
        <span>俯視三角雷達 (C前 / A右後 / B左後)</span>
        <span style="display:flex;align-items:center;gap:6px;">
          <span style="font-size:10.5px;color:var(--muted);">2×2燈</span>
          <span class="led-mini" title="左上=C, 右上=總狀態, 左下=B, 右下=A">
            <span id="ledC" class="led-dot"></span>
            <span id="ledSys" class="led-dot"></span>
            <span id="ledB" class="led-dot"></span>
            <span id="ledA" class="led-dot"></span>
          </span>
          <span id="triPill" class="pill warn">UWB --</span>
        </span>
      </h2>
      <div class="radar-wrap">
        <canvas id="radar"></canvas>
      </div>
      <div class="tri-stats">
        <div class="tri-stat">AB 邊長 / ∠C<b id="stAB">--</b></div>
        <div class="tri-stat">AC 邊長 / ∠B<b id="stAC">--</b></div>
        <div class="tri-stat">BC 邊長 / ∠A<b id="stBC">--</b></div>
      </div>
    </div>

    <!-- Right: Touch Controls -->
    <div class="panel">
      <h2>
        <span>飛行控制與模式</span>
        <span id="cmdReadout" style="font-family:ui-monospace,monospace;font-size:11px;color:#7dd3fc;">vN=0.00 vE=0.00 ω=0.00</span>
      </h2>

      <div class="mode-row">
        <button id="m_flow_only" class="mode-btn active" onclick="requestMode('flow_only')">純光流定點<br><small>UWB 僅監測</small></button>
        <button id="m_loiter_uwb" class="mode-btn" onclick="requestMode('loiter_uwb')">LOITER 編隊<br><small>UWB 鎖三角</small></button>
        <button id="m_vrb" class="mode-btn" onclick="requestMode('vrb')">VRB 剛體<br><small>GUIDED 公轉</small></button>
      </div>

      <div class="joy-section" style="margin-top:10px;">
        <div class="joy-pad" id="joyPad">
          <div class="joy-cross-h"></div>
          <div class="joy-cross-v"></div>
          <div class="joy-ring"></div>
          <span class="joy-lbl" style="top:8px;left:50%;transform:translateX(-50%);">+N 前</span>
          <span class="joy-lbl" style="bottom:8px;left:50%;transform:translateX(-50%);">-N 後</span>
          <span class="joy-lbl" style="left:8px;top:50%;transform:translateY(-50%);">-E 左</span>
          <span class="joy-lbl" style="right:8px;top:50%;transform:translateY(-50%);">+E 右</span>
          <div class="joy-knob" id="joyKnob"></div>
        </div>
        <div class="speed-row">
          <button id="sp_0.3" onclick="setSpeedCap(0.30)">低速 0.3</button>
          <button id="sp_0.5" class="active" onclick="setSpeedCap(0.50)">中速 0.5</button>
          <button id="sp_0.8" onclick="setSpeedCap(0.80)">高速 0.8</button>
        </div>
      </div>

      <div class="ctrl-block">
        <div class="ctrl-hdr">
          <span>繞中心公轉 ω（機頭鎖定不自轉）</span>
          <strong id="omegaVal">0.00 rad/s</strong>
        </div>
        <input id="slOmega" type="range" min="-0.40" max="0.40" step="0.01" value="0" oninput="onSliderOmega(this.value)" />
        <div class="quick-row">
          <button onclick="setOmega(-0.20)">↺ -0.20</button>
          <button onclick="setOmega(0.00)">■ 停轉</button>
          <button onclick="setOmega(0.15)">↻ +0.15</button>
          <button onclick="setOmega(0.25)">↻ +0.25</button>
        </div>
        <div id="orbitSec" style="font-size:10.5px;color:var(--muted);margin-top:4px;text-align:right;">靜止不公轉</div>
      </div>

      <div class="ctrl-block">
        <div class="ctrl-hdr"><span>目標邊長 L*</span><strong id="lVal">1.00 m</strong></div>
        <input id="slL" type="range" min="0.95" max="1.80" step="0.01" value="1.00" oninput="onSliderL(this.value)" />
        <div class="ctrl-hdr" style="margin-top:6px;"><span>目標高度 z* (LiDAR)</span><strong id="zVal">1.00 m</strong></div>
        <input id="slZ" type="range" min="0.50" max="1.80" step="0.01" value="1.00" oninput="onSliderZ(this.value)" />
        <div class="quick-row">
          <button onclick="nudgeParam('target_L', -0.05)">L −0.05</button>
          <button onclick="nudgeParam('target_L', 0.05)">L +0.05</button>
          <button onclick="nudgeParam('target_z', -0.10)">z −0.10</button>
          <button onclick="nudgeParam('target_z', 0.10)">z +0.10</button>
        </div>
      </div>

      <details class="slung">
        <summary>吊掛前饋參數 (Slung-Load FF) · <span id="thetaSummary">θ --</span></summary>
        <div style="margin-top:8px;display:flex;align-items:center;justify-content:space-between;">
          <label style="font-size:12px;display:flex;align-items:center;gap:6px;">
            <input id="chkSlung" type="checkbox" onchange="pushSlung()" /> 啟用徑向外擴前饋與高度聯動
          </label>
          <span id="thetaBadge" class="pill">--</span>
        </div>
        <div class="slung-grid">
          <label>貨物重 (kg)<input id="inPayload" type="number" min="0" max="2" step="0.05" value="0.00" onchange="pushSlung()" /></label>
          <label>繩長 l (m)<input id="inTether" type="number" min="0.3" max="2.5" step="0.05" value="0.80" onchange="pushSlung()" /></label>
          <label>單機重 (kg)<input id="inDroneMass" type="number" min="0.5" max="3" step="0.05" value="1.20" onchange="pushSlung()" /></label>
        </div>
      </details>
    </div>
  </div>

  <!-- 3-Drone Telemetry Cards -->
  <div class="drones-grid">
    <div class="dcard" id="cardC"></div>
    <div class="dcard" id="cardA"></div>
    <div class="dcard" id="cardB"></div>
  </div>
</div>

<!-- Pinned Bottom Safety Bar -->
<div class="bottom-bar">
  <div class="bottom-inner">
    <div class="safety-btns">
      <button id="btnHold" onclick="triggerHold()">■ 急停歸零 HOLD (v=0, ω=0)</button>
      <button id="btnLand" onclick="triggerLandTap()">▼ 全隊迫降 LAND</button>
    </div>
    <div class="safety-note">實體遙控器 CH7 緊急斷電 / CH6 降落永遠最高優先 · 本介面絕不提供解鎖馬達 (ARM)</div>
  </div>
</div>

<!-- QR Code Modal -->
<div id="qrModal" class="modal-bg" onclick="if(event.target===this)this.classList.remove('open')">
  <div class="modal">
    <h3>手機掃碼開啟遙控介面</h3>
    <div id="qrBox"><canvas id="qrCanvas" width="196" height="196"></canvas></div>
    <div class="mono-url" id="qrUrl">--</div>
    <p style="font-size:11.5px;color:var(--muted);margin:8px 0 12px;">手機需與電腦連接同一個 Wi-Fi。斷線或放開搖桿 450 ms 自動歸零煞停。</p>
    <button onclick="document.getElementById('qrModal').classList.remove('open')" style="width:100%;">關閉</button>
  </div>
</div>

<!-- Mode Switch Interlock Modal -->
<div id="modeModal" class="modal-bg" onclick="if(event.target===this)cancelModeModal()">
  <div class="modal">
    <h3 id="modeModalTitle">切換飛行模式確認</h3>
    <p id="modeModalBody" style="font-size:12.5px;color:#fde68a;line-height:1.45;"></p>
    <div style="display:grid;grid-template-columns:1fr 1fr;gap:8px;margin-top:12px;">
      <button onclick="cancelModeModal()">取消</button>
      <button id="modeModalOk" style="background:#7c3aed;border-color:#a78bfa;" onclick="confirmModeModal()">確認切換</button>
    </div>
  </div>
</div>

<script>
const ROLE_COLOR = { C: '#f87171', A: '#34d399', B: '#60a5fa' };
const ROLE_NAME = { C: 'C 前頂點 (N7 · 燈)', A: 'A 右後 (N5 · RC)', B: 'B 左後 (N6)' };
let state = null;
let ws = null;
let wsOpen = false;
let pendingMode = null;
let landConfirmUntil = 0;
let landTimer = null;
let joyActive = false;
let joyPointerId = null;
let joyVn = 0, joyVe = 0;
let joySendTimer = null;
let lastPingTs = 0;
let rttMs = null;
let radarPhase = 0;

function connectWs() {
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  ws = new WebSocket(`${proto}//${location.host}/ws`);
  ws.onopen = () => {
    wsOpen = true;
    lastPingTs = performance.now();
    ws.send(JSON.stringify({ action: 'ping', ts: lastPingTs }));
  };
  ws.onclose = () => {
    wsOpen = false;
    resetJoystickVisual();
    setTimeout(connectWs, 1200);
  };
  ws.onerror = () => { wsOpen = false; };
  ws.onmessage = (ev) => {
    const msg = JSON.parse(ev.data);
    if (msg.type === 'pong') {
      rttMs = Math.round(performance.now() - msg.ts);
      document.getElementById('rttLbl').textContent = `RTT ${rttMs}ms`;
      return;
    }
    if (msg.type === 'state') {
      state = msg;
      renderState(msg);
    }
  };
}
setInterval(() => {
  if (wsOpen && ws.readyState === 1) {
    lastPingTs = performance.now();
    ws.send(JSON.stringify({ action: 'ping', ts: lastPingTs }));
  }
}, 2000);

function sendWs(payload) {
  if (wsOpen && ws && ws.readyState === 1) {
    ws.send(JSON.stringify(payload));
    return true;
  }
  fetch('/api/cmd', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(payload)
  }).catch(() => {});
  return false;
}
function sendCmd(action, extra) {
  sendWs(Object.assign({ action }, extra || {}));
}

function triggerHold() {
  resetJoystickVisual();
  document.getElementById('slOmega').value = '0';
  document.getElementById('omegaVal').textContent = '0.00 rad/s';
  sendCmd('hold');
}
function triggerLandTap() {
  const btn = document.getElementById('btnLand');
  const now = Date.now();
  if (now < landConfirmUntil) {
    landConfirmUntil = 0;
    btn.classList.remove('armed-confirm');
    btn.textContent = '▼ 全隊迫降 LAND';
    if (landTimer) clearTimeout(landTimer);
    resetJoystickVisual();
    sendCmd('land');
  } else {
    landConfirmUntil = now + 3000;
    btn.classList.add('armed-confirm');
    btn.textContent = '再按一次確認迫降 (3s)';
    if (landTimer) clearTimeout(landTimer);
    landTimer = setTimeout(() => {
      landConfirmUntil = 0;
      btn.classList.remove('armed-confirm');
      btn.textContent = '▼ 全隊迫降 LAND';
    }, 3000);
  }
}

function requestMode(mode) {
  if (mode === 'flow_only') { sendCmd('set_mode', { mode }); return; }
  const crits = (state && state.alerts) ? state.alerts.filter(a => a.level === 'crit') : [];
  let body = mode === 'vrb'
    ? '切換至「VRB 虛擬剛體」會啟用 50 Hz 同步前饋控制（需 GUIDED 模式並通過全部感測器檢查）。'
    : '切換至「LOITER + UWB 鎖三角」會在起飛 0.35 m 以上主動施加微幅 UWB 水平修正。';
  if (crits.length > 0) {
    body += '\n\n⚠️ 目前偵測到重大異常：\n• ' + crits.map(c => c.msg).join('\n• ');
  }
  pendingMode = mode;
  document.getElementById('modeModalBody').innerText = body;
  document.getElementById('modeModal').classList.add('open');
}
function cancelModeModal() {
  pendingMode = null;
  document.getElementById('modeModal').classList.remove('open');
}
function confirmModeModal() {
  if (pendingMode) sendCmd('set_mode', { mode: pendingMode });
  cancelModeModal();
}

function setSpeedCap(v) {
  ['0.3', '0.5', '0.8'].forEach(k => document.getElementById('sp_' + k).classList.toggle('active', Math.abs(parseFloat(k) - v) < 0.01));
  sendCmd('set_params', { speed_cap: v });
}
let paramTimers = {};
function debouncedParam(key, payload) {
  if (paramTimers[key]) clearTimeout(paramTimers[key]);
  paramTimers[key] = setTimeout(() => sendCmd('set_params', payload), 60);
}
function onSliderOmega(val) {
  const v = parseFloat(val);
  updateOmegaText(v);
  debouncedParam('omega', { omega: v });
}
function setOmega(v) {
  document.getElementById('slOmega').value = String(v);
  updateOmegaText(v);
  sendCmd('set_params', { omega: v });
}
function updateOmegaText(v) {
  document.getElementById('omegaVal').textContent = `${v >= 0 ? '+' : ''}${v.toFixed(2)} rad/s`;
  document.getElementById('orbitSec').textContent = Math.abs(v) > 0.02
    ? `約 ${(2 * Math.PI / Math.abs(v)).toFixed(1)} 秒/圈 (${v > 0 ? '順時針' : '逆時針'})`
    : '靜止不公轉';
}
function onSliderL(val) {
  const v = parseFloat(val);
  document.getElementById('lVal').textContent = `${v.toFixed(2)} m`;
  debouncedParam('target_L', { target_L: v });
}
function onSliderZ(val) {
  const v = parseFloat(val);
  document.getElementById('zVal').textContent = `${v.toFixed(2)} m`;
  debouncedParam('target_z', { target_z: v });
}
function nudgeParam(key, delta) {
  if (!state) return;
  const cur = state.cmd[key];
  const next = key === 'target_L'
    ? Math.max(0.95, Math.min(1.80, cur + delta))
    : Math.max(0.50, Math.min(1.80, cur + delta));
  if (key === 'target_L') { document.getElementById('slL').value = next.toFixed(2); document.getElementById('lVal').textContent = `${next.toFixed(2)} m`; }
  if (key === 'target_z') { document.getElementById('slZ').value = next.toFixed(2); document.getElementById('zVal').textContent = `${next.toFixed(2)} m`; }
  sendCmd('set_params', { [key]: parseFloat(next.toFixed(2)) });
}
function pushSlung() {
  sendCmd('set_params', {
    slung_en: document.getElementById('chkSlung').checked,
    payload_kg: parseFloat(document.getElementById('inPayload').value || '0'),
    tether_m: parseFloat(document.getElementById('inTether').value || '0.8'),
    drone_mass_kg: parseFloat(document.getElementById('inDroneMass').value || '1.2'),
  });
}

// Dead-Man Multi-Touch Pointer Joystick
const joyPad = document.getElementById('joyPad');
const joyKnob = document.getElementById('joyKnob');
function applyJoyPoint(clientX, clientY) {
  const r = joyPad.getBoundingClientRect();
  const cx = r.left + r.width / 2;
  const cy = r.top + r.height / 2;
  const maxR = r.width * 0.36;
  let dx = clientX - cx;
  let dy = clientY - cy;
  const dist = Math.hypot(dx, dy);
  if (dist > maxR) { dx = dx / dist * maxR; dy = dy / dist * maxR; }
  joyKnob.style.transform = `translate(calc(-50% + ${dx.toFixed(1)}px), calc(-50% + ${dy.toFixed(1)}px))`;
  joyVe = dx / maxR;      // right = +E
  joyVn = -dy / maxR;     // up = +N
}
function resetJoystickVisual() {
  joyActive = false;
  joyPointerId = null;
  joyVn = 0; joyVe = 0;
  joyKnob.style.transform = 'translate(-50%, -50%)';
  if (joySendTimer) { clearInterval(joySendTimer); joySendTimer = null; }
  sendCmd('joy', { vn: 0, ve: 0 });
}
joyPad.addEventListener('pointerdown', (e) => {
  e.preventDefault();
  joyPad.setPointerCapture(e.pointerId);
  joyActive = true;
  joyPointerId = e.pointerId;
  applyJoyPoint(e.clientX, e.clientY);
  sendCmd('joy', { vn: joyVn, ve: joyVe });
  if (joySendTimer) clearInterval(joySendTimer);
  joySendTimer = setInterval(() => {
    if (joyActive) sendCmd('joy', { vn: joyVn, ve: joyVe });
  }, 80);
});
joyPad.addEventListener('pointermove', (e) => {
  if (!joyActive || e.pointerId !== joyPointerId) return;
  e.preventDefault();
  applyJoyPoint(e.clientX, e.clientY);
});
['pointerup', 'pointercancel', 'lostpointercapture'].forEach(ev => {
  joyPad.addEventListener(ev, (e) => {
    if (e.pointerId === joyPointerId || ev === 'lostpointercapture') resetJoystickVisual();
  });
});

function ledColor(st) {
  if (!st || !st.online) return '#475569';
  if (st.armed) return '#f87171';
  if (st.s3_ok && st.prearm) return '#22c55e';
  if (st.s3_ok) return '#38bdf8';
  return '#f59e0b';
}

function renderState(s) {
  const tp = document.getElementById('transportPill');
  tp.textContent = s.transport_label;
  tp.className = 'pill ' + (s.transport === 'disconnected' ? 'crit' : (s.online_cnt >= 3 ? 'ok' : 'warn'));
  document.getElementById('noteLbl').textContent = s.cmd.last_tx_note;

  // Alerts
  const abox = document.getElementById('alertsBox');
  if (s.alerts && s.alerts.length) {
    abox.innerHTML = s.alerts.map(a =>
      `<div class="alert-item ${a.level}">${a.level === 'crit' ? '⛔' : '⚠️'} ${a.msg}</div>`
    ).join('');
  } else {
    abox.innerHTML = `<div class="alert-item" style="background:rgba(34,197,94,.14);border:1px solid #16a34a;color:#bbf7d0;">✅ 三機感測器與 UWB 狀態正常</div>`;
  }

  // Triangle stats
  const tri = s.triangle;
  const triPill = document.getElementById('triPill');
  triPill.textContent = tri.tri_ok ? 'TRI OK' : 'TRI INVALID';
  triPill.className = 'pill ' + (tri.tri_ok ? 'ok' : 'warn');
  document.getElementById('stAB').textContent = `${tri.ab != null ? tri.ab.toFixed(3)+'m' : '--'} / ${tri.ang_c_d != null ? tri.ang_c_d+'°' : '--'}`;
  document.getElementById('stAC').textContent = `${tri.ac != null ? tri.ac.toFixed(3)+'m' : '--'} / ${tri.ang_b_d != null ? tri.ang_b_d+'°' : '--'}`;
  document.getElementById('stBC').textContent = `${tri.bc != null ? tri.bc.toFixed(3)+'m' : '--'} / ${tri.ang_a_d != null ? tri.ang_a_d+'°' : '--'}`;

  // 2x2 LED indicator
  document.getElementById('ledC').style.background = ledColor(s.arm_panel.C);
  document.getElementById('ledA').style.background = ledColor(s.arm_panel.A);
  document.getElementById('ledB').style.background = ledColor(s.arm_panel.B);
  const allReady = ['C','A','B'].every(r => s.arm_panel[r].s3_ok && s.arm_panel[r].prearm);
  document.getElementById('ledSys').style.background = allReady ? '#22c55e' : '#ef4444';

  // Mode buttons & readouts
  ['flow_only', 'loiter_uwb', 'vrb'].forEach(m => {
    const btn = document.getElementById('m_' + m);
    btn.classList.toggle('active', s.cmd.mode === m);
    btn.classList.toggle('vrb', m === 'vrb' && s.cmd.mode === m);
  });
  document.getElementById('cmdReadout').textContent =
    `vN=${s.cmd.vn.toFixed(2)} vE=${s.cmd.ve.toFixed(2)} ω=${s.cmd.omega.toFixed(2)}`;
  if (s.cmd.theta_d != null) {
    document.getElementById('thetaSummary').textContent = `θ ${s.cmd.theta_d.toFixed(1)}°`;
    const tb = document.getElementById('thetaBadge');
    tb.textContent = `θ=${s.cmd.theta_d.toFixed(1)}°`;
    tb.className = 'pill ' + (s.cmd.theta_d >= 25 && s.cmd.theta_d <= 35 ? 'ok' : (s.cmd.theta_d > 40 ? 'crit' : 'warn'));
  }

  // Drone cards
  ['C', 'A', 'B'].forEach(r => {
    const d = s.drones[r];
    const camOk = d.cam === 'running';
    const pillCls = !d.online ? 'crit' : (camOk && d.uwb_ok ? 'ok' : 'crit');
    const pillTxt = !d.online ? '離線' : (camOk ? 'OK' : '異常');
    const focalWarn = (d.focal != null && d.cam_pid === '0x3660' && d.focal < 130) ? 'color:#fde68a;font-weight:700;' : '';
    const tempWarn = (d.temp_c != null && d.temp_c >= 75) ? 'color:#fca5a5;font-weight:700;' : '';
    document.getElementById('card' + r).innerHTML = `
      <div class="dh">
        <span style="color:${ROLE_COLOR[r]}">${ROLE_NAME[r]}</span>
        <span class="pill ${pillCls}">${pillTxt}</span>
      </div>
      <div class="kv"><span>埠 / 模式</span><span>${d.port || '--'} · ${d.fc_mode_name || '--'}</span></div>
      <div class="kv"><span>鏡頭 / 品質</span><span style="color:${camOk?'#86efac':'#fca5a5'}">${d.cam} (Q:${d.qual})</span></div>
      <div class="kv"><span>焦距 / LiDAR</span><span style="${focalWarn}">${d.focal!=null?d.focal.toFixed(0)+'px':'--'} · ${d.rng_m!=null?d.rng_m.toFixed(2)+'m':'--'}</span></div>
      <div class="kv"><span>溫度 / UWB</span><span style="${tempWarn}">${d.temp_c!=null?d.temp_c.toFixed(1)+'°C':'--'} · ${d.uwb_ok?'OK':'--'} (${d.uwb_ok_cnt})</span></div>
      <div class="kv"><span>延遲 / PreArm</span><span>${d.peer_age_ms!=null && d.peer_age_ms<99999 ? d.peer_age_ms+'ms':'--'} · ${d.prearm===true?'PASS':(d.prearm===false?'BLOCK':'--')}</span></div>
    `;
  });

  drawRadar(s);
}

const radarCanvas = document.getElementById('radar');
const rctx = radarCanvas.getContext('2d');
function drawRadar(s) {
  const rect = radarCanvas.getBoundingClientRect();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const W = Math.max(200, rect.width), H = Math.max(180, rect.height);
  if (radarCanvas.width !== Math.round(W*dpr) || radarCanvas.height !== Math.round(H*dpr)) {
    radarCanvas.width = Math.round(W*dpr); radarCanvas.height = Math.round(H*dpr);
  }
  rctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  rctx.clearRect(0, 0, W, H);

  const cx = W / 2, cy = H / 2 + 6;
  const maxSpan = Math.max(1.4, s.cmd.target_L * 1.15);
  const scale = Math.min(W, H) * 0.36 / (maxSpan / Math.sqrt(3));

  // Concentric rings
  rctx.strokeStyle = 'rgba(148,163,184,0.16)';
  rctx.lineWidth = 1;
  [0.5, 1.0].forEach(rad => {
    rctx.beginPath(); rctx.arc(cx, cy, rad * scale, 0, Math.PI * 2); rctx.stroke();
  });
  // Axes
  rctx.beginPath(); rctx.moveTo(cx, 12); rctx.lineTo(cx, H-10); rctx.moveTo(14, cy); rctx.lineTo(W-14, cy); rctx.stroke();
  rctx.fillStyle = '#64748b'; rctx.font = 'bold 11px sans-serif';
  rctx.fillText('+N 機頭方向', cx + 6, 18);

  const toXY = (n, e) => [cx + e * scale, cy - n * scale];

  // Dashed target equilateral triangle L*
  const Rt = s.cmd.target_L / Math.sqrt(3);
  const tgt = {
    C: toXY(Rt, 0),
    A: toXY(-0.5 * Rt, 0.5 * s.cmd.target_L),
    B: toXY(-0.5 * Rt, -0.5 * s.cmd.target_L),
  };
  rctx.save();
  rctx.setLineDash([5, 5]);
  rctx.strokeStyle = 'rgba(148,163,184,0.45)';
  rctx.lineWidth = 1.4;
  rctx.beginPath();
  rctx.moveTo(...tgt.C); rctx.lineTo(...tgt.A); rctx.lineTo(...tgt.B); rctx.closePath(); rctx.stroke();
  rctx.restore();

  // Live triangle
  const verts = s.triangle.vertices;
  if (verts) {
    const pC = toXY(verts.C[0], verts.C[1]);
    const pA = toXY(verts.A[0], verts.A[1]);
    const pB = toXY(verts.B[0], verts.B[1]);
    rctx.fillStyle = 'rgba(56,189,248,0.10)';
    rctx.strokeStyle = '#38bdf8';
    rctx.lineWidth = 2.2;
    rctx.beginPath();
    rctx.moveTo(...pC); rctx.lineTo(...pA); rctx.lineTo(...pB); rctx.closePath();
    rctx.fill(); rctx.stroke();

    // Edge labels
    const labelEdge = (p1, p2, txt) => {
      const mx = (p1[0]+p2[0])/2, my = (p1[1]+p2[1])/2;
      rctx.fillStyle = '#0b1220'; rctx.fillRect(mx-22, my-8, 44, 16);
      rctx.fillStyle = '#e0f2fe'; rctx.font = 'bold 10.5px ui-monospace, monospace';
      rctx.textAlign = 'center'; rctx.textBaseline = 'middle';
      rctx.fillText(txt, mx, my);
    };
    if (s.triangle.ac != null) labelEdge(pC, pA, s.triangle.ac.toFixed(2)+'m');
    if (s.triangle.bc != null) labelEdge(pC, pB, s.triangle.bc.toFixed(2)+'m');
    if (s.triangle.ab != null) labelEdge(pA, pB, s.triangle.ab.toFixed(2)+'m');

    // Nodes
    [['C', pC], ['A', pA], ['B', pB]].forEach(([r, p]) => {
      const d = s.drones[r];
      const bad = !d.online || d.cam !== 'running';
      rctx.beginPath(); rctx.arc(p[0], p[1], 13, 0, Math.PI*2);
      rctx.fillStyle = ROLE_COLOR[r]; rctx.fill();
      rctx.lineWidth = bad ? 3 : 2;
      rctx.strokeStyle = bad ? '#ef4444' : '#0b1220';
      rctx.stroke();
      rctx.fillStyle = '#0b1220'; rctx.font = 'bold 12px sans-serif';
      rctx.textAlign = 'center'; rctx.textBaseline = 'middle';
      rctx.fillText(r, p[0], p[1]+0.5);
    });
  } else {
    rctx.fillStyle = '#94a3b8'; rctx.font = '12px sans-serif';
    rctx.textAlign = 'center'; rctx.fillText('等待 UWB 三角測距...', cx, cy);
  }

  // Orbit omega arc indicator
  if (Math.abs(s.cmd.omega) > 0.02) {
    radarPhase += s.cmd.omega * 0.08;
    rctx.strokeStyle = '#c084fc'; rctx.lineWidth = 2.4;
    rctx.beginPath(); rctx.arc(cx, cy, Rt * scale * 0.55, radarPhase, radarPhase + 1.3); rctx.stroke();
  }
  // Fleet velocity vector arrow
  if (Math.hypot(s.cmd.vn, s.cmd.ve) > 0.01) {
    const ax = cx + s.cmd.ve * 85, ay = cy - s.cmd.vn * 85;
    rctx.strokeStyle = '#facc15'; rctx.lineWidth = 3;
    rctx.beginPath(); rctx.moveTo(cx, cy); rctx.lineTo(ax, ay); rctx.stroke();
    rctx.fillStyle = '#facc15'; rctx.beginPath(); rctx.arc(ax, ay, 4, 0, Math.PI*2); rctx.fill();
  }
}

// Compact pure-JS ISO/IEC 18004 QR Code encoder (Byte mode, ECC-L, Version 1..4)
function drawQrCode(canvas, text) {
  const bytes = Array.from(new TextEncoder().encode(text));
  const specs = [
    { v: 1, sz: 21, data: 19, ec: 7, align: [] },
    { v: 2, sz: 25, data: 34, ec: 10, align: [6, 18] },
    { v: 3, sz: 29, data: 55, ec: 15, align: [6, 22] },
    { v: 4, sz: 33, data: 80, ec: 20, align: [6, 26] },
  ];
  const sp = specs.find(s => bytes.length + 2 <= s.data) || specs[3];
  const data = bytes.slice(0, sp.data - 2);
  // Bitstream: mode 0100 + 8-bit len + data + terminator + pad 0xEC/0x11
  let bits = [0,1,0,0];
  for (let i=7;i>=0;i--) bits.push((data.length>>i)&1);
  for (const b of data) for (let i=7;i>=0;i--) bits.push((b>>i)&1);
  for (let i=0;i<4 && bits.length<sp.data*8;i++) bits.push(0);
  while (bits.length % 8) bits.push(0);
  const cw = [];
  for (let i=0;i<bits.length;i+=8) { let v=0; for (let j=0;j<8;j++) v=(v<<1)|bits[i+j]; cw.push(v); }
  let padIdx = 0;
  while (cw.length < sp.data) cw.push(padIdx++%2===0 ? 0xEC : 0x11);

  // GF(256) exp/log with poly 0x11D
  const exp = new Array(512), log = new Array(256).fill(0);
  let x = 1;
  for (let i=0;i<255;i++){ exp[i]=x; log[x]=i; x<<=1; if(x&256) x^=0x11D; }
  for (let i=255;i<512;i++) exp[i]=exp[i-255];
  const mul = (a,b) => (a===0||b===0)?0:exp[log[a]+log[b]];
  let gen = [1];
  for (let i=0;i<sp.ec;i++) {
    const nxt = new Array(gen.length+1).fill(0);
    for (let j=0;j<gen.length;j++){ nxt[j]^=gen[j]; nxt[j+1]^=mul(gen[j], exp[i]); }
    gen = nxt;
  }
  const msg = cw.concat(new Array(sp.ec).fill(0));
  for (let i=0;i<cw.length;i++) {
    const f = msg[i];
    if (f!==0) for (let j=0;j<gen.length;j++) msg[i+j] ^= mul(gen[j], f);
  }
  const allCw = cw.concat(msg.slice(cw.length));

  const N = sp.sz;
  const mat = Array.from({length:N}, ()=>new Array(N).fill(null));
  const used = Array.from({length:N}, ()=>new Array(N).fill(false));
  const setM = (r,c,v) => { if(r>=0&&r<N&&c>=0&&c<N){ mat[r][c]=v?1:0; used[r][c]=true; } };
  const finder = (r0,c0) => {
    for (let r=-1;r<=7;r++) for (let c=-1;c<=7;c++) {
      const inB = r>=0&&r<=6&&c>=0&&c<=6;
      const dark = inB && (r===0||r===6||c===0||c===6||(r>=2&&r<=4&&c>=2&&c<=4));
      setM(r0+r, c0+c, dark);
    }
  };
  finder(0,0); finder(0,N-7); finder(N-7,0);
  for (let i=8;i<N-8;i++){ setM(6,i,i%2===0); setM(i,6,i%2===0); }
  if (sp.align.length) {
    const a = sp.align[1];
    for (let r=-2;r<=2;r++) for (let c=-2;c<=2;c++) {
      const dark = (Math.abs(r)===2||Math.abs(c)===2||(r===0&&c===0));
      setM(a+r, a+c, dark);
    }
  }
  setM(4*sp.v+9, 8, 1);
  // Reserve format info
  for (let i=0;i<9;i++){ if(!used[8][i]) setM(8,i,0); if(!used[i][8]) setM(i,8,0); }
  for (let i=0;i<8;i++){ if(!used[8][N-1-i]) setM(8,N-1-i,0); if(!used[N-1-i][8]) setM(N-1-i,8,0); }

  // Place data bits with mask 0 ((r+c)%2 === 0)
  const bitStream = [];
  for (const b of allCw) for (let i=7;i>=0;i--) bitStream.push((b>>i)&1);
  let bi = 0, up = true;
  for (let col=N-1; col>0; col-=2) {
    if (col===6) col--;
    for (let step=0; step<N; step++) {
      const r = up ? (N-1-step) : step;
      for (const dc of [0, -1]) {
        const c = col + dc;
        if (!used[r][c]) {
          const bit = bi < bitStream.length ? bitStream[bi++] : 0;
          mat[r][c] = bit ^ (((r+c)%2===0) ? 1 : 0);
        }
      }
    }
    up = !up;
  }
  // Format bits for ECC-L (01) + mask 0 (000) = 0x77C4 (111011111000100)
  const fmt = 0x77C4;
  for (let i=0;i<15;i++) {
    const b = (fmt>>i)&1;
    if (i<6) mat[i][8]=b; else if (i<8) mat[i+1][8]=b; else mat[N-15+i][8]=b;
    if (i<8) mat[8][N-1-i]=b; else if (i<9) mat[8][15-i]=b; else mat[8][14-i]=b;
  }

  const ctx = canvas.getContext('2d');
  const qz = 3, cells = N + qz*2;
  const px = Math.floor(canvas.width / cells);
  const off = Math.floor((canvas.width - px*cells)/2);
  ctx.fillStyle = '#fff'; ctx.fillRect(0,0,canvas.width,canvas.height);
  ctx.fillStyle = '#000';
  for (let r=0;r<N;r++) for (let c=0;c<N;c++) if (mat[r][c]) ctx.fillRect(off+(c+qz)*px, off+(r+qz)*px, px, px);
}

function openQrModal() {
  const url = (state && state.lan_url) ? state.lan_url : location.origin;
  document.getElementById('qrUrl').textContent = url;
  drawQrCode(document.getElementById('qrCanvas'), url);
  document.getElementById('qrModal').classList.add('open');
}

connectWs();
</script>
</body>
</html>
"""


# ---------------------------------------------------------------------------
# FastAPI App & Routes
# ---------------------------------------------------------------------------
app = FastAPI(title="VRB Swarm Mobile RC")
mgr: Optional[SwarmManager] = None


class CmdBody(BaseModel):
    action: str
    mode: Optional[str] = None
    vn: Optional[float] = 0.0
    ve: Optional[float] = 0.0
    omega: Optional[float] = None
    target_L: Optional[float] = None
    target_z: Optional[float] = None
    speed_cap: Optional[float] = None
    slung_en: Optional[bool] = None
    payload_kg: Optional[float] = None
    tether_m: Optional[float] = None
    drone_mass_kg: Optional[float] = None


def dispatch_action(payload: Dict) -> Dict:
    assert mgr is not None
    action = str(payload.get("action", "")).lower()
    if action == "hold":
        return mgr.hold_zero()
    if action == "land":
        return mgr.land_all()
    if action == "joy":
        return mgr.set_joystick(float(payload.get("vn", 0.0)), float(payload.get("ve", 0.0)))
    if action == "set_params":
        return mgr.set_params(payload)
    if action == "set_mode":
        return mgr.set_mode(str(payload.get("mode", "flow_only")))
    if action in ("pos_reset", "vis_reset"):
        return mgr.reset_cmd(action)
    if action == "arm":
        return {"ok": False, "reason": "arm_disabled_by_safety_policy"}
    return {"ok": False, "reason": f"unknown_action:{action}"}


@app.get("/", response_class=HTMLResponse)
async def index():
    return HTMLResponse(content=HTML_PAGE, headers={"Cache-Control": "no-store"})


@app.get("/api/state")
async def api_state():
    assert mgr is not None
    return JSONResponse(mgr.get_snapshot(), headers={"Cache-Control": "no-store"})


@app.post("/api/cmd")
async def api_cmd(body: CmdBody):
    return JSONResponse(dispatch_action(body.dict(exclude_none=True)))


@app.websocket("/ws")
async def ws_endpoint(ws: WebSocket):
    assert mgr is not None
    await ws.accept()
    mgr.set_ws_clients(+1)
    stop_evt = asyncio.Event()

    async def sender():
        try:
            while not stop_evt.is_set():
                snap = mgr.get_snapshot()
                snap["type"] = "state"
                await ws.send_json(snap)
                await asyncio.sleep(0.10)  # 10 Hz push
        except Exception:
            stop_evt.set()

    send_task = asyncio.create_task(sender())
    try:
        while not stop_evt.is_set():
            raw = await ws.receive_text()
            msg = json.loads(raw)
            if msg.get("action") == "ping":
                await ws.send_json({"type": "pong", "ts": msg.get("ts", 0)})
            else:
                res = dispatch_action(msg)
                res["type"] = "ack"
                await ws.send_json(res)
    except WebSocketDisconnect:
        pass
    except Exception:
        pass
    finally:
        stop_evt.set()
        send_task.cancel()
        mgr.set_ws_clients(-1)


def main():
    global mgr
    ap = argparse.ArgumentParser(description="VRB 三機手機精準無線遙控伺服器")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8765)
    args = ap.parse_args()

    mgr = SwarmManager(port=args.port)
    mgr.start()
    print(f"[VRB-RC] Local PC URL : {mgr.local_url}", flush=True)
    print(f"[VRB-RC] Phone LAN URL: {mgr.lan_url}", flush=True)
    try:
        uvicorn.run(app, host=args.host, port=args.port, log_level="warning")
    finally:
        mgr.stop()


if __name__ == "__main__":
    main()
