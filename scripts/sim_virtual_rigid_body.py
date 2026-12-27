#!/usr/bin/env python3
"""
3-Drone Virtual Rigid Body (VRB) v4 + Cooperative 3-Tether Slung-Load Simulator
Mirrors flow_flight_logger/src/vrb_controller.h exactly.

Geometry (all noses +N, centroid (0, 0), CW chirality C -> A -> B):
  Vertex 0 — C (Node 7, Front Apex, Nose LED)
  Vertex 1 — A (Node 5, Right-Rear, RC Repeater, BR LED)
  Vertex 2 — B (Node 6, Left-Rear, BL LED)
"""

import math
import random
from dataclasses import dataclass, field

SQRT3 = math.sqrt(3.0)
G = 9.80665
L_MIN = 0.95
L_MAX = 2.00
A_FLEET_MAX = 1.35
DL_RATE_MAX = 0.35
OMEGA_MAX = 0.60
ALPHA_ORBIT_MAX = 0.80
SIN_THETA_MAX = 0.6428  # sin(40 deg)
CEILING_Z = 1.95

EDGE_DEADBAND_M = 0.04
SPRING_KP = 0.65
SPRING_KD = 0.25
SPRING_V_MAX = 0.45
HEIGHT_KP = 0.85
HEIGHT_CONS_K = 0.35
HEIGHT_V_MAX = 0.45
VEL_XY_MAX = 1.60
ACC_XY_MAX = 3.50
UWB_BLEND_ALPHA = 0.15

NOM_DIR_N = (1.0, -0.5, -0.5)
NOM_DIR_E = (0.0, 0.8660254, -0.8660254)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


@dataclass
class RampState:
    v_n: float = 0.0
    v_e: float = 0.0
    a_n: float = 0.0
    a_e: float = 0.0
    omega: float = 0.0
    alpha: float = 0.0
    L: float = 1.00
    dL_dt: float = 0.0
    z: float = 1.00


def step_ramp(st: RampState, vn_des, ve_des, omega_des, L_des, z_base, slung_en, tether_l, dt):
    dv_n = vn_des - st.v_n
    dv_e = ve_des - st.v_e
    max_dv = A_FLEET_MAX * dt
    dv = math.hypot(dv_n, dv_e)
    if dv > max_dv and dv > 1e-6:
        s = max_dv / dv
        st.a_n = (dv_n * s) / dt
        st.a_e = (dv_e * s) / dt
    else:
        st.a_n = dv_n / dt
        st.a_e = dv_e / dt
    st.v_n += st.a_n * dt
    st.v_e += st.a_e * dt

    om_c = clamp(omega_des, -OMEGA_MAX, OMEGA_MAX)
    dom = clamp(om_c - st.omega, -ALPHA_ORBIT_MAX * dt, ALPHA_ORBIT_MAX * dt)
    st.alpha = dom / dt
    st.omega += dom

    L_max_eff = L_MAX
    if slung_en and tether_l > 0.30:
        L_max_eff = max(L_MIN, min(L_max_eff, tether_l * SIN_THETA_MAX * SQRT3))
    L_c = clamp(L_des, L_MIN, L_max_eff)
    dL = clamp(L_c - st.L, -DL_RATE_MAX * dt, DL_RATE_MAX * dt)
    st.dL_dt = dL / dt
    st.L += dL

    if slung_en and tether_l > 0.30:
        R = st.L / SQRT3
        dz = math.sqrt(max(0.01, tether_l * tether_l - R * R))
        st.z = clamp(z_base + dz, 0.40, CEILING_Z)
    else:
        st.z = clamp(z_base, 0.35, CEILING_Z)


@dataclass
class TriEst:
    pN: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    pE: list = field(default_factory=lambda: [0.0, 0.0, 0.0])
    initialized: bool = False
    uwb_valid: bool = False


def reset_tri(est: TriEst, L_init=1.00):
    R = L_init / SQRT3
    est.pN = [R * NOM_DIR_N[i] for i in range(3)]
    est.pE = [R * NOM_DIR_E[i] for i in range(3)]
    est.initialized = True


def update_tri(est: TriEst, vx_n, vy_e, d_ab, d_ac, d_bc, dt):
    if not est.initialized:
        reset_tri(est)
    mean_vn = sum(vx_n) / 3.0
    mean_ve = sum(vy_e) / 3.0
    for i in range(3):
        est.pN[i] += (vx_n[i] - mean_vn) * dt
        est.pE[i] += (vy_e[i] - mean_ve) * dt
    cn, ce = sum(est.pN) / 3.0, sum(est.pE) / 3.0
    for i in range(3):
        est.pN[i] -= cn
        est.pE[i] -= ce

    ok = (d_ab > 0.25 and d_ac > 0.25 and d_bc > 0.25 and
          d_ac + d_bc > d_ab + 0.05 and d_ac + d_ab > d_bc + 0.05 and d_bc + d_ab > d_ac + 0.05)
    est.uwb_valid = ok
    if not ok:
        return

    cos_c = clamp((d_ac**2 + d_bc**2 - d_ab**2) / (2.0 * d_ac * d_bc), -0.98, 0.98)
    gamma = math.acos(cos_c)
    th_a = math.pi - 0.5 * gamma
    th_b = -math.pi + 0.5 * gamma
    uN = [0.0, d_ac * math.cos(th_a), d_bc * math.cos(th_b)]
    uE = [0.0, d_ac * math.sin(th_a), d_bc * math.sin(th_b)]
    ucn, uce = sum(uN) / 3.0, sum(uE) / 3.0
    c_norm = math.hypot(est.pN[0], est.pE[0])
    phi = math.atan2(est.pE[0], est.pN[0]) if c_norm > 0.10 else 0.0
    c_phi, s_phi = math.cos(phi), math.sin(phi)
    for i in range(3):
        un_c = uN[i] - ucn
        ue_c = uE[i] - uce
        r_n = c_phi * un_c - s_phi * ue_c
        r_e = s_phi * un_c + c_phi * ue_c
        est.pN[i] = (1.0 - UWB_BLEND_ALPHA) * est.pN[i] + UWB_BLEND_ALPHA * r_n
        est.pE[i] = (1.0 - UWB_BLEND_ALPHA) * est.pE[i] + UWB_BLEND_ALPHA * r_e


def compute_cmd(idx, est: TriEst, vx_m, vy_m, z_corr, st: RampState, slung_en, m_load, l_tether, m_drone, use_rad_ff=True):
    z_self = z_corr[idx]
    z_cons = sum(z_corr[j] - z_self for j in range(3) if j != idx)
    vz_up = clamp(HEIGHT_KP * (st.z - z_self) + HEIGHT_CONS_K * z_cons, -HEIGHT_V_MAX, HEIGHT_V_MAX)
    if z_self >= CEILING_Z and vz_up > 0.0:
        vz_up = 0.0

    rN, rE = est.pN[idx], est.pE[idx]
    rn = math.hypot(rN, rE)
    uRN, uRE = (rN / rn, rE / rn) if rn > 0.10 else (NOM_DIR_N[idx], NOM_DIR_E[idx])

    vN = st.v_n - st.omega * rE + (st.dL_dt / SQRT3) * uRN
    vE = st.v_e + st.omega * rN + (st.dL_dt / SQRT3) * uRE
    aN = st.a_n - (st.omega**2) * rN - st.alpha * rE
    aE = st.a_e - (st.omega**2) * rE + st.alpha * rN

    vcN = vcE = 0.0
    if est.uwb_valid:
        for j in range(3):
            if j == idx:
                continue
            dN, dE = est.pN[j] - rN, est.pE[j] - rE
            d = math.hypot(dN, dE)
            if d < 0.20:
                continue
            uN, uE = dN / d, dE / d
            err = d - st.L
            err_eff = (err - EDGE_DEADBAND_M) if err > EDGE_DEADBAND_M else ((err + EDGE_DEADBAND_M) if err < -EDGE_DEADBAND_M else 0.0)
            v_rel = (vx_m[j] - vx_m[idx]) * uN + (vy_m[j] - vy_m[idx]) * uE
            pull = SPRING_KP * err_eff + SPRING_KD * v_rel
            vcN += pull * uN
            vcE += pull * uE
        cn = math.hypot(vcN, vcE)
        if cn > SPRING_V_MAX and cn > 1e-6:
            vcN *= SPRING_V_MAX / cn
            vcE *= SPRING_V_MAX / cn
    vN += vcN
    vE += vcE

    if slung_en and use_rad_ff and m_load > 0.01 and l_tether > 0.30 and m_drone > 0.10:
        R = st.L / SQRT3
        sin_t = clamp(R / l_tether, 0.0, SIN_THETA_MAX)
        tan_t = sin_t / math.sqrt(max(0.10, 1.0 - sin_t**2))
        a_rad = (m_load / (3.0 * m_drone)) * G * tan_t
        aN += a_rad * uRN
        aE += a_rad * uRE

    vn = math.hypot(vN, vE)
    if vn > VEL_XY_MAX:
        vN *= VEL_XY_MAX / vn
        vE *= VEL_XY_MAX / vn
    an = math.hypot(aN, aE)
    if an > ACC_XY_MAX:
        aN *= ACC_XY_MAX / an
        aE *= ACC_XY_MAX / an
    return vN, vE, vz_up, aN, aE


def run_scenario(name, duration_s, profile_fn, init_L=1.00, z0_errs=(0.03, -0.02, 0.01),
                 slung_en=False, m_load=0.60, l_tether=1.15, m_drone=1.20, use_rad_ff=True,
                 uwb_noise=0.015, seed=42):
    rng = random.Random(seed)
    dt_sim = 0.0025   # 2.5 ms physics step (models exact ESP-NOW air delay!)
    ctrl_div = 8      # 50 Hz controller (20 ms)
    R0 = init_L / SQRT3
    # True positions (N, E, Z_up) and velocities
    z_init = 1.00 if not slung_en else (0.50 + math.sqrt(max(0.01, l_tether**2 - R0**2)))
    pN = [R0 * NOM_DIR_N[i] for i in range(3)]
    pE = [R0 * NOM_DIR_E[i] for i in range(3)]
    pZ = [z_init + z0_errs[i] for i in range(3)]
    vN = [0.0, 0.0, 0.0]
    vE = [0.0, 0.0, 0.0]
    vZ = [0.0, 0.0, 0.0]
    # Slung load at central swivel directly below centroid
    lpN, lpE = 0.0, 0.0
    lpZ = z_init - math.sqrt(max(0.01, l_tether**2 - R0**2))
    lvN = lvE = lvZ = 0.0

    ramp = RampState(L=init_L, z=z_init)
    est = TriEst()
    reset_tri(est, init_L)

    pending_cmds = [(0.0, 0.0, 0.0, 0.0, 0.0)] * 3
    active_cmds = [(0.0, 0.0, 0.0, 0.0, 0.0)] * 3
    max_edge_err = 0.0
    max_z_spread = 0.0
    max_payload_z_drift = 0.0
    lpZ_ref = lpZ
    chirality_ok = True
    mean_edge_end = init_L
    max_swing_deg = 0.0

    tau_v = 0.16      # ArduCopter first-order velocity response (~160 ms)
    ff_gain = 1.0     # ArduCopter accel FF directly produces m_drone * a_ff lateral thrust
    k_rope = 180.0    # elastic rope stiffness (N/m) for tension solver
    c_rope = 14.0     # rope damping

    steps = int(duration_s / dt_sim)
    for k in range(steps):
        t = k * dt_sim
        if k % ctrl_div == 0:
            vn_d, ve_d, om_d, L_d, z_base = profile_fn(t)
            step_ramp(ramp, vn_d, ve_d, om_d, L_d, z_base, slung_en, l_tether, ctrl_div * dt_sim)

            def dist(i, j):
                return math.hypot(pN[i] - pN[j], pE[i] - pE[j])

            d_ca = dist(0, 1) + rng.gauss(0.0, uwb_noise)
            d_cb = dist(0, 2) + rng.gauss(0.0, uwb_noise)
            d_ab = dist(1, 2) + rng.gauss(0.0, uwb_noise)
            update_tri(est, vN, vE, d_ab, d_ca, d_cb, ctrl_div * dt_sim)
            pending_cmds = [
                compute_cmd(i, est, vN, vE, pZ, ramp, slung_en, m_load, l_tether, m_drone, use_rad_ff)
                for i in range(3)
            ]
        # Model 2.5 ms ESP-NOW air latency -> commands apply on next 2.5 ms tick
        if k % ctrl_div == 1:
            active_cmds = pending_cmds

        # Tether tension forces (pull load up, pull drones inward & down)
        f_load_N = f_load_E = 0.0
        f_load_Z = -m_load * G
        f_dr_N = [0.0, 0.0, 0.0]
        f_dr_E = [0.0, 0.0, 0.0]
        f_dr_Z = [0.0, 0.0, 0.0]
        if slung_en:
            for i in range(3):
                dx, dy, dz = pN[i] - lpN, pE[i] - lpE, pZ[i] - lpZ
                dist_l = math.sqrt(dx*dx + dy*dy + dz*dz)
                if dist_l > l_tether:
                    ux, uy, uz = dx / dist_l, dy / dist_l, dz / dist_l
                    rel_v = (vN[i] - lvN)*ux + (vE[i] - lvE)*uy + (vZ[i] - lvZ)*uz
                    T = max(0.0, k_rope * (dist_l - l_tether) + c_rope * rel_v)
                    f_load_N += T * ux; f_load_E += T * uy; f_load_Z += T * uz
                    f_dr_N[i] -= T * ux; f_dr_E[i] -= T * uy; f_dr_Z[i] -= T * uz
            # Load integration
            lvN += (f_load_N / m_load - 0.8 * lvN) * dt_sim
            lvE += (f_load_E / m_load - 0.8 * lvE) * dt_sim
            lvZ += (f_load_Z / m_load - 0.8 * lvZ) * dt_sim
            lpN += lvN * dt_sim; lpE += lvE * dt_sim; lpZ += lvZ * dt_sim

        for i in range(3):
            vNc, vEc, vZc, aNc, aEc = active_cmds[i]
            # Drone velocity response + disturbance from tether force
            # With rad FF, ArduCopter tilts to counter rope inward pull directly
            ax_d = (vNc - vN[i]) / tau_v + ff_gain * aNc + f_dr_N[i] / m_drone
            ay_d = (vEc - vE[i]) / tau_v + ff_gain * aEc + f_dr_E[i] / m_drone
            # Z controller absorbs static weight when slung_en (hover thrust trim)
            z_ff = (m_load * G / 3.0) if slung_en else 0.0
            az_d = (vZc - vZ[i]) / tau_v + (f_dr_Z[i] + z_ff) / m_drone
            vN[i] += ax_d * dt_sim; vE[i] += ay_d * dt_sim; vZ[i] += az_d * dt_sim
            pN[i] += vN[i] * dt_sim; pE[i] += vE[i] * dt_sim; pZ[i] += vZ[i] * dt_sim

        if t >= 1.5:
            e_ca = math.hypot(pN[0] - pN[1], pE[0] - pE[1])
            e_cb = math.hypot(pN[0] - pN[2], pE[0] - pE[2])
            e_ab = math.hypot(pN[1] - pN[2], pE[1] - pE[2])
            max_edge_err = max(max_edge_err, abs(e_ca - ramp.L), abs(e_cb - ramp.L), abs(e_ab - ramp.L))
            max_z_spread = max(max_z_spread, max(pZ) - min(pZ))
            # Check CW chirality C -> A -> B: cross((A-C), (B-C)) in (N, E)
            v1n, v1e = pN[1] - pN[0], pE[1] - pE[0]
            v2n, v2e = pN[2] - pN[0], pE[2] - pE[0]
            # (-1, +0.866) x (-1, -0.866) = +1.732 > 0
            if (v1n * v2e - v1e * v2n) <= 0.0:
                chirality_ok = False
            if slung_en:
                cn, ce = sum(pN)/3.0, sum(pE)/3.0
                swing = math.degrees(math.atan2(math.hypot(lpN - cn, lpE - ce), max(0.1, sum(pZ)/3.0 - lpZ)))
                max_swing_deg = max(max_swing_deg, swing)
                max_payload_z_drift = max(max_payload_z_drift, abs(lpZ - lpZ_ref))
            if t >= duration_s - 0.5:
                mean_edge_end = (e_ca + e_cb + e_ab) / 3.0

    return {
        "name": name,
        "max_edge_err": max_edge_err,
        "final_z_spread": max(pZ) - min(pZ),
        "max_z_spread": max_z_spread,
        "chirality_ok": chirality_ok,
        "mean_edge_end": mean_edge_end,
        "max_swing_deg": max_swing_deg,
        "max_payload_z_drift": max_payload_z_drift,
    }


def main():
    results = []
    # 1. LiDAR consensus convergence from uneven initial offsets
    r1 = run_scenario("1_lidar_consensus", 4.0,
                      lambda t: (0.0, 0.0, 0.0, 1.00, 1.00),
                      z0_errs=(0.08, -0.06, 0.03))
    results.append((r1, r1["final_z_spread"] < 0.02))

    # 2. Synchronized translation with 2.5 ms ESP-NOW air latency
    r2 = run_scenario("2_sync_translation", 6.0,
                      lambda t: (0.8 if 1.0 <= t < 3.5 else 0.0, 0.5 if 2.0 <= t < 4.5 else 0.0, 0.0, 1.00, 1.00))
    results.append((r2, r2["max_edge_err"] < 0.05 and r2["chirality_ok"]))

    # 3. Fixed-heading CW orbit (0.45 rad/s) preserving chirality
    r3 = run_scenario("3_fixed_heading_orbit", 8.0,
                      lambda t: (0.0, 0.0, 0.45, 1.00, 1.00))
    results.append((r3, r3["max_edge_err"] < 0.06 and r3["chirality_ok"]))

    # 4. Synchronized scaling with tether height coupling (payload z stays constant)
    def scale_prof(t):
        if t < 1.5: return (0.0, 0.0, 0.0, 1.00, 0.50)
        if t < 4.5: return (0.0, 0.0, 0.0, 1.30, 0.50)
        return (0.0, 0.0, 0.0, 1.00, 0.50)

    r4 = run_scenario("4_scale_height_coupled", 8.0, scale_prof, slung_en=True, use_rad_ff=True)
    results.append((r4, r4["max_payload_z_drift"] < 0.08 and r4["chirality_ok"]))

    # 5. Slung-load radial FF ON vs OFF comparison
    r5_off = run_scenario("5a_slung_ff_OFF", 6.0,
                          lambda t: (0.0, 0.0, 0.0, 1.00, 0.50),
                          slung_en=True, use_rad_ff=False)
    r5_on = run_scenario("5b_slung_ff_ON", 6.0,
                         lambda t: (0.0, 0.0, 0.0, 1.00, 0.50),
                         slung_en=True, use_rad_ff=True)
    shrink_off = abs(1.00 - r5_off["mean_edge_end"])
    shrink_on = abs(1.00 - r5_on["mean_edge_end"])
    results.append((r5_on, shrink_on < shrink_off and r5_on["max_swing_deg"] < 8.0))

    all_pass = True
    for r, ok in results:
        tag = "PASS" if ok else "FAIL"
        print(f"[{tag}] {r['name']:24s} | max_edge_err={r['max_edge_err']:.3f}m | z_end={r['final_z_spread']:.3f}m | chir={r['chirality_ok']} | edge_end={r['mean_edge_end']:.3f}m | swing={r['max_swing_deg']:.1f}deg | pz_drift={r['max_payload_z_drift']:.3f}m")
        if not ok:
            all_pass = False
    print(f"Slung-load shrink comparison: OFF={shrink_off:.3f}m (end={r5_off['mean_edge_end']:.3f}m) vs ON={shrink_on:.3f}m (end={r5_on['mean_edge_end']:.3f}m)")
    raise SystemExit(0 if all_pass else 1)


if __name__ == "__main__":
    main()
