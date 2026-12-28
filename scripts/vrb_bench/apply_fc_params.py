import time
from pymavlink import mavutil

TARGETS = [
    ("A", "COM16", {"GUID_OPTIONS": 4.0, "LOIT_BRK_ACC_M": 1.8, "LOIT_BRK_DELAY": 0.15, "EK3_FLOW_DELAY": 60.0}),
    ("B", "COM17", {"GUID_OPTIONS": 4.0, "LOIT_BRK_ACC_M": 1.8, "LOIT_BRK_DELAY": 0.15}),
    ("C", "COM19", {"GUID_OPTIONS": 4.0, "LOIT_BRK_ACC_M": 1.8, "LOIT_BRK_DELAY": 0.15, "AHRS_TRIM_X": -0.017}),
]


def read_param(m, name, timeout=2.0):
    m.mav.param_request_read_send(m.target_system, m.target_component, name.encode("ascii"), -1)
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
        if not msg:
            continue
        pid = msg.param_id.rstrip("\x00") if isinstance(msg.param_id, str) else msg.param_id.decode("utf-8", "ignore").rstrip("\x00")
        if pid == name:
            return float(msg.param_value), int(msg.param_type)
    return None, None


def main():
    all_ok = True
    for lbl, port, updates in TARGETS:
        print(f"=== FC {lbl} ({port}) ===", flush=True)
        m = mavutil.mavlink_connection(port, baud=115200)
        try:
            hb = None
            t0 = time.time()
            while time.time() - t0 < 6.0:
                msg = m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.4)
                if msg and msg.autopilot == 3:
                    hb = msg
                    m.target_system = msg.get_srcSystem()
                    m.target_component = msg.get_srcComponent()
                    break
            if not hb:
                print(f"  FAIL: no heartbeat on {port}", flush=True)
                all_ok = False
                continue
            if hb.base_mode & 0x80:
                print(f"  ABORT: FC {lbl} is ARMED!", flush=True)
                all_ok = False
                continue
            print(f"  HB sys={m.target_system} mode={hb.custom_mode} disarmed=OK", flush=True)

            ptypes = {}
            for k in updates:
                val, ptype = read_param(m, k)
                print(f"  BEFORE {k}={val} (type={ptype})", flush=True)
                ptypes[k] = ptype if ptype is not None else mavutil.mavlink.MAV_PARAM_TYPE_REAL32

            for k, target_val in updates.items():
                m.mav.param_set_send(m.target_system, m.target_component, k.encode("ascii"), float(target_val), ptypes[k])
                t1 = time.time()
                while time.time() - t1 < 2.0:
                    msg = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
                    if not msg:
                        continue
                    pid = msg.param_id.rstrip("\x00") if isinstance(msg.param_id, str) else msg.param_id.decode("utf-8", "ignore").rstrip("\x00")
                    if pid == k:
                        break
                time.sleep(0.1)

            time.sleep(0.35)
            for k, target_val in updates.items():
                val, _ = read_param(m, k)
                ok = (val is not None) and (abs(val - target_val) <= 1e-4)
                if not ok:
                    all_ok = False
                status = "OK" if ok else "MISMATCH"
                print(f"  VERIFY {k}={val} (expect {target_val}) -> {status}", flush=True)
        finally:
            m.close()
            time.sleep(0.5)

    print("OVERALL_FC_PARAMS:", "PASS" if all_ok else "FAIL", flush=True)
    if not all_ok:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
