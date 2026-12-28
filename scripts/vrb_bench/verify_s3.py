import sys, time, json, serial


def query_s3(port, pre_cmds=None):
    s = serial.Serial()
    s.port = port
    s.baudrate = 115200
    s.timeout = 0.25
    s.dtr = False
    s.rts = False
    s.open()
    try:
        time.sleep(0.2)
        s.reset_input_buffer()
        if pre_cmds:
            for c in pre_cmds:
                s.write((c + "\n").encode("ascii"))
                time.sleep(0.35)
        for c in ("GET_CAM_CAL", "STATUS", "VRB_STATUS", "UWB_TRI"):
            s.write((c + "\n").encode("ascii"))
            time.sleep(0.15)
        t0 = time.time()
        seen = {}
        while time.time() - t0 < 2.2:
            ln = s.readline().decode("utf-8", "replace").strip()
            if ln.startswith("{"):
                try:
                    d = json.loads(ln)
                    t = d.get("type")
                    if t in ("cam_cal", "dual_swarm", "vrb_status", "uwb_tri"):
                        seen[t] = ln
                except Exception:
                    pass
            if len(seen) >= 4:
                break
        return seen
    finally:
        s.close()


def main():
    mode = sys.argv[1]
    if mode == "A":
        time.sleep(3.0)
        res = query_s3("COM10", ["SET_CAM_CAL 100.0 -3.93 0.0890 -0.0190"])
    elif mode == "B":
        time.sleep(3.0)
        res = query_s3("COM22")
    elif mode == "C":
        time.sleep(3.0)
        res = query_s3("COM14")
    elif mode == "CHECK":
        for lbl, port in (("A", "COM10"), ("B", "COM22"), ("C", "COM14")):
            print(f"=== CROSS-CHECK {lbl} ({port}) ===", flush=True)
            res = query_s3(port)
            for k in ("cam_cal", "dual_swarm", "vrb_status", "uwb_tri"):
                print(f"  {lbl}_{k}: {res.get(k, 'MISSING')}", flush=True)
            time.sleep(0.4)
        return
    else:
        raise ValueError(mode)
    for k in ("cam_cal", "dual_swarm", "vrb_status", "uwb_tri"):
        print(f"{mode}_{k}: {res.get(k, 'MISSING')}", flush=True)


if __name__ == "__main__":
    main()
