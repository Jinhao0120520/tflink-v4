import time, json, serial


def sample_s3(port, wait_s=1.2):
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
        for c in ("GET_CAM_CAL", "STATUS", "VRB_STATUS", "UWB_TRI"):
            s.write((c + "\n").encode("ascii"))
            time.sleep(0.12)
        seen = {}
        t0 = time.time()
        while time.time() - t0 < 2.0 and len(seen) < 4:
            ln = s.readline().decode("utf-8", "replace").strip()
            if ln.startswith("{"):
                try:
                    d = json.loads(ln)
                    if d.get("type") in ("cam_cal", "dual_swarm", "vrb_status", "uwb_tri"):
                        seen[d["type"]] = d
                except Exception:
                    pass
        time.sleep(wait_s)
        s.reset_input_buffer()
        s.write(b"STATUS\n")
        ds2 = None
        t1 = time.time()
        while time.time() - t1 < 1.2:
            ln = s.readline().decode("utf-8", "replace").strip()
            if ln.startswith("{"):
                try:
                    d = json.loads(ln)
                    if d.get("type") == "dual_swarm":
                        ds2 = d
                        break
                except Exception:
                    pass
        return seen, ds2
    finally:
        s.close()


def main():
    all_ok = True
    for lbl, port, exp_node, exp_fc, exp_focal, exp_sck in (
        ("A", "COM10", 5, 2, 100.0, 7),
        ("B", "COM22", 6, 1, 104.0, 7),
        ("C", "COM14", 7, 1, 180.0, 3),
    ):
        seen, ds2 = sample_s3(port, 1.0)
        cc = seen.get("cam_cal", {})
        ds = seen.get("dual_swarm", {})
        vs = seen.get("vrb_status", {})
        ut = seen.get("uwb_tri", {})
        d1 = ds.get("esp_rx_dbg", [0, 0, 0, 0])
        d2 = ds2.get("esp_rx_dbg", [0, 0, 0, 0]) if ds2 else [0, 0, 0, 0]
        rx_delta = (ds2.get("esp_rx", 0) - ds.get("esp_rx", 0)) if ds2 else 0
        dh = d2[1] - d1[1]
        dl = d2[2] - d1[2]
        ok = (
            ds.get("uwb_node") == exp_node
            and ds.get("fc_sys") == exp_fc
            and ds.get("uwb_ok") is True
            and ds.get("cam") == "running"
            and ds.get("uwb_sck") == exp_sck
            and abs(float(cc.get("focal", -1)) - exp_focal) < 0.05
            and rx_delta > 0
            and dh == 0
            and dl == 0
            and ds.get("peer_age_ms", 9999) < 200
            and vs.get("vrb_en") is False
            and vs.get("uwb_trim") is True
        )
        if not ok:
            all_ok = False
        print(f"=== {lbl} ({port}) -> {'PASS' if ok else 'CHECK'} ===", flush=True)
        print(f"  cam_cal: focal={cc.get('focal')} custom={cc.get('custom_focal')} yaw={cc.get('yaw_deg')} lx={cc.get('lx_m')} ly={cc.get('ly_m')}", flush=True)
        print(f"  status : role={ds.get('role')} node={ds.get('uwb_node')} cam={ds.get('cam')} qual={ds.get('qual')} fc_sys={ds.get('fc_sys')} uwb_ok={ds.get('uwb_ok')} antd={ds.get('ant_delay')}({ds.get('ant_src')}) sck={ds.get('uwb_sck')} peer_age={ds.get('peer_age_ms')}ms esp_rx={ds.get('esp_rx')}(+{rx_delta}) drop_hdr_d={dh} drop_len_d={dl} vis_valid={ds.get('vis_valid')}", flush=True)
        print(f"  vrb    : vrb_en={vs.get('vrb_en')} uwb_trim={vs.get('uwb_trim')} focal={vs.get('focal')} arm_mask={vs.get('arm_mask')}", flush=True)
        print(f"  uwb_tri: ab={ut.get('ab_filt')} ac={ut.get('ac_filt')} bc={ut.get('bc_filt')} ddb={ut.get('ddb')} ok_cnt={ut.get('ok_cnt')}", flush=True)
        time.sleep(0.4)
    print("CROSS_LINK_CHECK:", "PASS" if all_ok else "CHECK_REQUIRED", flush=True)


if __name__ == "__main__":
    main()
