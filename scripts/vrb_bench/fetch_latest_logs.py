import os, struct, time, sys
from pymavlink import mavutil

OUT_DIR = r"C:\Users\j1080\.gemini\antigravity\brain\259e4640-076f-4e32-be63-0fbee7aa301e\scratch"

OP_TERMINATE = 1
OP_OPEN_RO = 4
OP_READ = 5
OP_LIST_DIR = 3
OP_BURST_READ = 15
OP_ACK = 128
OP_NAK = 129

def ftp_pack(seq, session, opcode, size, req_op, burst_complete, offset, data=b""):
    hdr = struct.pack("<HBBBBBB I", seq & 0xFFFF, session & 0xFF, opcode & 0xFF,
                      len(data), req_op & 0xFF, burst_complete & 0xFF, 0, offset & 0xFFFFFFFF)
    payload = hdr + data
    payload = payload.ljust(251, b"\x00")
    return payload

def ftp_unpack(payload):
    b = bytes(payload)
    seq, session, opcode, size, req_op, burst_complete, pad, offset = struct.unpack("<HBBBBBB I", b[:12])
    return seq, session, opcode, size, req_op, burst_complete, offset, b[12:12+size]

def send_ftp(m, seq, session, opcode, req_op, offset, data=b""):
    pl = ftp_pack(seq, session, opcode, len(data), req_op, 0, offset, data)
    m.mav.file_transfer_protocol_send(0, m.target_system, 1, pl)

def list_dir(m, path):
    seq = 10
    offset = 0
    entries = []
    while True:
        send_ftp(m, seq, 0, OP_LIST_DIR, 0, offset, path.encode("ascii"))
        want = (seq + 1) & 0xFFFF
        seq = (seq + 2) & 0xFFFF
        t0 = time.time()
        got = False
        while time.time() - t0 < 2.5:
            msg = m.recv_match(type="FILE_TRANSFER_PROTOCOL", blocking=True, timeout=0.3)
            if not msg: continue
            rseq, rsess, rop, rsz, rreq, rbc, roff, rdata = ftp_unpack(msg.payload)
            if rseq != want: continue
            if rop == OP_NAK:
                return entries
            if rop == OP_ACK:
                parts = rdata.split(b"\x00")
                cnt = 0
                for p in parts:
                    if not p: continue
                    s = p.decode("ascii", errors="replace")
                    entries.append(s)
                    cnt += 1
                if cnt == 0:
                    return entries
                offset += cnt
                got = True
                break
        if not got:
            return entries

def download_file(m, remote_path, local_path):
    t_start = time.time()
    seq = 100
    # Open RO
    send_ftp(m, seq, 0, OP_OPEN_RO, 0, 0, remote_path.encode("ascii"))
    want = (seq + 1) & 0xFFFF
    seq = (seq + 2) & 0xFFFF
    sess = None
    fsize = 0
    t0 = time.time()
    while time.time() - t0 < 3.0:
        msg = m.recv_match(type="FILE_TRANSFER_PROTOCOL", blocking=True, timeout=0.3)
        if not msg: continue
        rseq, rsess, rop, rsz, rreq, rbc, roff, rdata = ftp_unpack(msg.payload)
        if rseq != want: continue
        if rop == OP_NAK:
            print(f"  OPEN NAK {remote_path}: err={rdata[:2]}")
            return False
        if rop == OP_ACK and rsz >= 4:
            sess = rsess
            fsize = struct.unpack("<I", rdata[:4])[0]
            break
    if sess is None:
        print(f"  OPEN TIMEOUT {remote_path}")
        return False
    print(f"  OPEN {remote_path}: session={sess} size={fsize:,} B")

    buf = bytearray(fsize)
    received = 0
    offset = 0
    # Use burst read with gap recovery
    while offset < fsize:
        send_ftp(m, seq, sess, OP_BURST_READ, 0, offset)
        seq = (seq + 2) & 0xFFFF
        last_rx = time.time()
        burst_end = False
        while time.time() - last_rx < 1.0:
            msg = m.recv_match(type="FILE_TRANSFER_PROTOCOL", blocking=True, timeout=0.25)
            if not msg: continue
            rseq, rsess, rop, rsz, rreq, rbc, roff, rdata = ftp_unpack(msg.payload)
            if rsess != sess: continue
            last_rx = time.time()
            if rop == OP_NAK:
                # EOF or error
                burst_end = True
                offset = max(offset, received)
                break
            if rop == OP_ACK and rsz > 0:
                if roff == offset:
                    end = min(fsize, roff + rsz)
                    buf[roff:end] = rdata[:end - roff]
                    offset = end
                    received = max(received, offset)
                elif roff > offset:
                    # Gap: restart burst from offset
                    break
                if rbc == 1:
                    burst_end = True
                    break
        if offset >= fsize:
            break
        if not burst_end and offset == received and time.time() - last_rx >= 1.0:
            # Try single read fallback
            send_ftp(m, seq, sess, OP_READ, 0, offset)
            want = (seq + 1) & 0xFFFF
            seq = (seq + 2) & 0xFFFF
            t1 = time.time()
            prog = False
            while time.time() - t1 < 1.0:
                msg = m.recv_match(type="FILE_TRANSFER_PROTOCOL", blocking=True, timeout=0.2)
                if not msg: continue
                rseq, rsess, rop, rsz, rreq, rbc, roff, rdata = ftp_unpack(msg.payload)
                if rsess == sess and rseq == want and rop == OP_ACK and rsz > 0 and roff == offset:
                    end = min(fsize, roff + rsz)
                    buf[roff:end] = rdata[:end - roff]
                    offset = end
                    received = max(received, offset)
                    prog = True
                    break
            if not prog:
                print(f"  STALLED at {offset}/{fsize}")
                break

    # Terminate
    send_ftp(m, seq, sess, OP_TERMINATE, 0, 0)
    dt = max(1e-3, time.time() - t_start)
    with open(local_path, "wb") as f:
        f.write(buf[:offset])
    print(f"  SAVED {local_path}: {offset:,}/{fsize:,} B in {dt:.1f}s ({offset/1024.0/dt:.1f} KB/s)")
    return offset == fsize

def process_fc(label, port):
    print(f"\n=== {label} ({port}) ===")
    m = mavutil.mavlink_connection(port, baud=115200)
    hb = m.wait_heartbeat(timeout=4)
    if not hb:
        print("  NO HEARTBEAT")
        m.close()
        return
    print(f"  HB sys={m.target_system} comp={m.target_component}")
    entries = list_dir(m, "/APM/LOGS")
    files = []
    for e in entries:
        if e.startswith("F"):
            name_sz = e[1:].split("\t")
            if len(name_sz) >= 2 and name_sz[0].endswith(".BIN"):
                files.append((name_sz[0], int(name_sz[1])))
    files.sort()
    print(f"  Total BIN logs: {len(files)} | Last 4: {files[-4:]}")
    for fn, sz in files[-2:]:
        # Skip if already downloaded with exact same size
        out_name = f"new_{label}_{fn}"
        out_path = os.path.join(OUT_DIR, out_name)
        if os.path.exists(out_path) and os.path.getsize(out_path) == sz:
            print(f"  SKIP {out_name} (already {sz:,} B)")
            continue
        if sz < 50000:
            print(f"  SKIP tiny {fn} ({sz} B)")
            continue
        download_file(m, f"/APM/LOGS/{fn}", out_path)
    m.close()

targets = sys.argv[1:] if len(sys.argv) > 1 else ["A:COM16", "B:COM17", "C:COM19"]
for t in targets:
    lbl, prt = t.split(":")
    process_fc(lbl, prt)
    time.sleep(0.3)
