#!/usr/bin/env python3
"""Helper CLI for configuring and verifying SparkNavi Blue2 <-> XIAO ESP32-S3 Mission Planner Telemetry Radio."""
import argparse
import socket
import struct
import sys
import time


def open_serial(port: str, baud: int = 115200, timeout: float = 0.5):
    import serial
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = timeout
    ser.dtr = True
    ser.rts = False
    ser.open()
    return ser


def monitor_usb(port: str, set_wifi: tuple[str, str] | None, set_baud: str | None, duration: float) -> int:
    ser = open_serial(port, 115200, timeout=0.3)
    try:
        time.sleep(0.2)
        ser.reset_input_buffer()
        if set_baud:
            cmd = f"BAUD {set_baud}\r\n".encode("utf-8")
            ser.write(cmd)
            time.sleep(0.3)
        if set_wifi:
            ssid, password = set_wifi
            cmd = f"WIFI {ssid} {password}\r\n".encode("utf-8")
            ser.write(cmd)
            time.sleep(0.3)
        ser.write(b"STATUS\r\n")
        t0 = time.time()
        while time.time() - t0 < duration:
            chunk = ser.read(1024)
            if chunk:
                sys.stdout.write(chunk.decode("utf-8", errors="replace"))
                sys.stdout.flush()
    finally:
        ser.close()
    return 0


def verify_tcp_mavlink(host: str, port: int = 5760, timeout: float = 5.0) -> int:
    print(f"[VERIFY] Connecting TCP to {host}:{port} ...")
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.settimeout(0.5)
        buf = bytearray()
        t0 = time.time()
        frames = 0
        while time.time() - t0 < timeout:
            try:
                data = sock.recv(2048)
                if not data:
                    break
                buf.extend(data)
            except socket.timeout:
                pass
            # Scan for MAVLink v2 (0xFD) or v1 (0xFE)
            i = 0
            while i < len(buf):
                if buf[i] == 0xFD and i + 12 <= len(buf):
                    plen = buf[i + 1]
                    flen = 12 + plen + (13 if (buf[i + 2] & 1) else 0)
                    if i + flen <= len(buf):
                        msgid = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
                        sysid, compid = buf[i + 5], buf[i + 6]
                        frames += 1
                        print(f"  [MAVLink2] sys={sysid} comp={compid} msgid={msgid} len={flen}")
                        del buf[: i + flen]
                        i = 0
                        if frames >= 5:
                            print(f"[PASS] Verified {frames} live MAVLink frames over TCP {host}:{port}!")
                            return 0
                        continue
                elif buf[i] == 0xFE and i + 8 <= len(buf):
                    plen = buf[i + 1]
                    flen = 8 + plen
                    if i + flen <= len(buf):
                        msgid = buf[i + 5]
                        sysid, compid = buf[i + 3], buf[i + 4]
                        frames += 1
                        print(f"  [MAVLink1] sys={sysid} comp={compid} msgid={msgid} len={flen}")
                        del buf[: i + flen]
                        i = 0
                        if frames >= 5:
                            print(f"[PASS] Verified {frames} live MAVLink frames over TCP {host}:{port}!")
                            return 0
                        continue
                i += 1
        print(f"[WARN] Received {len(buf)} bytes, {frames} complete MAVLink frames within {timeout}s.")
        return 0 if frames > 0 else 1


def main() -> int:
    parser = argparse.ArgumentParser(description="SparkNavi Blue2 <-> XIAO S3 Telemetry Radio Tool")
    parser.add_argument("--port", default="COM36", help="XIAO ESP32-S3 USB COM port (default: COM36)")
    parser.add_argument("--set-wifi", nargs=2, metavar=("SSID", "PASSWORD"), help="Save 2.4GHz Wi-Fi SSID & password to S3 NVS")
    parser.add_argument("--set-baud", choices=["AUTO", "57600", "115200", "921600"], help="Configure TELEM1 UART baud")
    parser.add_argument("--duration", type=float, default=4.0, help="Seconds to listen on USB status output")
    parser.add_argument("--verify-tcp", metavar="HOST", help="Verify live MAVLink TCP stream (port 5760)")
    parser.add_argument("--tcp-port", type=int, default=5760, help="TCP port for --verify-tcp (default: 5760)")
    args = parser.parse_args()

    if args.verify_tcp:
        return verify_tcp_mavlink(args.verify_tcp, args.tcp_port)
    return monitor_usb(args.port, tuple(args.set_wifi) if args.set_wifi else None, args.set_baud, args.duration)


if __name__ == "__main__":
    raise SystemExit(main())
