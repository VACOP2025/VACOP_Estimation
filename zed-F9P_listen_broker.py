#!/usr/bin/env python3
# pip install pyserial pyubx2
# sudo apt install -y ros-humble-rclpy ros-humble-sensor-msgs ros-humble-diagnostic-msgs

import time
import serial
import socket
import base64
import threading
from typing import Optional

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import NavSatFix, NavSatStatus
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

from pyubx2 import UBXReader, UBX_PROTOCOL, NMEA_PROTOCOL


# =========================
# NTRIP (RTK corrections)
# =========================
NTRIP_CASTER = "caster.centipede.fr"
NTRIP_PORT = 2101
NTRIP_MOUNTPOINT = "ENFA"
NTRIP_USER = ""
NTRIP_PASS = ""
NTRIP_SEND_GGA = True
NTRIP_GGA_PERIOD_SEC = 5.0

SER_LOCK = threading.Lock()

# =========================
# GNSS
# =========================
GNSS_PORT = "/dev/ttyACM1"
GNSS_BAUD = 115200

# =========================
# ROS2
# =========================
TOPIC_FIX = "/vacop/gnss/fix"
TOPIC_STATUS = "/vacop/gnss/status"

FRAME_ID = "gnss"
PUBLISH_HZ = 10.0
SERIAL_POLL_SEC = 0.1      
STATUS_EVERY_SEC = 2.0

# On considère les données "fraîches" si on a eu un NAV-PVT dans les X secondes
FRESH_PVT_MAX_AGE_SEC = 1.0


def classify_solution(fix_type: Optional[int], carr_soln: Optional[int]) -> str:
    if fix_type is None:
        return "UNKNOWN"
    if fix_type < 2:
        return "NO_FIX"
    if carr_soln == 2:
        return "RTK_FIXED"
    if carr_soln == 1:
        return "RTK_FLOAT"
    if fix_type == 3:
        return "FIX_3D"
    if fix_type == 2:
        return "FIX_2D"
    return "UNKNOWN"


def safe_int(x):
    try:
        return int(x) if x is not None else None
    except Exception:
        return None


def safe_float(x):
    try:
        return float(x) if x is not None else None
    except Exception:
        return None


def coords_ok(lat, lon):
    if lat is None or lon is None:
        return False
    return (-90.0 <= lat <= 90.0) and (-180.0 <= lon <= 180.0)


def nmea_checksum(sentence_no_dollar: str) -> str:
    c = 0
    for ch in sentence_no_dollar:
        c ^= ord(ch)
    return f"{c:02X}"


def deg_to_nmea(deg: float, is_lat: bool):
    absd = abs(deg)
    d = int(absd)
    m = (absd - d) * 60.0
    if is_lat:
        return f"{d:02d}{m:07.4f}", ("N" if deg >= 0 else "S")
    else:
        return f"{d:03d}{m:07.4f}", ("E" if deg >= 0 else "W")


def build_gga(lat, lon, alt_m, fix_quality=1, num_sats=12, hdop=0.9):
    t = time.gmtime()
    hhmmss = f"{t.tm_hour:02d}{t.tm_min:02d}{t.tm_sec:02d}"
    latf, latH = deg_to_nmea(lat, True)
    lonf, lonH = deg_to_nmea(lon, False)
    alt = alt_m if alt_m is not None else 0.0
    body = f"GPGGA,{hhmmss}.00,{latf},{latH},{lonf},{lonH},{fix_quality},{num_sats:02d},{hdop:.1f},{alt:.3f},M,0.0,M,,"
    cs = nmea_checksum(body)
    return f"${body}*{cs}\r\n".encode("ascii")


def ntrip_thread_fn(ser: serial.Serial, shared, log_fn):
    while True:
        try:
            s = socket.create_connection((NTRIP_CASTER, NTRIP_PORT), timeout=10)

            auth = ""
            if NTRIP_USER or NTRIP_PASS:
                token = base64.b64encode(f"{NTRIP_USER}:{NTRIP_PASS}".encode()).decode()
                auth = f"Authorization: Basic {token}\r\n"

            req = (
                f"GET /{NTRIP_MOUNTPOINT} HTTP/1.1\r\n"
                f"Host: {NTRIP_CASTER}\r\n"
                f"Ntrip-Version: Ntrip/2.0\r\n"
                f"User-Agent: NTRIP PythonClient\r\n"
                f"Accept: */*\r\n"
                f"Connection: close\r\n"
                f"{auth}"
                f"\r\n"
            )
            s.sendall(req.encode("ascii"))

            header = b""
            while b"\r\n\r\n" not in header:
                chunk = s.recv(1)
                if not chunk:
                    raise RuntimeError("NTRIP: no response")
                header += chunk

            if b"200" not in header and b"ICY 200" not in header:
                raise RuntimeError(f"NTRIP: bad response header: {header[:200]!r}")

            log_fn("[NTRIP] Connected, streaming RTCM...")

            last_gga = 0.0
            s.settimeout(5)

            while True:
                now = time.time()

                if NTRIP_SEND_GGA and (now - last_gga) >= NTRIP_GGA_PERIOD_SEC:
                    lat = shared.get("last_lat")
                    lon = shared.get("last_lon")
                    alt = shared.get("last_alt_m")
                    if coords_ok(lat, lon):
                        s.sendall(build_gga(lat, lon, alt))
                        last_gga = now

                data = s.recv(4096)
                if not data:
                    raise RuntimeError("NTRIP: stream closed")

                with SER_LOCK:
                    try:
                        ser.write(data)
                    except Exception:
                        # si USB/driver est chargé, on droppe ce chunk au lieu de bloquer
                        pass

        except Exception as e:
            log_fn(f"[NTRIP] error: {e} -> reconnect in 3s")
            time.sleep(3)


class GnssPublisher(Node):
    def __init__(self):
        super().__init__("vacop_gnss")

        self.pub_fix = self.create_publisher(NavSatFix, TOPIC_FIX, 10)
        self.pub_status = self.create_publisher(DiagnosticArray, TOPIC_STATUS, 10)

        self.get_logger().info(f"[GNSS] Publishing NavSatFix on {TOPIC_FIX}")
        self.get_logger().info(f"[GNSS] Publishing diagnostics on {TOPIC_STATUS}")

        # ✅ NON-BLOQUANT (important)
        self.ser = serial.Serial(GNSS_PORT, GNSS_BAUD, timeout=0, write_timeout=0)
        self.ubr = UBXReader(self.ser, protfilter=UBX_PROTOCOL | NMEA_PROTOCOL)
        self.get_logger().info(f"[GNSS] Listening on {GNSS_PORT} @ {GNSS_BAUD} (UBX+NMEA)")

        self.last_lat: Optional[float] = None
        self.last_lon: Optional[float] = None
        self.last_alt_m: Optional[float] = None

        self.last_fixType: Optional[int] = None
        self.last_carrSoln: Optional[int] = None
        self.last_hAcc_m: Optional[float] = None
        self.last_vAcc_m: Optional[float] = None
        self.last_solution: str = "UNKNOWN"

        self.last_navpvt_time = 0.0
        self.last_diag_log = 0.0

        self.shared = {"last_lat": None, "last_lon": None, "last_alt_m": None}

        self.ntrip_thread = threading.Thread(
            target=ntrip_thread_fn,
            args=(self.ser, self.shared, self.get_logger().info),
            daemon=True
        )
        self.ntrip_thread.start()

        self.serial_timer = self.create_timer(SERIAL_POLL_SEC, self.serial_tick)
        self.pub_timer = self.create_timer(1.0 / PUBLISH_HZ, self.publish_tick)

    def serial_tick(self):
        max_msgs = 20  # pas besoin de 50
        for _ in range(max_msgs):
            if self.ser.in_waiting <= 0:
                break
            try:
                _raw, msg = self.ubr.read()
            except Exception as e:
                self.get_logger().warn(f"[GNSS] read error: {e}")
                break

            if msg is None:
                break

            ident = getattr(msg, "identity", "")
            if ident != "NAV-PVT":
                continue

            self.last_fixType = safe_int(getattr(msg, "fixType", None))
            self.last_carrSoln = safe_int(getattr(msg, "carrSoln", None))

            hAcc_mm = getattr(msg, "hAcc", None)
            vAcc_mm = getattr(msg, "vAcc", None)
            self.last_hAcc_m = (safe_float(hAcc_mm) / 1000.0) if hAcc_mm is not None else None
            self.last_vAcc_m = (safe_float(vAcc_mm) / 1000.0) if vAcc_mm is not None else None
            self.last_solution = classify_solution(self.last_fixType, self.last_carrSoln)

            lat_raw = getattr(msg, "lat", None)
            lon_raw = getattr(msg, "lon", None)
            # NAV-PVT lat/lon are int32 in 1e-7 degrees -> convert ONCE
            lat = (float(lat_raw) * 1e-7) if lat_raw is not None else None
            lon = (float(lon_raw) * 1e-7) if lon_raw is not None else None

            hmsl_mm = getattr(msg, "hMSL", None)
            alt_m = (safe_float(hmsl_mm) / 1000.0) if hmsl_mm is not None else None

            if coords_ok(lat, lon):
                self.last_lat, self.last_lon, self.last_alt_m = lat, lon, alt_m
                self.shared["last_lat"] = lat
                self.shared["last_lon"] = lon
                self.shared["last_alt_m"] = alt_m
                self.last_navpvt_time = time.time()

    def _navsat_status(self) -> NavSatStatus:
        st = NavSatStatus()
        st.service = 0
        if self.last_fixType is None or self.last_fixType < 2:
            st.status = NavSatStatus.STATUS_NO_FIX
        else:
            st.status = NavSatStatus.STATUS_FIX
        return st

    def publish_tick(self):
        now_ros = self.get_clock().now().to_msg()
        now = time.time()

        fix = NavSatFix()
        fix.header.stamp = now_ros
        fix.header.frame_id = FRAME_ID
        fix.status = self._navsat_status()

        fresh = (now - self.last_navpvt_time) <= FRESH_PVT_MAX_AGE_SEC

        if fresh and coords_ok(self.last_lat, self.last_lon):
            fix.latitude = float(self.last_lat)
            fix.longitude = float(self.last_lon)
            fix.altitude = float(self.last_alt_m) if self.last_alt_m is not None else float("nan")

            var_h = float(self.last_hAcc_m) ** 2 if self.last_hAcc_m is not None else 0.0
            var_v = float(self.last_vAcc_m) ** 2 if self.last_vAcc_m is not None else 0.0
            fix.position_covariance = [
                var_h, 0.0,  0.0,
                0.0,  var_h, 0.0,
                0.0,  0.0,  var_v,
            ]
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        else:
            fix.latitude = float("nan")
            fix.longitude = float("nan")
            fix.altitude = float("nan")
            fix.position_covariance = [0.0] * 9
            fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN

        self.pub_fix.publish(fix)

        diag = DiagnosticArray()
        diag.header.stamp = now_ros

        st = DiagnosticStatus()
        st.name = "vacop_gnss"
        st.hardware_id = "zed-f9p"

        if self.last_fixType is None or self.last_fixType < 2:
            st.level = DiagnosticStatus.WARN
            st.message = "NO_FIX"
        else:
            st.level = DiagnosticStatus.OK
            st.message = self.last_solution

        st.values = [
            KeyValue(key="solution", value=str(self.last_solution)),
            KeyValue(key="fixType", value=str(self.last_fixType)),
            KeyValue(key="carrSoln", value=str(self.last_carrSoln)),
            KeyValue(key="hAcc_m", value=str(self.last_hAcc_m)),
            KeyValue(key="vAcc_m", value=str(self.last_vAcc_m)),
            KeyValue(key="lat", value=str(self.last_lat)),
            KeyValue(key="lon", value=str(self.last_lon)),
            KeyValue(key="alt_m", value=str(self.last_alt_m)),
            KeyValue(key="navpvt_fresh", value=str(fresh)),
            KeyValue(key="navpvt_age_s", value=f"{now - self.last_navpvt_time:.3f}"),
        ]
        diag.status.append(st)
        self.pub_status.publish(diag)

        if now - self.last_diag_log >= STATUS_EVERY_SEC:
            self.get_logger().info(
                f"[FIX] sol={self.last_solution} fixType={self.last_fixType} "
                f"hAcc={self.last_hAcc_m} vAcc={self.last_vAcc_m}"
            )
            self.last_diag_log = now

    def destroy_node(self):
        try:
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = GnssPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()