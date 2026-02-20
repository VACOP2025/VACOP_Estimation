#!/usr/bin/env python3
"""
ROS2 -> MQTT bridge (GNSS)

- Subscribes to a ROS 2 GNSS topic:
    * Preferred: sensor_msgs/NavSatFix  (ex: /vacop/gnss/fix)
    * Optional: std_msgs/String JSON    (ex: /vacop/localisation/gnss_json)
- Publishes JSON to an MQTT broker topic so you can read it from your PC easily.

Run on the Raspberry (recommended):
  source /opt/ros/humble/setup.bash
  source ~/ros2_ws/install/setup.bash
  export ROS_DOMAIN_ID=4
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  python3 ros2_to_mqtt_gnss_bridge.py

Deps:
  pip install paho-mqtt
  sudo apt install -y ros-humble-rclpy ros-humble-sensor-msgs ros-humble-std-msgs
"""

import json
import math
import time
import threading
from typing import Optional, Dict, Any

import paho.mqtt.client as mqtt

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String


# =========================
# MQTT CONFIG
# =========================
MQTT_HOST = "neocampus.univ-tlse3.fr"   # <-- change if needed (e.g. your PC IP)
MQTT_PORT = 10883
MQTT_USERNAME = "test"
MQTT_PASSWORD = "test"
MQTT_CLIENT_ID = "vacop_ros2_to_mqtt_gnss"
MQTT_TOPIC_OUT = "TestTopic/VACOP/localisation/gnss_ros2"

MQTT_USE_TLS = False  # on 10883 in your setup -> False
MQTT_KEEPALIVE = 60


# =========================
# ROS2 CONFIG
# =========================
# Preferred ROS-native GNSS topic
ROS_TOPIC_NAVSATFIX = "/vacop/gnss/fix"

# Optional legacy JSON topic (if you still have it)
ROS_TOPIC_JSON_FALLBACK = "/vacop/localisation/gnss_json"

# If True: use NavSatFix when available, otherwise fallback to JSON topic.
AUTO_DETECT = True

# Publish rate to MQTT (Hz). If None: publish on every incoming ROS message.
MQTT_PUBLISH_HZ: Optional[float] = 10.0


def coords_ok(lat: Optional[float], lon: Optional[float]) -> bool:
    if lat is None or lon is None:
        return False
    return (-90.0 <= lat <= 90.0) and (-180.0 <= lon <= 180.0)


def navsatfix_to_payload(msg: NavSatFix) -> Optional[Dict[str, Any]]:
    lat = float(msg.latitude)
    lon = float(msg.longitude)
    if not coords_ok(lat, lon):
        return None

    alt = None
    try:
        if not math.isnan(msg.altitude):
            alt = float(msg.altitude)
    except Exception:
        alt = None

    # Approx accuracies from covariance (if set)
    hAcc_m = None
    vAcc_m = None
    try:
        cov = list(msg.position_covariance)
        if len(cov) == 9:
            if cov[0] > 0 and cov[4] > 0:
                hAcc_m = float(math.sqrt(max(cov[0], cov[4])))
            if cov[8] > 0:
                vAcc_m = float(math.sqrt(cov[8]))
    except Exception:
        pass

    # NavSatFix doesn't encode RTK fixed/float, so we keep a generic solution label
    solution = "NO_FIX" if msg.status.status == msg.status.STATUS_NO_FIX else "FIX"

    return {
        "timestamp": time.time(),
        "latitude": lat,
        "longitude": lon,
        "alt_m": alt,
        "solution": solution,
        "hAcc_m": hAcc_m,
        "vAcc_m": vAcc_m,
        "source": "NavSatFix",
    }


def parse_json_string_payload(s: str) -> Optional[Dict[str, Any]]:
    """
    Pass-through / normalize your legacy JSON if needed.
    Expects fields like latitude/longitude or lat/lon.
    """
    try:
        obj = json.loads(s.strip())
    except Exception:
        return None

    lat = obj.get("latitude", obj.get("lat"))
    lon = obj.get("longitude", obj.get("lon"))
    if lat is None or lon is None:
        return None

    try:
        lat = float(lat)
        lon = float(lon)
    except Exception:
        return None

    if abs(lat) > 180 or abs(lon) > 180:
        lat /= 1e7
        lon /= 1e7

    if not coords_ok(lat, lon):
        return None

    # normalize keys
    out = dict(obj)
    out["timestamp"] = float(obj.get("timestamp", time.time()))
    out["latitude"] = lat
    out["longitude"] = lon
    if "alt_m" not in out and "alt" in out:
        out["alt_m"] = out.get("alt")
    out.setdefault("source", "JSON")
    return out


class MqttPublisher:
    def __init__(self):
        self.client = mqtt.Client(
            client_id=MQTT_CLIENT_ID,
            callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
            transport="tcp",
        )
        if MQTT_USERNAME:
            self.client.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD)

        if MQTT_USE_TLS:
            import ssl
            self.client.tls_set(cert_reqs=ssl.CERT_REQUIRED, tls_version=ssl.PROTOCOL_TLS_CLIENT)
            self.client.tls_insecure_set(False)

        self.client.reconnect_delay_set(min_delay=1, max_delay=10)

        self._connected = threading.Event()

        def on_connect(client, userdata, flags, reason_code, properties):
            print(f"[MQTT] connected reason_code={reason_code}")
            if reason_code == 0:
                self._connected.set()

        def on_disconnect(client, userdata, disconnect_flags, reason_code, properties):
            print(f"[MQTT] disconnected reason_code={reason_code}")
            self._connected.clear()

        self.client.on_connect = on_connect
        self.client.on_disconnect = on_disconnect

        self.client.connect_async(MQTT_HOST, MQTT_PORT, keepalive=MQTT_KEEPALIVE)
        self.client.loop_start()

    def publish_json(self, payload: Dict[str, Any]):
        if not self._connected.is_set():
            return
        s = json.dumps(payload, separators=(",", ":"), ensure_ascii=False)
        self.client.publish(MQTT_TOPIC_OUT, s.encode("utf-8"), qos=0, retain=False)

    def close(self):
        try:
            self.client.loop_stop()
        except Exception:
            pass
        try:
            self.client.disconnect()
        except Exception:
            pass


class RosToMqttBridge(Node):
    def __init__(self, mqtt_pub: MqttPublisher):
        super().__init__("vacop_ros2_to_mqtt_gnss_bridge")
        self.mqtt_pub = mqtt_pub

        self._using = None  # "navsatfix" or "json"
        self._last_payload: Optional[Dict[str, Any]] = None
        self._last_sent = 0.0

        # Subscribe both if auto-detect
        if AUTO_DETECT:
            self.sub_fix = self.create_subscription(NavSatFix, ROS_TOPIC_NAVSATFIX, self.cb_fix, 10)
            self.sub_json = self.create_subscription(String, ROS_TOPIC_JSON_FALLBACK, self.cb_json, 10)
            self.get_logger().info(
                f"[ROS] AUTO_DETECT: subscribe NavSatFix({ROS_TOPIC_NAVSATFIX}) + String({ROS_TOPIC_JSON_FALLBACK})"
            )
        else:
            self.sub_fix = self.create_subscription(NavSatFix, ROS_TOPIC_NAVSATFIX, self.cb_fix, 10)
            self.sub_json = None
            self.get_logger().info(f"[ROS] subscribe NavSatFix({ROS_TOPIC_NAVSATFIX})")

        if MQTT_PUBLISH_HZ is None:
            self.timer = None
            self.get_logger().info("[BRIDGE] MQTT publish mode: on every ROS message")
        else:
            period = 1.0 / float(MQTT_PUBLISH_HZ)
            self.timer = self.create_timer(period, self.timer_publish)
            self.get_logger().info(f"[BRIDGE] MQTT publish mode: fixed {MQTT_PUBLISH_HZ:.1f} Hz")

        self.get_logger().info(f"[MQTT] publishing to {MQTT_HOST}:{MQTT_PORT} topic={MQTT_TOPIC_OUT}")

    def _maybe_send(self, payload: Dict[str, Any]):
        self._last_payload = payload
        if MQTT_PUBLISH_HZ is None:
            self.mqtt_pub.publish_json(payload)

    def timer_publish(self):
        if self._last_payload is None:
            return
        self.mqtt_pub.publish_json(self._last_payload)

    def cb_fix(self, msg: NavSatFix):
        payload = navsatfix_to_payload(msg)
        if payload is None:
            return
        if self._using is None:
            self._using = "navsatfix"
            self.get_logger().info("[ROS] using NavSatFix (preferred)")
        if self._using != "navsatfix":
            return
        payload["ros_topic"] = ROS_TOPIC_NAVSATFIX
        self._maybe_send(payload)

    def cb_json(self, msg: String):
        payload = parse_json_string_payload(msg.data)
        if payload is None:
            return
        if self._using is None:
            self._using = "json"
            self.get_logger().info("[ROS] using legacy JSON String topic")
        if self._using != "json":
            return
        payload["ros_topic"] = ROS_TOPIC_JSON_FALLBACK
        self._maybe_send(payload)


def main():
    mqtt_pub = MqttPublisher()

    rclpy.init()
    node = RosToMqttBridge(mqtt_pub)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        mqtt_pub.close()


if __name__ == "__main__":
    main()