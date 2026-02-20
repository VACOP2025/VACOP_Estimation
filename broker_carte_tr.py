import json
import time
import threading
import socket
from http.server import BaseHTTPRequestHandler, HTTPServer
import ssl
import paho.mqtt.client as mqtt

# --------- MQTT CONFIG ---------
MQTT_BROKER_URL = "neocampus.univ-tlse3.fr"
MQTT_BROKER_PORT = 10883
MQTT_USERNAME = "test"
MQTT_PASSWORD = "test"
MQTT_CLIENT_ID = "mqtt_realtime_map_gnss"

TOPIC_GNSS = "TestTopic/VACOP/localisation/gnss_ros2"

USE_TLS = False  # sur 10883 -> False

# --------- HTTP SERVER CONFIG ---------
HOST = "127.0.0.1"
PORT = 8000

points = []
lock = threading.Lock()
subscribers = []


def _to_float(x):
    try:
        return float(x) if x is not None else None
    except Exception:
        return None


def _to_int(x):
    try:
        return int(x) if x is not None else None
    except Exception:
        return None


def normalize_latlon(lat, lon):
    """
    Corrige automatiquement :
    - cas 1: lat/lon en deg*1e7 (valeurs énormes) => /1e7
    - cas 2: lat/lon en deg/1e7 (valeurs minuscules) => *1e7
    - cas 3: déjà en degrés => inchangé
    """
    if lat is None or lon is None:
        return None, None

    lat = _to_float(lat)
    lon = _to_float(lon)
    if lat is None or lon is None:
        return None, None

    # Cas "deg*1e7"
    if abs(lat) > 180 or abs(lon) > 180:
        lat /= 1e7
        lon /= 1e7

    # Cas "deg/1e7" (ce que tu as actuellement sur /vacop/gnss/status)
    # (Ex: 4.356e-06 => 43.56)
    if abs(lat) < 0.001 and abs(lon) < 0.001:
        lat *= 1e7
        lon *= 1e7

    # Validation
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
        return None, None

    return lat, lon


def parse_gnss_payload(payload_bytes: bytes):
    try:
        s = payload_bytes.decode("utf-8", errors="strict").strip()
        obj = json.loads(s)
    except Exception:
        return None

    # Supporte plusieurs formats
    lat_raw = obj.get("latitude", obj.get("lat"))
    lon_raw = obj.get("longitude", obj.get("lon"))

    lat, lon = normalize_latlon(lat_raw, lon_raw)
    if lat is None or lon is None:
        return None

    ts = obj.get("timestamp", None)
    ts = _to_float(ts) if ts is not None else time.time()
    if ts is None:
        ts = time.time()

    fixType = _to_int(obj.get("fixType"))
    carrSoln = _to_int(obj.get("carrSoln"))
    solution = obj.get("solution")

    hAcc_m = _to_float(obj.get("hAcc_m"))
    vAcc_m = _to_float(obj.get("vAcc_m"))
    alt_m = _to_float(obj.get("alt_m"))
    source = obj.get("source")

    # Si la source n’envoie pas "solution", on la déduit
    if solution is None:
        if fixType is None:
            solution = "UNKNOWN"
        elif fixType < 2:
            solution = "NO_FIX"
        elif carrSoln == 2:
            solution = "RTK_FIXED"
        elif carrSoln == 1:
            solution = "RTK_FLOAT"
        elif fixType == 3:
            solution = "FIX_3D"
        elif fixType == 2:
            solution = "FIX_2D"
        else:
            solution = "UNKNOWN"

    return {
        "lat": lat,
        "lon": lon,
        "ts": ts,
        "fixType": fixType,
        "carrSoln": carrSoln,
        "solution": solution,
        "hAcc_m": hAcc_m,
        "vAcc_m": vAcc_m,
        "alt_m": alt_m,
        "source": source,
    }


def broadcast(data: dict):
    msg = json.dumps(data)
    with lock:
        for q in list(subscribers):
            q.append(msg)


HTML_PAGE = """<!doctype html>
<html>
<head>
  <meta charset="utf-8"/>
  <title>GNSS Temps Réel (MQTT)</title>
  <meta name="viewport" content="width=device-width, initial-scale=1.0"/>
  <link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"/>
  <style>
    html, body { height: 100%; margin: 0; }
    #map { height: 100%; }
    .panel {
      position: absolute; top: 10px; left: 10px; z-index: 9999;
      background: rgba(255,255,255,0.92); padding: 12px; border-radius: 10px;
      font-family: sans-serif; font-size: 14px; min-width: 360px;
      box-shadow: 0 2px 10px rgba(0,0,0,0.15);
    }
    .row { margin-top: 4px; }
    .mono { font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, "Liberation Mono","Courier New", monospace; }
    .badge { display:inline-block; padding:2px 10px; border-radius: 999px; color:white; font-size: 12px; margin-left: 6px; }
    .small { color:#666; font-size:12px; }
  </style>
</head>
<body>
  <div id="map"></div>
  <div class="panel">
    <div><b>GNSS Live</b> <span id="sol" class="badge">-</span></div>
    <div class="row small mono">Dernier: <span id="lastTs">-</span></div>
    <div class="row">Points: <span id="count">0</span></div>
    <div class="row mono">Lat/Lon: <span id="last">-</span></div>
    <div class="row">fixType: <span id="fixType">-</span> | carrSoln: <span id="carrSoln">-</span></div>
    <div class="row">hAcc: <span id="hAcc">-</span> m | vAcc: <span id="vAcc">-</span> m</div>
    <div class="row">alt: <span id="alt">-</span> m | source: <span id="src">-</span></div>
    <div class="row small">Ctrl+C dans le terminal pour arrêter.</div>
  </div>

  <script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
  <script>
    const map = L.map('map').setView([43.6045, 1.4440], 20);
    L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
      maxZoom: 22,
      attribution: '&copy; OpenStreetMap contributors'
    }).addTo(map);

    let poly = L.polyline([], {weight: 3}).addTo(map);
    let started = false;

    const countEl = document.getElementById("count");
    const lastEl  = document.getElementById("last");
    const fixEl   = document.getElementById("fixType");
    const carrEl  = document.getElementById("carrSoln");
    const hAccEl  = document.getElementById("hAcc");
    const vAccEl  = document.getElementById("vAcc");
    const altEl   = document.getElementById("alt");
    const srcEl   = document.getElementById("src");
    const solEl   = document.getElementById("sol");
    const lastTsEl= document.getElementById("lastTs");

    function colorForSolution(sol) {
      if (sol === "RTK_FIXED") return "#2ecc71";
      if (sol === "RTK_FLOAT") return "#f39c12";
      if (sol === "FIX_3D")    return "#3498db";
      if (sol === "FIX_2D")    return "#9b59b6";
      if (sol === "NO_FIX")    return "#7f8c8d";
      if (sol === "FIX")       return "#16a085";
      return "#34495e";
    }

    function setBadge(sol) {
      solEl.textContent = sol || "-";
      solEl.style.background = colorForSolution(sol);
    }

    function addGnss(p) {
      const ll = [p.lat, p.lon];
      poly.addLatLng(ll);

      if (!started) {
        map.setView(ll, 22);
        started = true;
      }

      const c = colorForSolution(p.solution);
      L.circleMarker(ll, {radius: 4, color: c, fillColor: c, fillOpacity: 0.95, weight: 1}).addTo(map);

      countEl.textContent = poly.getLatLngs().length;
      lastEl.textContent  = p.lat.toFixed(7) + ", " + p.lon.toFixed(7);
      fixEl.textContent   = (p.fixType == null) ? "-" : p.fixType;
      carrEl.textContent  = (p.carrSoln == null) ? "-" : p.carrSoln;
      hAccEl.textContent  = (p.hAcc_m == null) ? "-" : Number(p.hAcc_m).toFixed(3);
      vAccEl.textContent  = (p.vAcc_m == null) ? "-" : Number(p.vAcc_m).toFixed(3);
      altEl.textContent   = (p.alt_m  == null) ? "-" : Number(p.alt_m).toFixed(2);
      srcEl.textContent   = p.source || "-";
      lastTsEl.textContent = new Date(p.ts * 1000).toLocaleTimeString();
      setBadge(p.solution);
    }

    const es = new EventSource("/stream");
    es.onmessage = (ev) => {
      try {
        const obj = JSON.parse(ev.data);
        if (obj.type === "gnss") addGnss(obj.data);
      } catch(e) {}
    };
  </script>
</body>
</html>
"""


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/" or self.path.startswith("/index"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(HTML_PAGE.encode("utf-8"))
            return

        if self.path.startswith("/stream"):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()

            q = []
            with lock:
                subscribers.append(q)
                snap_points = points[-300:].copy()

            try:
                for p in snap_points:
                    self.wfile.write(("data: " + json.dumps({"type": "gnss", "data": p}) + "\n\n").encode("utf-8"))
                self.wfile.flush()

                while True:
                    time.sleep(0.1)
                    while True:
                        with lock:
                            if not q:
                                break
                            msg = q.pop(0)
                        self.wfile.write(f"data: {msg}\n\n".encode("utf-8"))
                        self.wfile.flush()

            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                with lock:
                    if q in subscribers:
                        subscribers.remove(q)
            return

        self.send_response(404)
        self.end_headers()


def mqtt_thread():
    socket.setdefaulttimeout(8.0)

    client = mqtt.Client(
        client_id=MQTT_CLIENT_ID,
        callback_api_version=mqtt.CallbackAPIVersion.VERSION2,
        transport="tcp",
    )
    client.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD)

    if USE_TLS:
        client.tls_set(cert_reqs=ssl.CERT_REQUIRED, tls_version=ssl.PROTOCOL_TLS_CLIENT)
        client.tls_insecure_set(False)

    client.reconnect_delay_set(min_delay=1, max_delay=10)

    def on_connect(client, userdata, flags, reason_code, properties):
        print(f"[MQTT] connected reason_code={reason_code}")
        if reason_code == 0:
            client.subscribe([(TOPIC_GNSS, 0)])
            print(f"[MQTT] subscribed: {TOPIC_GNSS}")

    def on_disconnect(client, userdata, disconnect_flags, reason_code, properties):
        print(f"[MQTT] disconnected reason_code={reason_code}")

    def on_message(client, userdata, msg):
        if msg.topic != TOPIC_GNSS:
            return
        p = parse_gnss_payload(msg.payload)
        if p is None:
            return
        with lock:
            points.append(p)

        print(
            f"[GNSS] lat={p['lat']:.7f}, lon={p['lon']:.7f} "
            f"sol={p['solution']} fixType={p['fixType']} carrSoln={p['carrSoln']} "
            f"hAcc={p['hAcc_m']} vAcc={p['vAcc_m']} alt={p['alt_m']} src={p['source']} (n={len(points)})"
        )
        broadcast({"type": "gnss", "data": p})

    client.on_connect = on_connect
    client.on_disconnect = on_disconnect
    client.on_message = on_message

    while True:
        try:
            print(f"[MQTT] connecting to {MQTT_BROKER_URL}:{MQTT_BROKER_PORT} tls={USE_TLS}")
            client.connect(MQTT_BROKER_URL, MQTT_BROKER_PORT, keepalive=60)
            client.loop_forever()
        except Exception as e:
            print(f"[MQTT] connect/loop error: {e} -> retry in 3s")
            time.sleep(3.0)


def main():
    t = threading.Thread(target=mqtt_thread, daemon=True)
    t.start()

    server = HTTPServer((HOST, PORT), Handler)
    print(f"[HTTP] Ouvre http://{HOST}:{PORT} dans ton navigateur")
    print("[HTTP] Ctrl+C pour arrêter le script\n")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[INFO] arrêt")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
