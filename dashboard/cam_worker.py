#!/usr/bin/env python3
"""cam_worker.py -- draait in de humble_run-container, ALLEEN zolang het dashboard de camera aan heeft.

Abonneert op /camera/color/image_raw (astra_camera) en serveert op 127.0.0.1:8091 (container draait met NetworkMode=host,
dus dat is ook localhost op de Pi; van buiten het apparaat is het NIET bereikbaar -- het dashboard op de Pi proxiet het):

    GET /health       {"has_frame": bool, "age_s": float, "frames": int}
    GET /latest.jpg   een JPEG van het nieuwste beeld (503 zonder vers beeld)
    GET /stream.mjpg  multipart MJPEG, maximaal STREAM_FPS beelden per seconde

Privacy: er wordt NIETS naar schijf geschreven; het enige wat bewaard wordt is het nieuwste beeld in het geheugen.
Gestart/gestopt door dashboard/camera_manager.py (die het ook weer stopt als de camera uit moet).
"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

HOST, PORT = "127.0.0.1", 8091
OUT_WIDTH = 640          # beeld verkleinen: genoeg voor een dashboard en 4x minder WiFi/CPU dan 1280x720
JPEG_QUALITY = 70
STREAM_FPS = 5.0
STALE_S = 5.0            # ouder dan dit = geen vers beeld (camera hapert of is weg)


class Latest:
    def __init__(self):
        self.lock = threading.Lock()
        self.frame = None
        self.t = 0.0
        self.count = 0

    def put(self, frame):
        with self.lock:
            self.frame, self.t = frame, time.monotonic()
            self.count += 1

    def get(self):
        """-> (frame of None, leeftijd in s). Alleen een verse frame komt terug."""
        with self.lock:
            if self.frame is None:
                return None, None
            age = time.monotonic() - self.t
            return (self.frame if age <= STALE_S else None), age


LATEST = Latest()


def encode_jpeg(frame):
    h, w = frame.shape[:2]
    if w > OUT_WIDTH:
        frame = cv2.resize(frame, (OUT_WIDTH, int(h * OUT_WIDTH / w)), interpolation=cv2.INTER_AREA)
    ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
    return buf.tobytes() if ok else None


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):    # geen toegangslog (geen beelden/gebruik vastleggen)
        pass

    def _send(self, code, ctype, body):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split("?")[0]
        if path == "/health":
            frame, age = LATEST.get()
            body = json.dumps({"has_frame": frame is not None, "age_s": None if age is None else round(age, 2),
                               "frames": LATEST.count}).encode()
            return self._send(200, "application/json", body)
        if path == "/latest.jpg":
            frame, _ = LATEST.get()
            jpg = encode_jpeg(frame) if frame is not None else None
            if jpg is None:
                return self._send(503, "text/plain", b"geen vers beeld")
            return self._send(200, "image/jpeg", jpg)
        if path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while True:
                    frame, _ = LATEST.get()
                    jpg = encode_jpeg(frame) if frame is not None else None
                    if jpg is not None:
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                        self.wfile.write(jpg + b"\r\n")
                    time.sleep(1.0 / STREAM_FPS)
            except (BrokenPipeError, ConnectionResetError):
                return
        self._send(404, "text/plain", b"niet gevonden")


class CamNode(Node):
    def __init__(self):
        super().__init__("dashboard_cam_worker")
        self.bridge = CvBridge()
        self.create_subscription(Image, "/camera/color/image_raw", self._cb, qos_profile_sensor_data)

    def _cb(self, msg):
        try:
            LATEST.put(self.bridge.imgmsg_to_cv2(msg, "bgr8"))
        except Exception as exc:     # een kapot frame mag de worker niet laten stoppen
            self.get_logger().warning(f"frame overgeslagen: {exc}")


def main():
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    rclpy.init()
    node = CamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
