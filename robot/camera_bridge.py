"""SPADE read-only CSI or USB camera bridge on Raspberry Pi."""
import argparse
import hmac
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse


def allowed_origin(origin):
    if origin == 'tauri://localhost':
        return True
    parsed = urlparse(origin)
    return parsed.scheme in ('http', 'https') and parsed.hostname in ('localhost', '127.0.0.1', 'tauri.localhost')


class Camera:
    def __init__(self, device):
        self.lock = threading.Lock()
        self.jpeg = None
        self.motion_at = 0
        self.frame_at = 0
        self.running = True
        self.device = device
        self.capture = None
        self.picamera = None

    def loop(self):
        while self.running:
            try:
                self.capture_session()
            except ImportError:
                print('Camera dependencies unavailable.', flush=True)
                return
            except Exception as exc:
                print('Camera reconnect:', type(exc).__name__, flush=True)
            finally:
                with self.lock:
                    self.jpeg = None
                    self.frame_at = self.motion_at = 0
                self.capture = self.picamera = None
            if self.running: time.sleep(2)

    def capture_session(self):
        try:
            import cv2
            if self.device == 'csi':
                from picamera2 import Picamera2
                self.picamera = Picamera2()
                config = self.picamera.create_video_configuration(main={'size': (640, 480), 'format': 'RGB888'})
                self.picamera.configure(config)
                self.picamera.start()
            else:
                self.capture = cv2.VideoCapture(self.device)
                self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
            previous = None
            failures = 0
            while self.running:
                if self.picamera is not None:
                    frame = self.picamera.capture_array()
                    ok = frame is not None
                else:
                    ok, frame = self.capture.read()
                if not ok:
                    failures += 1
                    if failures >= 4: return
                    time.sleep(0.25)
                    continue
                failures = 0
                grey = cv2.resize(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (64, 48))
                moving = previous is not None and float(cv2.absdiff(grey, previous).mean()) > 18
                previous = grey
                ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if ok:
                    with self.lock:
                        self.jpeg = encoded.tobytes()
                        self.frame_at = time.monotonic()
                        if moving:
                            self.motion_at = time.monotonic()
                time.sleep(0.03)
        finally:
            if self.capture is not None:
                self.capture.release()
            if self.picamera is not None:
                self.picamera.close()


def person_count(jpeg):
    """On demand only. No recording, identity matching or motor commands."""
    import cv2
    import numpy as np
    image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None: return None
    detector = cv2.HOGDescriptor()
    detector.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
    boxes, _ = detector.detectMultiScale(image, winStride=(8, 8), padding=(8, 8), scale=1.08)
    return len(boxes)


def create_handler(camera, token):
    started = time.monotonic()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass  # Never log authorization headers or camera data.

        def send(self, status, content, content_type='application/json'):
            self.send_response(status)
            origin = self.headers.get('Origin', '')
            if origin and allowed_origin(origin):
                self.send_header('Access-Control-Allow-Origin', origin)
                self.send_header('Vary', 'Origin')
                self.send_header('Access-Control-Allow-Private-Network', 'true')
            self.send_header('Access-Control-Allow-Headers', 'Authorization')
            self.send_header('Access-Control-Allow-Methods', 'GET, OPTIONS')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(content)))
            self.end_headers()
            self.wfile.write(content)

        def do_OPTIONS(self):
            origin = self.headers.get('Origin', '')
            self.send(204 if allowed_origin(origin) else 403, b'')

        def do_GET(self):
            origin = self.headers.get('Origin', '')
            if origin and not allowed_origin(origin):
                return self.send(403, b'{"error":"Origin rejected"}')
            if not hmac.compare_digest(self.headers.get('Authorization', ''), 'Bearer ' + token):
                return self.send(401, b'{"error":"Access token required"}')
            if self.path == '/status':
                with camera.lock:
                    online = camera.jpeg is not None and time.monotonic() - camera.frame_at < 3
                    moving = online and time.monotonic() - camera.motion_at < 2
                return self.send(200, json.dumps({'name': 'SPADE Pi camera', 'camera': online, 'motion': moving, 'uptimeSeconds': round(time.monotonic() - started)}).encode())
            if self.path == '/person':
                with camera.lock:
                    jpeg, at = camera.jpeg, camera.frame_at
                if jpeg and time.monotonic() - at < 0.5:
                    try: count = person_count(jpeg)
                    except Exception: count = None
                    if count is not None and time.monotonic() - at < 0.85:
                        return self.send(200, json.dumps({'people': count}).encode())
                return self.send(503, b'{"error":"No current detection"}')
            if self.path == '/frame.jpg':
                with camera.lock:
                    jpeg = camera.jpeg if time.monotonic() - camera.frame_at < 3 else None
                return self.send(200, jpeg, 'image/jpeg') if jpeg else self.send(503, b'{"error":"Camera unavailable"}')
            return self.send(404, b'{"error":"Unknown endpoint"}')

        def do_POST(self):
            self.send(405, b'{"error":"Read-only camera bridge"}')

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', default='0', help='csi, USB camera index, or /dev/video path')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--no-camera', action='store_true', help='Check connectivity without camera hardware')
    args = parser.parse_args()
    token = os.environ.get('SPADE_CAMERA_TOKEN', '')
    if len(token) < 16:
        parser.error('Set SPADE_CAMERA_TOKEN to a private token of at least 16 characters.')
    device = int(args.camera) if args.camera.isdigit() else args.camera
    camera = Camera(device)
    if not args.no_camera:
        threading.Thread(target=camera.loop, daemon=True).start()
    server = ThreadingHTTPServer(('127.0.0.1', args.port), create_handler(camera, token))
    print(f'SPADE camera bridge listening on 127.0.0.1:{args.port}. Read-only; no recording.', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        camera.running = False
        server.server_close()


if __name__ == '__main__':
    main()
