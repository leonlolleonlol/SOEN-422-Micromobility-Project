"""Local ESP32-S3 camera receiver, pothole inference worker and live dashboard."""
import argparse
from collections import deque
from dataclasses import dataclass
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import ip_address, ip_network
import json
import logging
import os
from pathlib import Path
import signal
from threading import Condition, Event, Thread
from time import monotonic
from urllib.parse import parse_qs, urlsplit
from uuid import uuid4

import cv2
import numpy as np

from capture import camera_frames
from roadpi_espnow import relay_detections
from detector import Detector

ROOT = Path(__file__).resolve().parent
WINDOW = 5.0
FRESH = 3.0


def cpu_settings(mode):
    cores = len(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity") else os.cpu_count() or 1
    cores = min(cores, 4)
    workers = 2 if mode == "parallel" and cores >= 2 else 1
    return workers, max(1, cores // workers)


@dataclass
class Frame:
    number: int
    timestamp: str
    received: float
    jpeg: bytes


@dataclass
class Result:
    frame: Frame
    completed: float
    boxes: list
    jpeg: bytes
    inference_ms: float


class Pipeline:
    def __init__(self, detectors, camera_url=None, camera_port=81):
        self.detectors = detectors
        self.detector = detectors[0]
        self.cv = Condition()
        self.stop = Event()
        self.manual = bool(camera_url)
        self.camera_port = camera_port
        self.url = camera_url
        self.generation = 0
        self.pending = None
        self.result = None
        self.latest_result_number = 0
        self.threshold = self.detector.threshold
        self.setting_version = 0
        self.state = "Connecting" if camera_url else "Waiting for ESP32"
        self.error = ""
        self.received = self.inspected = self.replaced = self.duplicates = self.superseded = 0
        self.input_times, self.done_times = deque(), deque()
        self.started = monotonic()
        self.boot_id = uuid4().hex
        self.workers = []

    def start(self):
        self.workers = [Thread(target=self.receive, daemon=True)]
        self.workers.extend(Thread(target=self.process, args=(detector,), daemon=True)
                            for detector in self.detectors)
        for worker in self.workers:
            worker.start()

    def close(self):
        self.stop.set()
        with self.cv:
            self.cv.notify_all()
        for worker in self.workers:
            worker.join(timeout=1)

    def register(self, address):
        # The return address is the peer of the connection; a POST body cannot redirect the reader.
        url = f"http://{address}:{self.camera_port}/stream?mode=camera"
        with self.cv:
            if not self.manual and url != self.url:
                self.url = url
                self.generation += 1
                self.pending = self.result = None
                self.state, self.error = "Connecting", ""
                self.cv.notify_all()
            return self.status()

    def set_threshold(self, value):
        with self.cv:
            if self.threshold != value:
                self.threshold = value
                self.setting_version += 1
                self.result = None
                self.cv.notify_all()

    @staticmethod
    def trim(queue, now):
        while queue and queue[0] <= now - WINDOW:
            queue.popleft()

    def status(self):
        with self.cv:
            now = monotonic()
            self.trim(self.input_times, now)
            self.trim(self.done_times, now)
            period = max(.1, min(WINDOW, now - self.started))
            res = self.result
            age = now - res.frame.received if res else None
            fresh = bool(res and self.state == "Streaming" and age <= FRESH)
            return dict(boot_id=self.boot_id, uptime_s=round(now-self.started,3),
                        camera=self.state, detail=self.error, profile=self.detector.name,
                        threshold=round(self.threshold * 100), validated_threshold=round(self.detector.threshold * 100),
                        input_fps=round(len(self.input_times)/period, 2),
                        detector_fps=round(len(self.done_times)/period, 2),
                        received=self.received, inspected=self.inspected, skipped=self.replaced,
                        superseded=self.superseded, inference_workers=len(self.detectors),
                        opencv_threads=cv2.getNumThreads(),
                        duplicate_timestamps=self.duplicates, fresh=fresh,
                        alert=bool(res.boxes) if fresh else None, boxes=res.boxes if fresh else [],
                        result_id=res.frame.number if res else None,
                        camera_timestamp=res.frame.timestamp if res else None,
                        result_age_ms=round(age * 1000) if res else None,
                        inference_ms=round(res.inference_ms, 1) if res else None,
                        receipt_to_result_ms=round((res.completed-res.frame.received)*1000,1) if res else None)

    def receive(self):
        while not self.stop.is_set():
            with self.cv:
                self.cv.wait_for(lambda: self.stop.is_set() or self.url is not None)
                if self.stop.is_set():
                    return
                url, generation = self.url, self.generation
            previous = None
            try:
                for stamp, jpeg in camera_frames(url):
                    with self.cv:
                        if self.stop.is_set():
                            return
                        if generation != self.generation:
                            break
                        if stamp and stamp == previous:
                            self.duplicates += 1
                            continue
                        previous = stamp
                        now = monotonic()
                        self.state, self.error = "Streaming", ""
                        self.received += 1
                        self.input_times.append(now)
                        self.trim(self.input_times, now)
                        if self.pending is not None:
                            self.replaced += 1
                        self.pending = Frame(self.received, stamp, now, jpeg)
                        self.cv.notify_all()
                reason = "Stream ended"
            except (OSError, EOFError, ValueError) as exc:
                reason = str(exc)
            except Exception as exc:
                logging.exception("Camera stream error")
                reason = str(exc)
            with self.cv:
                if generation != self.generation:
                    continue
                self.generation += 1
                self.pending = self.result = None
                self.state, self.error = "Reconnecting", reason
                self.cv.notify_all()
                generation = self.generation
                self.cv.wait_for(lambda: self.stop.is_set() or self.generation != generation, 1)

    def process(self, detector):
        while not self.stop.is_set():
            with self.cv:
                self.cv.wait_for(lambda: self.stop.is_set() or self.pending is not None)
                if self.stop.is_set():
                    return
                frame, self.pending = self.pending, None
                generation, version, threshold = self.generation, self.setting_version, self.threshold
            try:
                image = cv2.imdecode(np.frombuffer(frame.jpeg,np.uint8), cv2.IMREAD_COLOR)
                if image is None:
                    raise ValueError("Could not decode camera JPEG")
                tick = monotonic()
                predictions = detector.predict(image, threshold)
                infer_ms = (monotonic() - tick) * 1000
                boxes = []
                h, w = image.shape[:2]
                for score, box in predictions:
                    x1, y1, x2, y2 = np.rint(box * [w-1,h-1,w-1,h-1]).astype(int)
                    cv2.rectangle(image, (x1,y1), (x2,y2), (0,0,255), 2)
                    cv2.putText(image, f"{score:.0%}", (x1,max(15,y1-4)), cv2.FONT_HERSHEY_SIMPLEX,
                                .5, (0,0,255), 2, cv2.LINE_AA)
                    boxes.append({"score":round(score,4), "xyxy":[round(float(b),5) for b in box]})
                if predictions:
                    ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY,85])
                    if not ok:
                        raise ValueError("Could not encode overlay JPEG")
                    jpeg = encoded.tobytes()
                else:
                    jpeg = frame.jpeg
            except (cv2.error, ValueError) as exc:
                with self.cv:
                    if (generation == self.generation and version == self.setting_version
                            and frame.number > self.latest_result_number):
                        self.latest_result_number = frame.number
                        self.error = str(exc)[:180]
                        self.result = None
                        self.cv.notify_all()
                continue
            with self.cv:
                if generation != self.generation or version != self.setting_version:
                    continue
                now = monotonic()
                self.inspected += 1
                self.done_times.append(now)
                self.trim(self.done_times, now)
                relay_detections(self.url, frame, boxes)
                if frame.number <= self.latest_result_number:
                    self.superseded += 1
                    continue
                self.latest_result_number = frame.number
                self.result = Result(frame, now, boxes, jpeg, infer_ms)
                self.cv.notify_all()

    def next_image(self, previous):
        with self.cv:
            self.cv.wait_for(lambda: self.stop.is_set() or
                             (self.result and self.result.frame.number != previous and
                              monotonic()-self.result.frame.received <= FRESH), timeout=1.5)
            res = self.result
            if res and res.frame.number != previous and monotonic()-res.frame.received <= FRESH:
                return res
            return None


class Handler(BaseHTTPRequestHandler):
    server_version = "RoadPi/1"

    def send(self, code, data=b"", mime="application/json", headers=None):
        self.send_response(code)
        self.send_header("Content-Type", mime)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        for name, value in (headers or {}).items():
            self.send_header(name, str(value))
        self.end_headers()
        if data:
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

    def json_response(self, data, code=200, headers=None):
        self.send(code, json.dumps(data, separators=(",",":")).encode(), headers=headers)

    def do_GET(self):
        uri = urlsplit(self.path)
        pipe = self.server.pipeline
        if uri.path == "/":
            self.send(200, self.server.page, "text/html; charset=utf-8")
        elif uri.path == "/api/status":
            self.json_response(pipe.status())
        elif uri.path == "/frame.jpg":
            try:
                after = int(parse_qs(uri.query).get("after", ["-1"])[0])
            except ValueError:
                return self.send(400)
            res = pipe.next_image(after)
            if res:
                self.send(200, res.jpeg, "image/jpeg", {"X-Result-Id":res.frame.number})
            else:
                self.send(204)
        else:
            self.send(404)

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", 0))
            if not 0 <= length <= 1024:
                return self.send(413)
            body = self.rfile.read(length)
        except (ValueError, OSError):
            return self.send(400)
        uri = urlsplit(self.path)
        pipe = self.server.pipeline
        if uri.path == "/api/camera":
            address = ip_address(self.client_address[0])
            if address not in self.server.camera_subnet:
                return self.send(403)
            status = pipe.register(str(address))
            alert = status["alert"]
            self.json_response({"alert":alert,"result_id":status["result_id"]},
                               headers={"X-Road-Alert":"unknown" if alert is None else int(alert)})
        elif uri.path == "/api/settings":
            if self.headers.get_content_type() != "application/json":
                return self.send(415)
            if self.headers.get("Origin") and urlsplit(self.headers["Origin"]).netloc != self.headers.get("Host"):
                return self.send(403)
            try:
                value = json.loads(body)["threshold"]
                if type(value) is not int or not 1 <= value <= 99:
                    return self.send(400)
            except (ValueError, TypeError, KeyError, UnicodeError):
                return self.send(400)
            pipe.set_threshold(value/100)
            self.json_response(pipe.status())
        else:
            self.send(404)

    def log_message(self, fmt, *args):
        # Status polling and frames are frequent. Operational messages go to journald.
        pass


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--camera", default=os.getenv("ROADPI_CAMERA") or None,
                   help="Optional fixed camera-only MJPEG URL, bypasses hotspot discovery")
    profiles = json.loads((ROOT/"models/models.json").read_text())["profiles"]
    p.add_argument("--profile", default=os.getenv("ROADPI_PROFILE") or None, choices=profiles)
    p.add_argument("--cpu-mode", default=os.getenv("ROADPI_CPU_MODE") or "parallel",
                   choices=("balanced","parallel"), help="One detector or two independent workers")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8080)
    p.add_argument("--camera-subnet", default="10.42.0.0/24")
    p.add_argument("--camera-port", type=int, default=81, help="Stream port for a registering camera")
    p.add_argument("--self-test", action="store_true")
    args = p.parse_args()
    worker_count, threads = cpu_settings(args.cpu_mode)
    cv2.setNumThreads(threads)
    detectors=[Detector(ROOT/"models", args.profile) for _ in range(worker_count)]
    det=detectors[0]
    for model in detectors:
        model.predict(np.zeros((320,480,3),np.uint8))
    if args.self_test:
        if det.verifier:
            assert np.isfinite(det.verifier.probability(np.zeros((80,80,3),np.uint8)))
        print(f"OpenCV {cv2.__version__} loaded model {det.name}, threshold {det.threshold:.0%}")
        return
    if args.camera and (urlsplit(args.camera).scheme != "http" or not urlsplit(args.camera).hostname):
        p.error("--camera needs the ESP32's complete http:// stream URL")
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    if not 1 <= args.camera_port <= 65535:
        p.error("--camera-port must be between 1 and 65535")
    pipe = Pipeline(detectors, args.camera, args.camera_port)
    server.pipeline, server.page = pipe, (ROOT/"dashboard.html").read_bytes()
    server.camera_subnet = ip_network(args.camera_subnet)
    def finish(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, finish)
    pipe.start()
    print(f"RoadPi listening on {args.host}:{args.port}, model {det.name}, "
          f"{worker_count} inference workers, OpenCV thread setting {threads}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        pipe.close()

if __name__ == "__main__":
    main()
