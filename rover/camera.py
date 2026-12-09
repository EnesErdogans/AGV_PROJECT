"""Kamera: Raspberry Pi AI Kamera (IMX500) ile nesne tespiti + MJPEG yayını.

Tespit kutuları görüntüye "yakılmaz"; normalize koordinatlarla (0..1) arayüze
gönderilir ve tarayıcıda çizilir. Böylece Pi 4 işlemcisi yorulmaz.

Yedek sıralaması (backend: auto):
  imx500 → picamera2 (normal kamera, tespitsiz) → opencv (USB kamera) → none
"""
from __future__ import annotations

import io
import logging
import threading
import time

from .tracker import MotionDetector, Tracker

log = logging.getLogger("camera")
LORES = (160, 120)   # hareket dedektörü için küçük gri görüntü

COCO = [
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat",
    "traffic light", "fire hydrant", "-", "stop sign", "parking meter", "bench", "bird", "cat",
    "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra", "giraffe", "-", "backpack",
    "umbrella", "-", "-", "handbag", "tie", "suitcase", "frisbee", "skis", "snowboard",
    "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
    "tennis racket", "bottle", "-", "wine glass", "cup", "fork", "knife", "spoon", "bowl",
    "banana", "apple", "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut",
    "cake", "chair", "couch", "potted plant", "bed", "-", "dining table", "-", "-", "toilet",
    "-", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone", "microwave", "oven",
    "toaster", "sink", "refrigerator", "-", "book", "clock", "vase", "scissors", "teddy bear",
    "hair drier", "toothbrush",
]
TR = {"person": "insan", "car": "araba", "dog": "köpek", "cat": "kedi", "chair": "sandalye",
      "bottle": "şişe", "cup": "bardak", "bicycle": "bisiklet", "truck": "kamyon",
      "backpack": "sırt çantası", "cell phone": "telefon", "laptop": "dizüstü", "tv": "TV",
      "couch": "kanepe", "potted plant": "saksı", "bird": "kuş", "book": "kitap",
      "motorcycle": "motosiklet", "bus": "otobüs", "dining table": "masa", "bed": "yatak"}


class FrameBuffer(io.BufferedIOBase):
    """picamera2 JpegEncoder çıktısını alır; son kareyi bekleyenlere dağıtır."""

    def __init__(self):
        self.frame = None
        self.count = 0
        self.cond = threading.Condition()
        self.listener = None          # asyncio tarafına "yeni kare" haberi

    def write(self, buf):
        with self.cond:
            self.frame = bytes(buf)
            self.count += 1
            self.cond.notify_all()
        cb = self.listener
        if cb:
            cb()
        return len(buf)

    def wait(self, last: int, timeout=1.0):
        with self.cond:
            if self.count == last:
                self.cond.wait(timeout)
            return self.frame, self.count


class Camera(threading.Thread):
    def __init__(self, cfg: dict):
        super().__init__(daemon=True, name="camera")
        self.cfg = cfg
        self.buf = FrameBuffer()
        self.backend = "none"
        self.status = "başlatılıyor"
        self.detections: list[dict] = []
        self.det_time = 0.0
        self.infer_fps = 0.0
        self.labels = COCO
        self._halt = threading.Event()
        self.picam2 = None
        # açılıp kapatılabilir özellikler (arayüzden)
        self.detect_enabled = bool(cfg.get("detect", True))
        self.motion_enabled = bool(cfg.get("motion", True))
        self.tracker = Tracker(cfg)
        self.motion = MotionDetector(cfg)
        self.tracks: list[dict] = []
        self.track_time = 0.0
        self.target_id: int | None = None
        self.target_lost_since: float | None = None
        self.ego_moving = lambda: False            # app.py bağlar: araç hareket ediyor mu?
        self.motion_paused = False
        self._lock = threading.Lock()
        self._motion_reset = False
        self.imx500_ok = False                     # IMX500 bir kez çalıştıysa yedeğe düşme

    def request_motion_reset(self):
        self._motion_reset = True                  # sıfırlamayı kamera iş parçacığı yapar (yarış yok)

    def _capture(self, cam):
        """capture_request, 2 sn zaman aşımıyla (kamera donarsa yeniden başlatılsın)."""
        try:
            return cam.wait(cam.capture_request(wait=False), timeout=2.0)
        except TypeError:                           # eski picamera2: timeout desteklemiyor
            return cam.capture_request()

    # ---- ortak işlem: AI tespitleri + hareket → takip ---------------
    def set_target(self, tid):
        with self._lock:
            self.target_id = int(tid) if tid is not None else None
            self.target_lost_since = None

    def _process(self, ai: list[dict], gray, t: float):
        ego = self.ego_moving()
        if self._motion_reset:
            self._motion_reset = False
            self.motion.reset()
        motion = []
        if self.motion_enabled and gray is not None:
            if ego:
                self.motion.reset()                 # araç dönerken her şey "hareketli" görünür
                self.motion_paused = True
            else:
                self.motion_paused = False
                motion = self.motion.update(gray)
        if not self.detect_enabled:
            ai = []
        with self._lock:
            tracks = self.tracker.update(ai, motion, t)
            self.tracks = [Tracker.to_dict(tr, t, ego) for tr in tracks]
            self.track_time = time.monotonic()
            if self.target_id is not None:
                if any(tr.id == self.target_id for tr in tracks):
                    self.target_lost_since = None
                elif self.target_lost_since is None:
                    self.target_lost_since = t
                elif t - self.target_lost_since > 3.0:   # 3 sn görünmezse kilidi bırak
                    self.target_id, self.target_lost_since = None, None

    def target(self) -> dict | None:
        """Kilitli hedefin görüntü merkezine göre sapması (takip modu kullanır)."""
        with self._lock:
            if self.target_id is None or time.monotonic() - self.track_time > 0.5:
                return None
            for tr in self.tracks:
                if tr["id"] == self.target_id and tr["stale"] < 0.4 and tr["src"] == "ai":
                    # yalnızca AI hedefleri takip edilir: araç dönerken hareket algılama
                    # duraklar, hareket hedefi kaybolur ve araç kesik kesik gider.
                    x, y, w, h = tr["box"]
                    return {"id": tr["id"], "ex": round(x + w / 2 - 0.5, 3), "ey": round(y + h / 2 - 0.5, 3),
                            "h": h, "w": w}
            return None

    @staticmethod
    def _lores_gray(req_or_arr, from_request=True):
        arr = req_or_arr.make_array("lores") if from_request else req_or_arr
        return arr[: LORES[1], : LORES[0]]           # YUV420 → yalnızca Y (parlaklık) düzlemi

    # ---- imx500 ------------------------------------------------------
    def _start_imx500(self):
        from picamera2 import Picamera2
        from picamera2.devices import IMX500
        from picamera2.devices.imx500 import NetworkIntrinsics
        from picamera2.encoders import JpegEncoder
        from picamera2.outputs import FileOutput
        from libcamera import Transform

        c = self.cfg
        imx = IMX500(c["model"])
        intr = imx.network_intrinsics or NetworkIntrinsics()
        if not intr.task:
            intr.task = "object detection"
        if intr.labels:
            self.labels = list(intr.labels)
        intr.update_with_defaults()
        self.status = "AI model yükleniyor (ilk açılışta ~10-60 sn)"
        cam = Picamera2(imx.camera_num)
        fps = min(float(c.get("fps", 20)), float(intr.inference_rate or 30))
        conf = cam.create_video_configuration(
            main={"size": (c["width"], c["height"]), "format": "RGB888"},
            lores={"size": LORES, "format": "YUV420"},
            controls={"FrameRate": fps}, buffer_count=12,
            transform=Transform(hflip=c.get("hflip", False), vflip=c.get("vflip", False)))
        cam.configure(conf)
        cam.start_recording(JpegEncoder(q=int(c.get("jpeg_quality", 80))), FileOutput(self.buf))
        self.picam2, self.imx, self.intr = cam, imx, intr
        self.backend = "imx500"
        self.status = "çalışıyor (AI)"
        log.info("AI Kamera (IMX500) başladı, model=%s", c["model"])

    def _imx500_loop(self):
        import numpy as np
        cam, imx, intr = self.picam2, self.imx, self.intr
        thr = float(self.cfg.get("threshold", 0.55))
        maxn = int(self.cfg.get("max_detections", 10))
        W, H = self.cfg["width"], self.cfg["height"]
        n, t0 = 0, time.monotonic()
        while not self._halt.is_set():
            req = self._capture(cam)
            try:
                md = req.get_metadata()
                gray = self._lores_gray(req).copy() if self.motion_enabled else None
            finally:
                req.release()
            out = imx.get_outputs(md, add_batch=True) if self.detect_enabled else None
            if out is None:
                self._process([], gray, time.monotonic())
                continue
            _, in_h = imx.get_input_size()
            boxes, scores, classes = out[0][0], out[1][0], out[2][0]
            if intr.bbox_normalization:
                boxes = boxes / in_h
            if intr.bbox_order == "xy":
                boxes = boxes[:, [1, 0, 3, 2]]
            dets = []
            for box, score, cls in zip(boxes, scores, classes):
                if score < thr:
                    continue
                # hflip/vflip sensörde uygulanır; ağ zaten çevrilmiş görüntüyü görür,
                # bu yüzden koordinatları ayrıca çevirmiyoruz (çift çevirme olurdu).
                x, y, w, h = imx.convert_inference_coords(tuple(box), md, cam)
                ci = int(cls)
                name = self.labels[ci] if 0 <= ci < len(self.labels) else str(ci)
                if name == "-":
                    continue
                dets.append({"label": name, "label_tr": TR.get(name, name),
                             "score": round(float(score), 2),
                             "box": [round(x / W, 4), round(y / H, 4), round(w / W, 4), round(h / H, 4)]})
            dets.sort(key=lambda d: -d["score"])
            self.detections = dets[:maxn]
            self.det_time = time.monotonic()
            self._process(self.detections, gray, time.monotonic())
            n += 1
            if n >= 10:
                now = time.monotonic()
                self.infer_fps = round(n / (now - t0), 1)
                n, t0 = 0, now
        _ = np  # numpy imx500 çıktıları için gerekli

    # ---- normal picamera2 --------------------------------------------
    def _start_picamera2(self):
        from picamera2 import Picamera2
        from picamera2.encoders import JpegEncoder
        from picamera2.outputs import FileOutput
        from libcamera import Transform
        c = self.cfg
        cam = Picamera2()
        conf = cam.create_video_configuration(
            main={"size": (c["width"], c["height"])}, lores={"size": LORES, "format": "YUV420"},
            controls={"FrameRate": float(c.get("fps", 20))},
            transform=Transform(hflip=c.get("hflip", False), vflip=c.get("vflip", False)))
        cam.configure(conf)
        cam.start_recording(JpegEncoder(q=int(c.get("jpeg_quality", 80))), FileOutput(self.buf))
        self.picam2 = cam
        self.backend = "picamera2"
        self.status = "çalışıyor (AI yok, hareket takibi var)"

    def _picamera2_loop(self):
        cam = self.picam2
        while not self._halt.is_set():
            req = self._capture(cam)
            try:
                gray = self._lores_gray(req).copy() if self.motion_enabled else None
            finally:
                req.release()
            self._process([], gray, time.monotonic())

    # ---- USB kamera --------------------------------------------------
    def _opencv_loop(self):
        import cv2
        c = self.cfg
        cap = cv2.VideoCapture(0)
        if not cap.isOpened():
            raise RuntimeError("USB kamera yok")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, c["width"])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, c["height"])
        self.backend = "opencv"
        self.status = "çalışıyor (USB, AI yok, hareket takibi var)"
        q = [int(cv2.IMWRITE_JPEG_QUALITY), int(c.get("jpeg_quality", 80))]
        while not self._halt.is_set():
            ok, fr = cap.read()
            if not ok:
                time.sleep(0.1)
                continue
            ok, jpg = cv2.imencode(".jpg", fr, q)
            if ok:
                self.buf.write(jpg.tobytes())
            if self.motion_enabled:
                g = cv2.resize(cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY), LORES, interpolation=cv2.INTER_AREA)
                self._process([], g, time.monotonic())
            time.sleep(1.0 / max(1, c.get("fps", 20)))

    def run(self):
        if not self.cfg.get("enabled", True):
            self.status = "kapalı (config)"
            return
        while not self._halt.is_set():
            self._try_all()
            if self._halt.is_set():
                return
            self.backend = "none"
            self.status = "kamera bulunamadı — 5 sn sonra yeniden denenecek"
            self._halt.wait(5.0)

    def _try_all(self):
        want = self.cfg.get("backend", "auto")
        order = ["imx500", "picamera2", "opencv"] if want == "auto" else [want]
        for b in order:
            try:
                if b == "imx500":
                    self._start_imx500()
                    self.imx500_ok = True
                    self._imx500_loop()
                    return
                if b == "picamera2":
                    self._start_picamera2()
                    self._picamera2_loop()
                    return
                if b == "opencv":
                    self._opencv_loop()
                    return
            except Exception as e:
                log.warning("Kamera '%s' başlatılamadı/durdu: %s", b, e)
                self._close_picam()
                if b == "imx500" and self.imx500_ok:
                    return                         # AI kamera daha önce çalıştı → AI'sız yedeğe düşme, yeniden dene

    def _close_picam(self):
        if self.picam2 is not None:
            try:
                self.picam2.stop_recording()
            except Exception:
                pass
            try:
                self.picam2.close()
            except Exception:
                pass
            self.picam2 = None

    def stop(self):
        self._halt.set()
        self._close_picam()

    def snapshot(self) -> dict:
        fresh = time.monotonic() - self.det_time < 1.0
        tfresh = time.monotonic() - self.track_time < 1.0
        return {"backend": self.backend, "status": self.status,
                "detect_enabled": self.detect_enabled, "motion_enabled": self.motion_enabled,
                "motion_paused": self.motion_paused, "ai_available": self.backend == "imx500",
                "tracks": self.tracks if tfresh else [],
                "target_id": self.target_id, "target_lost": self.target_lost_since is not None,
                "detections": self.detections if fresh and self.detect_enabled else [],
                "infer_fps": self.infer_fps, "frames": self.buf.count,
                "size": [self.cfg.get("width"), self.cfg.get("height")]}
