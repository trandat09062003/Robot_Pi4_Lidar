import os
import threading
import time
from collections import deque

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None


class CameraVisionManager:
    """Hot-plug Camera Pi / USB Webcam capture + YOLOv4-tiny (or HOG) person detection."""

    def __init__(self, logger, models_dir: str, alerts_dir: str, get_pose_cb=None, on_person_cb=None):
        self.logger = logger
        self.models_dir = models_dir
        self.alerts_dir = alerts_dir
        self.get_pose_cb = get_pose_cb
        self.on_person_cb = on_person_cb

        os.makedirs(self.alerts_dir, exist_ok=True)

        self.lock = threading.Lock()
        self.frame_lock = threading.Lock()
        self.running = True

        self.raw_frame = None
        self.raw_frame_id = 0
        self.jpeg_bytes = None
        self.ok = False
        self.source = 'none'
        self.fps = 0.0
        self.msg = 'Chưa nhận Camera Pi (/dev/video0)'

        # Vision / Person detection state
        self.vision_enabled = True
        self.auto_alarm_on_person = True
        self.detector_name = 'none'
        self.infer_ms = 0.0
        self.last_boxes = []  # [(x1, y1, x2, y2, conf), ...]
        self.last_detect_time = 0.0
        self.last_person_seen_time = 0.0
        self.person_detected = False
        self.person_count = 0
        self.person_max_conf = 0.0
        self.last_alert_save_time = 0.0
        self.alerts = deque(maxlen=30)

        self._net = None
        self._out_layers = None
        self._hog = None
        self.detector_name = 'loading' if cv2 is not None else 'unavailable'
        self._load_existing_alerts()

        self.cap_thread = threading.Thread(target=self._capture_loop, daemon=True)
        self.det_thread = threading.Thread(target=self._detect_loop, daemon=True)
        self.cap_thread.start()
        self.det_thread.start()

    def _init_detector(self):
        if cv2 is None:
            self.detector_name = 'unavailable'
            return
        try:
            cv2.setNumThreads(2)
        except Exception:
            pass

        cfg = os.path.join(self.models_dir, 'yolov4-tiny.cfg')
        wgt = os.path.join(self.models_dir, 'yolov4-tiny.weights')
        if os.path.isfile(cfg) and os.path.isfile(wgt):
            try:
                net = cv2.dnn.readNetFromDarknet(cfg, wgt)
                net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
                net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)
                names = net.getLayerNames()
                out_layers = [names[i - 1] for i in net.getUnconnectedOutLayers().flatten()]
                self._net = net
                self._out_layers = out_layers
                self.detector_name = 'YOLOv4-tiny'
                self.logger.info('Đã nạp mô hình nhận diện người YOLOv4-tiny (OpenCV DNN)')
                return
            except Exception as e:
                self.logger.warn(f'Không nạp được YOLOv4-tiny ({e}), chuyển sang OpenCV HOG')

        hog = cv2.HOGDescriptor()
        hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self._hog = hog
        self.detector_name = 'OpenCV-HOG'
        self.logger.info('Đã nạp bộ nhận diện người OpenCV HOG')

    def _load_existing_alerts(self):
        try:
            files = sorted(
                [f for f in os.listdir(self.alerts_dir) if f.endswith('.jpg')],
                reverse=True,
            )[:30]
            for fn in reversed(files):
                self.alerts.append({
                    'id': fn,
                    'time': fn.replace('person_', '').replace('.jpg', ''),
                    'count': 1,
                    'conf': 0.0,
                    'x': 0.0,
                    'y': 0.0,
                    'image_url': f'/api/alerts/{fn}',
                })
        except OSError:
            pass

    def _find_camera_devices(self):
        candidates = []
        v4l_dir = '/sys/class/video4linux'
        if os.path.isdir(v4l_dir):
            for name in sorted(os.listdir(v4l_dir)):
                if not name.startswith('video'):
                    continue
                if not name[5:].isdigit():
                    continue
                label_path = os.path.join(v4l_dir, name, 'name')
                label = ''
                try:
                    with open(label_path, 'r', encoding='utf-8') as f:
                        label = f.read().strip()
                except OSError:
                    pass
                if label.startswith('bcm2835-'):
                    continue
                candidates.append((f'/dev/{name}', label or name))
        return candidates

    def _open_capture(self, dev_path: str, use_mjpg: bool = True):
        """Open a V4L2 camera device, preferring MJPG to reduce USB 2.0 bandwidth/power on Pi 4."""
        cap = cv2.VideoCapture(dev_path, cv2.CAP_V4L2)
        if not cap.isOpened():
            cap.release()
            return None, None
        try:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass
        if use_mjpg:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        cap.set(cv2.CAP_PROP_FPS, 15)

        ok_read, frame = cap.read()
        if not ok_read or frame is None:
            cap.release()
            return None, None
        return cap, frame

    def _capture_loop(self):
        if cv2 is None:
            with self.lock:
                self.msg = 'Thiếu python3-opencv để đọc Camera'
            return

        while self.running:
            devices = self._find_camera_devices()
            if not devices:
                with self.lock:
                    self.ok = False
                    self.jpeg_bytes = None
                    self.source = 'none'
                    self.fps = 0.0
                    self.person_detected = False
                    self.person_count = 0
                    self.msg = 'Chưa nhận Camera Pi (/dev/video0)'
                time.sleep(3.0)
                continue

            opened = False
            for dev_path, dev_label in devices:
                cap, frame = self._open_capture(dev_path, use_mjpg=True)
                mode_tag = 'MJPG'
                if cap is None:
                    cap, frame = self._open_capture(dev_path, use_mjpg=False)
                    mode_tag = 'default'
                if cap is None:
                    continue

                opened = True
                self.logger.info(f'Đã kết nối Camera: {dev_path} ({dev_label}, {mode_tag})')
                frame_cnt = 0
                fps_t0 = time.monotonic()
                fail_count = 0

                while self.running:
                    if frame is None:
                        ok_read, frame = cap.read()
                        if not ok_read or frame is None:
                            frame = None
                            if not os.path.exists(dev_path):
                                break
                            fail_count += 1
                            if fail_count >= 5:
                                break
                            time.sleep(0.05)
                            continue
                    fail_count = 0

                    with self.frame_lock:
                        self.raw_frame = frame.copy()
                        self.raw_frame_id += 1

                    annotated = self._annotate_frame(frame)
                    frame = None
                    enc_ok, buf = cv2.imencode('.jpg', annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
                    if enc_ok:
                        jpg = buf.tobytes()
                        frame_cnt += 1
                        now = time.monotonic()
                        elapsed = now - fps_t0
                        cur_fps = None
                        if elapsed >= 1.0:
                            cur_fps = round(frame_cnt / elapsed, 1)
                            frame_cnt = 0
                            fps_t0 = now
                        with self.lock:
                            self.jpeg_bytes = jpg
                            self.ok = True
                            self.source = f'{dev_path} ({dev_label})'
                            self.msg = ''
                            if cur_fps is not None:
                                self.fps = cur_fps
                    time.sleep(0.03)

                cap.release()
                break

            if not opened:
                with self.lock:
                    self.ok = False
                    self.jpeg_bytes = None
                    self.source = 'none'
                    self.fps = 0.0
                    self.person_detected = False
                    self.person_count = 0
                    self.msg = 'Không mở được thiết bị Camera (/dev/video*)'
                time.sleep(3.0)

    def _annotate_frame(self, frame):
        with self.lock:
            enabled = self.vision_enabled
            fresh = (time.monotonic() - self.last_detect_time) < 1.8
            boxes = list(self.last_boxes) if (enabled and fresh) else []
            det_name = self.detector_name

        if not enabled:
            return frame

        out = frame.copy()
        h, w = out.shape[:2]
        for (x1, y1, x2, y2, conf) in boxes:
            cv2.rectangle(out, (x1, y1), (x2, y2), (0, 65, 255), 2)
            label = f'NGUOI {int(conf * 100)}%'
            cv2.rectangle(out, (x1, max(0, y1 - 24)), (min(w, x1 + 145), y1), (0, 65, 255), -1)
            cv2.putText(out, label, (x1 + 4, max(16, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 2)

        if boxes:
            cv2.rectangle(out, (0, 0), (w, 32), (0, 0, 200), -1)
            cv2.putText(out, f'CANH BAO: PHAT HIEN {len(boxes)} NGUOI ({det_name})',
                        (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2)
        else:
            cv2.putText(out, f'{det_name} | Giam sat: An toan',
                        (10, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (80, 235, 120), 1)
        return out

    def _detect_loop(self):
        if cv2 is None:
            return
        self._init_detector()
        last_seen_id = 0
        while self.running:
            with self.lock:
                enabled = self.vision_enabled
                cam_ok = self.ok
            if not enabled or not cam_ok:
                time.sleep(0.25)
                continue

            with self.frame_lock:
                fid = self.raw_frame_id
                frame = self.raw_frame.copy() if (self.raw_frame is not None and fid != last_seen_id) else None

            if frame is None:
                time.sleep(0.05)
                continue
            last_seen_id = fid

            t0 = time.monotonic()
            boxes = self._run_person_detect(frame)
            dt_ms = round((time.monotonic() - t0) * 1000.0, 1)

            now = time.monotonic()
            detected = len(boxes) > 0
            max_conf = max((b[4] for b in boxes), default=0.0)

            with self.lock:
                self.last_boxes = boxes
                self.last_detect_time = now
                self.infer_ms = dt_ms
                self.person_detected = detected
                self.person_count = len(boxes)
                self.person_max_conf = round(float(max_conf), 2)
                if detected:
                    self.last_person_seen_time = now

            if detected and (now - self.last_alert_save_time) >= 4.0:
                self.last_alert_save_time = now
                self._record_alert(frame, boxes, max_conf)

            # Throttle AI inference on Pi 4 to avoid 100% CPU heat / power droop on USB rail
            time.sleep(0.35)

    def _run_person_detect(self, frame):
        h, w = frame.shape[:2]
        if self._net is not None:
            blob = cv2.dnn.blobFromImage(frame, 1.0 / 255.0, (320, 320), swapRB=True, crop=False)
            self._net.setInput(blob)
            outs = self._net.forward(self._out_layers)
            raw_boxes = []
            confs = []
            for out in outs:
                for det in out:
                    scores = det[5:]
                    class_id = int(np.argmax(scores))
                    conf = float(scores[class_id])
                    if class_id == 0 and conf >= 0.45:
                        cx = int(det[0] * w)
                        cy = int(det[1] * h)
                        bw = int(det[2] * w)
                        bh = int(det[3] * h)
                        x1 = max(0, cx - bw // 2)
                        y1 = max(0, cy - bh // 2)
                        raw_boxes.append([x1, y1, bw, bh])
                        confs.append(conf)
            idxs = cv2.dnn.NMSBoxes(raw_boxes, confs, 0.45, 0.40)
            results = []
            if len(idxs) > 0:
                for i in np.array(idxs).flatten():
                    x1, y1, bw, bh = raw_boxes[i]
                    results.append((x1, y1, min(w - 1, x1 + bw), min(h - 1, y1 + bh), confs[i]))
            return results

        if self._hog is not None:
            small = cv2.resize(frame, (320, 240))
            rects, weights = self._hog.detectMultiScale(small, winStride=(8, 8), padding=(4, 4), scale=1.08)
            sx, sy = w / 320.0, h / 240.0
            results = []
            for (x, y, rw, rh), wt in zip(rects, weights):
                conf = min(0.99, float(wt))
                if conf >= 0.55:
                    results.append((int(x * sx), int(y * sy), int((x + rw) * sx), int((y + rh) * sy), conf))
            return results

        return []

    def _record_alert(self, frame, boxes, max_conf):
        ts_str = time.strftime('%Y%m%d_%H%M%S')
        human_time = time.strftime('%H:%M:%S %d/%m')
        fname = f'person_{ts_str}.jpg'
        fpath = os.path.join(self.alerts_dir, fname)

        annotated = frame.copy()
        for (x1, y1, x2, y2, conf) in boxes:
            cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 65, 255), 2)
            cv2.putText(annotated, f'NGUOI {int(conf * 100)}%', (x1, max(18, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 65, 255), 2)
        cv2.imwrite(fpath, annotated, [int(cv2.IMWRITE_JPEG_QUALITY), 85])

        # Prune old files > 30
        try:
            files = sorted(f for f in os.listdir(self.alerts_dir) if f.endswith('.jpg'))
            for old in files[:-30]:
                os.remove(os.path.join(self.alerts_dir, old))
        except OSError:
            pass

        rx, ry, ryaw = (0.0, 0.0, 0.0)
        if self.get_pose_cb:
            rx, ry, ryaw = self.get_pose_cb()

        entry = {
            'id': fname,
            'time': human_time,
            'count': len(boxes),
            'conf': round(float(max_conf) * 100, 1),
            'x': round(rx, 2),
            'y': round(ry, 2),
            'image_url': f'/api/alerts/{fname}',
        }
        with self.lock:
            self.alerts.appendleft(entry)
            trigger_alarm = self.auto_alarm_on_person

        self.logger.warn(f'CANH BAO: Phat hien {len(boxes)} nguoi ({entry["conf"]}%) tai ({entry["x"]}, {entry["y"]})')
        if self.on_person_cb:
            self.on_person_cb(entry, trigger_alarm)

    def set_config(self, enabled: bool, auto_alarm: bool) -> dict:
        with self.lock:
            self.vision_enabled = bool(enabled)
            self.auto_alarm_on_person = bool(auto_alarm)
            if not self.vision_enabled:
                self.last_boxes = []
                self.person_detected = False
                self.person_count = 0
        return self.get_status()

    def get_snapshot(self):
        with self.lock:
            return self.ok, self.jpeg_bytes

    def get_alerts(self):
        with self.lock:
            return list(self.alerts)

    def clear_alerts(self):
        with self.lock:
            self.alerts.clear()
        try:
            for f in os.listdir(self.alerts_dir):
                if f.endswith('.jpg'):
                    os.remove(os.path.join(self.alerts_dir, f))
        except OSError:
            pass

    def get_alert_image(self, filename: str):
        safe = os.path.basename(filename)
        if not safe.endswith('.jpg'):
            return None
        path = os.path.join(self.alerts_dir, safe)
        if not os.path.isfile(path):
            return None
        try:
            with open(path, 'rb') as f:
                return f.read()
        except OSError:
            return None

    def get_status(self):
        with self.lock:
            return {
                'cam_ok': self.ok,
                'cam_source': self.source,
                'cam_fps': self.fps,
                'cam_msg': self.msg,
                'vision_enabled': self.vision_enabled,
                'auto_alarm_on_person': self.auto_alarm_on_person,
                'detector_name': self.detector_name,
                'infer_ms': self.infer_ms,
                'person_detected': self.person_detected,
                'person_count': self.person_count,
                'person_max_conf': self.person_max_conf,
                'last_person_seen_time': self.last_person_seen_time,
                'alerts_count': len(self.alerts),
            }

    def stop(self):
        self.running = False
