import cv2
import base64
import threading


VISION_KEYWORDS = ["see", "look", "describe what", "in front of you", "what is this", "what's this", "looking at"]
CONTINUOUS_TOGGLE_KEYWORDS = ["continuous mode", "always watch", "keep looking", "stop watching", "stop looking"]


class CameraManager:
    def __init__(self, camera_index=0, capture_interval=5.0):
        self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            print("WARNING: Could not open camera")
        self.capture_interval = capture_interval
        self.continuous = False
        self._latest_frame = None
        self._lock = threading.Lock()
        self._thread = threading.Thread(target=self._continuous_loop, daemon=True)
        self._thread.start()

    def _continuous_loop(self):
        import time
        while True:
            if self.continuous and self.cap.isOpened():
                ret, frame = self.cap.read()
                if ret:
                    with self._lock:
                        self._latest_frame = frame
            time.sleep(self.capture_interval)

    def capture_frame(self):
        if not self.cap.isOpened():
            return None
        # Flush stale buffered frames so we get the current view
        for _ in range(4):
            self.cap.grab()
        ret, frame = self.cap.read()
        if ret:
            with self._lock:
                self._latest_frame = frame
            return frame
        return None

    def get_latest_frame_b64(self):
        with self._lock:
            frame = self._latest_frame
        if frame is None:
            return None
        frame = cv2.resize(frame, (640, 480))
        _, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        return base64.b64encode(buf).decode('utf-8')

    def toggle_continuous(self):
        self.continuous = not self.continuous
        state = "ON" if self.continuous else "OFF"
        print(f"[Vision] Continuous mode: {state}")
        return self.continuous

    def is_vision_request(self, text):
        lower = text.lower()
        return any(kw in lower for kw in VISION_KEYWORDS)

    def is_continuous_toggle(self, text):
        lower = text.lower()
        return any(kw in lower for kw in CONTINUOUS_TOGGLE_KEYWORDS)

    def release(self):
        self.cap.release()
