"""Camera + YOLO object detection with tracking, kept loaded on the GPU.

Publishes:   /jeff/detections (vision_msgs/Detection2DArray, pixel coordinates),
             /jeff/camera_info (CameraInfo, only width/height are filled in)
Subscribes:  /jeff/vision/target (String), used by open-vocabulary models
             (YOLO-World / YOLOE) to look for whatever was asked for
"""
import threading
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


class Camera:
    """Grabs frames in a background thread so we always process the newest one."""

    def __init__(self, index: int, width: int, height: int):
        self.cap = cv2.VideoCapture(index)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.frame = None
        self.seq = 0
        self.lock = threading.Lock()
        self.running = self.cap.isOpened()
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            with self.lock:
                self.frame = frame
                self.seq += 1

    def latest(self):
        with self.lock:
            return self.seq, self.frame

    def release(self):
        self.running = False
        self.cap.release()


class DetectorNode(Node):
    def __init__(self):
        super().__init__('detector')
        p = self.declare_parameter
        self.camera_index = p('camera_index', 0).value
        width = p('width', 640).value
        height = p('height', 480).value
        self.fps = p('fps', 15.0).value
        model_path = p('model', 'yolo11n.pt').value
        self.imgsz = p('imgsz', 320).value
        self.conf = p('confidence', 0.4).value
        self.device = p('device', 'cuda:0').value
        self.track = p('track', True).value
        self.show = p('show_window', False).value
        disable_cudnn = p('disable_cudnn', True).value

        import torch
        if disable_cudnn:
            torch.backends.cudnn.enabled = False  # cuDNN 9.3 vs the JetPack 6.1 torch wheel
        if self.device.startswith('cuda') and not torch.cuda.is_available():
            self.get_logger().warn('CUDA not available, running YOLO on the CPU (slow).')
            self.device = 'cpu'

        from ultralytics import YOLO
        self.model = YOLO(model_path)
        self.open_vocab = hasattr(self.model, 'set_classes') and ('world' in model_path or 'yoloe' in model_path)
        self.get_logger().info(f'Loaded {model_path} on {self.device} (open vocabulary: {self.open_vocab})')
        self.pending_target = None

        self.camera = Camera(self.camera_index, width, height)
        if not self.camera.running:
            self.get_logger().error(f'Could not open camera {self.camera_index}')
        self.last_seq = -1

        self.det_pub = self.create_publisher(Detection2DArray, '/jeff/detections', 10)
        self.info_pub = self.create_publisher(CameraInfo, '/jeff/camera_info', 10)
        self.create_subscription(String, '/jeff/vision/target', self.on_target, 10)

        self.warm_up(height, width)
        self.create_timer(1.0 / self.fps, self.tick)

    def warm_up(self, h, w):
        import numpy as np
        t0 = time.time()
        self.model.predict(np.zeros((h, w, 3), dtype=np.uint8), imgsz=self.imgsz,
                           device=self.device, verbose=False)
        self.get_logger().info(f'YOLO warm-up took {time.time() - t0:.1f} s')

    def on_target(self, msg):
        if self.open_vocab:
            self.pending_target = msg.data

    def tick(self):
        if self.pending_target:
            self.model.set_classes([self.pending_target])
            self.get_logger().info(f'Looking for "{self.pending_target}"')
            self.pending_target = None

        seq, frame = self.camera.latest()
        if frame is None or seq == self.last_seq:
            return
        self.last_seq = seq

        kwargs = dict(imgsz=self.imgsz, conf=self.conf, device=self.device, verbose=False)
        if self.track:
            result = self.model.track(frame, persist=True, **kwargs)[0]
        else:
            result = self.model.predict(frame, **kwargs)[0]

        stamp = self.get_clock().now().to_msg()
        h, w = frame.shape[:2]
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = 'camera_link'
        info.width, info.height = w, h
        self.info_pub.publish(info)

        out = Detection2DArray()
        out.header = info.header
        boxes = result.boxes
        ids = boxes.id.int().tolist() if boxes.id is not None else [None] * len(boxes)
        for xywh, cls, conf, track_id in zip(boxes.xywh.tolist(), boxes.cls.int().tolist(),
                                             boxes.conf.tolist(), ids):
            det = Detection2D()
            det.header = out.header
            det.id = '' if track_id is None else str(track_id)
            det.bbox.center.position.x = xywh[0]
            det.bbox.center.position.y = xywh[1]
            det.bbox.size_x = xywh[2]
            det.bbox.size_y = xywh[3]
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = result.names[cls]
            hyp.hypothesis.score = float(conf)
            det.results.append(hyp)
            out.detections.append(det)
        self.det_pub.publish(out)

        if self.show:
            cv2.imshow('Jeff detections', result.plot())
            cv2.waitKey(1)

    def destroy_node(self):
        self.camera.release()
        if self.show:
            cv2.destroyAllWindows()
        super().destroy_node()


def main():
    rclpy.init()
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
