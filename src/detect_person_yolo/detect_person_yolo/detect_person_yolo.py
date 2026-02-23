import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from geometry_msgs.msg import Point
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import numpy as np
import threading
import time
import os
from ament_index_python.packages import get_package_share_directory


class DetectPersonYOLO(Node):
    def __init__(self):
        super().__init__('detect_person_yolo')

        pkg_path = get_package_share_directory('detect_person_yolo')
        model_path = os.path.join(pkg_path, 'models', 'yolov8n.pt')

        if not os.path.exists(model_path):
            self.get_logger().error(f"YOLO model not found: {model_path}")
            raise FileNotFoundError(model_path)

        self.model = YOLO(model_path)
        self.get_logger().info(f"Loaded YOLO model from {model_path}")

        self.bridge = CvBridge()
        self.latest_frame = None
        self.frame_lock = threading.Lock()

        # Subscriber
        self.subscription = self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self.image_callback,
            qos_profile_sensor_data
        )

        # Publishers
        self.image_pub = self.create_publisher(CompressedImage, '/yolo/annotated/compressed', 10)
        self.target_pub = self.create_publisher(Point, '/person_target', 10)

        self.running = True
        self.worker_thread = threading.Thread(target=self.yolo_loop, daemon=True)
        self.worker_thread.start()

    def image_callback(self, msg: CompressedImage):
        np_arr = np.frombuffer(msg.data, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        if frame is not None:
            with self.frame_lock:
                self.latest_frame = frame

    def yolo_loop(self):
        while rclpy.ok() and self.running:
            frame = None
            with self.frame_lock:
                if self.latest_frame is not None:
                    frame = self.latest_frame.copy()
                    self.latest_frame = None
            if frame is not None:
                self.process_frame(frame)
            else:
                time.sleep(0.001)

    def process_frame(self, frame):
        h, w = frame.shape[:2]
        if max(h, w) > 640:
            scale = 640 / max(h, w)
            frame = cv2.resize(frame, (int(w * scale), int(h * scale)))
            h, w = frame.shape[:2]

        results = self.model.track(frame, imgsz=416, classes=[0], persist=True, tracker="bytetrack.yaml", verbose=False)
        annotated = frame.copy()
        best_width = 0.0
        best_target = None

        for r in results:
            if r.boxes is None or r.boxes.id is None:
                continue
            for box, track_id, conf in zip(r.boxes.xyxy, r.boxes.id, r.boxes.conf):
                x1, y1, x2, y2 = map(int, box)
                cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
                label = f"ID {int(track_id)} {conf:.2f}"
                cv2.putText(annotated, label, (x1, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

                width = (x2 - x1) / w
                cx = ((x1 + x2) / 2.0) / w
                if width > best_width:
                    best_width = width
                    best_target = (track_id, cx, width, conf)

        if best_target is not None:
            track_id, cx, width, conf = best_target
            msg = Point()
            msg.x = float(cx)
            msg.y = float(width)
            msg.z = float(track_id)
            self.target_pub.publish(msg)

        img_msg = self.bridge.cv2_to_compressed_imgmsg(annotated)
        self.image_pub.publish(img_msg)

    def destroy_node(self):
        self.running = False
        self.worker_thread.join(timeout=1.0)
        super().destroy_node()


def main():
    rclpy.init()
    node = DetectPersonYOLO()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
