import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2
import numpy as np
import threading
import time
import torch


RTSP_SOURCES = {
    "cam1": "rtsp://192.168.100.135:8554/cam0",
    "cam2": "rtsp://192.168.100.135:8554/cam2",
    "cam3": "rtsp://192.168.100.135:8554/cam4",
    "cam4": "rtsp://192.168.100.135:8554/cam6"
}

TARGET_FPS = 15
ALPHA = 0.3


# ==============================
# GStreamer Capture (KEY FIX)
# ==============================
def create_gstreamer_capture(rtsp_url):
    pipeline = (
        f"rtspsrc location={rtsp_url} latency=0 ! "
        "rtph264depay ! decodebin ! videoconvert ! appsink drop=true sync=false"
    )

    cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)

    if not cap.isOpened():
        print(f"[ERROR] Failed to open {rtsp_url}")
    else:
        print(f"[OK] Connected (GStreamer) {rtsp_url}")

    return cap


class MultiCamPersonTracker(Node):

    def __init__(self):
        super().__init__('multi_cam_person_tracker')

        self.bridge = CvBridge()

        self.model = YOLO("yolov8n.pt")

        if torch.cuda.is_available():
            self.model.to("cuda")
            self.get_logger().info("YOLO running on GPU")
        else:
            self.get_logger().warn("YOLO running on CPU")

        self.caps = {}
        self.frame_locks = {}
        self.latest_frames = {}
        self.image_pubs = {}
        self.person_pubs = {}
        self.smoothed_values = {}

        # ----------------------------
        # INIT CAMERAS (GSTREAMER)
        # ----------------------------
        for cam in RTSP_SOURCES:

            self.caps[cam] = create_gstreamer_capture(RTSP_SOURCES[cam])

            self.frame_locks[cam] = threading.Lock()
            self.latest_frames[cam] = None

            self.image_pubs[cam] = self.create_publisher(
                CompressedImage,
                f"/{cam}/yolo/annotated/compressed",
                10
            )

            self.person_pubs[cam] = self.create_publisher(
                String,
                f"/{cam}/detected_persons",
                10
            )

            self.smoothed_values[cam] = {
                "cx": None,
                "width": None
            }

            threading.Thread(
                target=self.capture_loop,
                args=(cam,),
                daemon=True
            ).start()

            threading.Thread(
                target=self.yolo_loop,
                args=(cam,),
                daemon=True
            ).start()

        self.get_logger().info("Multi-camera tracker (GStreamer) ready.")

    # ----------------------------
    # CAPTURE LOOP (WITH RECONNECT)
    # ----------------------------
    def capture_loop(self, cam_name):

        while rclpy.ok():

            cap = self.caps[cam_name]
            ret, frame = cap.read()

            if not ret:
                print(f"[WARN] Reconnecting {cam_name}...")
                self.caps[cam_name] = create_gstreamer_capture(
                    RTSP_SOURCES[cam_name]
                )
                time.sleep(0.5)
                continue

            with self.frame_locks[cam_name]:
                self.latest_frames[cam_name] = frame

    # ----------------------------
    # YOLO LOOP
    # ----------------------------
    def yolo_loop(self, cam_name):

        frame_interval = 1.0 / TARGET_FPS

        while rclpy.ok():
            start = time.time()

            frame = None
            with self.frame_locks[cam_name]:
                if self.latest_frames[cam_name] is not None:
                    frame = self.latest_frames[cam_name].copy()
                    self.latest_frames[cam_name] = None

            if frame is not None:
                self.process_frame(cam_name, frame)
            else:
                time.sleep(0.002)

            elapsed = time.time() - start
            if elapsed < frame_interval:
                time.sleep(frame_interval - elapsed)

    # ----------------------------
    # PROCESS FRAME
    # ----------------------------
    def process_frame(self, cam_name, frame):

        h, w = frame.shape[:2]

        # Resize for performance
        if max(h, w) > 640:
            scale = 640 / max(h, w)
            frame = cv2.resize(frame, (int(w * scale), int(h * scale)))
            h, w = frame.shape[:2]

        results = self.model.track(
            frame,
            imgsz=416,
            classes=[0],
            persist=True,
            tracker="bytetrack.yaml",
            verbose=False
        )

        annotated = frame.copy()
        persons_list = []

        largest_area = 0
        selected_person = None

        for r in results:
            if r.boxes is None or r.boxes.id is None:
                continue

            for box, track_id, conf in zip(
                r.boxes.xyxy,
                r.boxes.id,
                r.boxes.conf
            ):
                x1, y1, x2, y2 = map(int, box)

                width = x2 - x1
                height = y2 - y1
                area = width * height

                if area > largest_area:
                    largest_area = area
                    selected_person = (track_id, x1, y1, x2, y2, conf)

        if selected_person is not None:

            track_id, x1, y1, x2, y2, conf = selected_person

            cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)

            label = f"ID {int(track_id)} {conf:.2f}"
            cv2.putText(
                annotated,
                label,
                (x1, y1 - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 0),
                2
            )

            width_norm = (x2 - x1) / w
            cx_norm = ((x1 + x2) / 2.0) / w

            prev = self.smoothed_values[cam_name]

            if prev["cx"] is None:
                smoothed_cx = cx_norm
                smoothed_width = width_norm
            else:
                smoothed_cx = (
                    ALPHA * cx_norm +
                    (1 - ALPHA) * prev["cx"]
                )
                smoothed_width = (
                    ALPHA * width_norm +
                    (1 - ALPHA) * prev["width"]
                )

            self.smoothed_values[cam_name]["cx"] = smoothed_cx
            self.smoothed_values[cam_name]["width"] = smoothed_width

            persons_list.append(
                f"{int(track_id)},{smoothed_cx:.4f},{smoothed_width:.4f},{conf:.2f}"
            )

        msg = String()
        msg.data = ";".join(persons_list)
        self.person_pubs[cam_name].publish(msg)

        img_msg = self.bridge.cv2_to_compressed_imgmsg(annotated)
        self.image_pubs[cam_name].publish(img_msg)

    # ----------------------------
    def destroy_node(self):
        for cap in self.caps.values():
            cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = MultiCamPersonTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()