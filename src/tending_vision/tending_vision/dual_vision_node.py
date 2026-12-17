#!/usr/bin/env python3
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Int32
from cv_bridge import CvBridge


class DualCameraVisionNode(Node):
    def __init__(self):
        super().__init__('dual_vision_node')
        self.bridge = CvBridge()

        # Camera 1 (Input Tray): (0.08, 0.21, 0.48), HFOV=0.85 rad
        self.in_cam_x, self.in_cam_y, self.in_cam_z = 0.03, 0.20, 0.48
        self.in_fpx = 320.0 / math.tan(0.85 / 2.0)
        self.part_top_z = 0.042  # tray (0.010) + part (0.016)

        self.input_frame = None
        self.insp_frame = None

        self.create_subscription(Image, '/input_camera/image_raw', self.input_cb, 10)
        self.create_subscription(Image, '/inspection_camera/image_raw', self.insp_cb, 10)

        self.pose_pub = self.create_publisher(PoseStamped, '/tending/input_part_pose', 10)
        self.count_pub = self.create_publisher(Int32, '/tending/input_part_count', 10)
        self.insp_pub = self.create_publisher(String, '/tending/inspection_result', 10)

        self.create_timer(0.1, self.process_and_display)
        self.get_logger().info('Dual-Camera Vision Node ready (Tray-Locked Localization + Hole Inspection)')

    def input_cb(self, msg):
        self.input_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def insp_cb(self, msg):
        self.insp_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def process_input_camera(self, frame):
        vis = frame.copy()
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # 1. Segment the GREEN input tray first so conveyor/arm are 100% excluded
        green_mask = cv2.inRange(hsv, np.array([35, 55, 40]), np.array([90, 255, 255]))
        tray_fill = cv2.morphologyEx(green_mask, cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
        t_cnts, _ = cv2.findContours(tray_fill, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        parts = []
        if t_cnts:
            tray_cnt = max(t_cnts, key=cv2.contourArea)
            if cv2.contourArea(tray_cnt) > 10000:
                tx, ty, tw, th = cv2.boundingRect(tray_cnt)
                # Shrink slightly inward to avoid tray rim edges
                pad = 12
                tray_roi = np.zeros(frame.shape[:2], dtype=np.uint8)
                cv2.rectangle(tray_roi, (tx + pad, ty + pad), (tx + tw - pad, ty + th - pad), 255, -1)
                cv2.rectangle(vis, (tx + pad, ty + pad), (tx + tw - pad, ty + th - pad), (0, 255, 255), 1)

                # Anything inside the green tray that is NOT green is a workpiece plate
                non_green = cv2.bitwise_and(cv2.bitwise_not(green_mask), tray_roi)
                non_green = cv2.morphologyEx(non_green, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
                non_green = cv2.morphologyEx(non_green, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))

                p_cnts, _ = cv2.findContours(non_green, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                depth = self.in_cam_z - self.part_top_z

                for cnt in p_cnts:
                    area = cv2.contourArea(cnt)
                    if 1200 < area < 9500:
                        rect = cv2.minAreaRect(cnt)
                        (cx, cy), (rw, rh), angle = rect
                        if min(rw, rh) < 15 or (max(rw, rh) / max(1.0, min(rw, rh))) > 1.65:
                            continue
                        wx = self.in_cam_x - (cy - 240.0) * (depth / self.in_fpx)
                        wy = self.in_cam_y - (cx - 320.0) * (depth / self.in_fpx)
                        parts.append((wx, wy, angle, rect))

        parts.sort(key=lambda p: (p[0], p[1]))

        count_msg = Int32()
        count_msg.data = len(parts)
        self.count_pub.publish(count_msg)

        for idx, (wx, wy, angle, rect) in enumerate(parts):
            box = np.int32(cv2.boxPoints(rect))
            color = (0, 255, 0) if idx == 0 else (255, 200, 0)
            cv2.drawContours(vis, [box], 0, color, 2)
            cx, cy = int(rect[0][0]), int(rect[0][1])
            cv2.circle(vis, (cx, cy), 4, (0, 0, 255), -1)
            cv2.putText(vis, f"P{idx+1} ({wx:.3f},{wy:.3f})", (cx - 55, cy - 12),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1)

            if idx == 0:
                pose = PoseStamped()
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.header.frame_id = 'world'
                pose.pose.position.x = float(wx)
                pose.pose.position.y = float(wy)
                pose.pose.position.z = 0.031
                yaw = math.radians(angle)
                pose.pose.orientation.z = math.sin(yaw / 2.0)
                pose.pose.orientation.w = math.cos(yaw / 2.0)
                self.pose_pub.publish(pose)

        cv2.putText(vis, f"CAM 1: INPUT TRAY | Parts: {len(parts)}", (12, 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 0), 2)
        return vis

    def process_inspection_camera(self, frame):
        vis = frame.copy()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        rx1, ry1, rx2, ry2 = 160, 110, 480, 370
        cv2.rectangle(vis, (rx1, ry1), (rx2, ry2), (255, 255, 0), 1)
        roi = gray[ry1:ry2, rx1:rx2]

        # Segment the brighter machined block relative to the conveyor belt's median brightness
        belt_median = int(np.median(roi))
        low_thresh = max(125, min(175, belt_median + 22))
        plate_bin = cv2.inRange(roi, low_thresh, 245)
        plate_bin = cv2.morphologyEx(plate_bin, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))

        contours, _ = cv2.findContours(plate_bin, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        result = "NONE"
        hole_count = 0

        best_cnt = max(contours, key=cv2.contourArea) if contours else None
        if best_cnt is not None and 2500 < cv2.contourArea(best_cnt) < 35000:
            x, y, w, h = cv2.boundingRect(best_cnt)
            inner_mask = np.zeros_like(roi)
            cv2.drawContours(inner_mask, [best_cnt], -1, 255, -1)
            inner_mask = cv2.erode(inner_mask, np.ones((7, 7), np.uint8))

            dark_holes = cv2.inRange(roi, 0, 70)
            holes_in_plate = cv2.bitwise_and(dark_holes, inner_mask)
            h_cnts, _ = cv2.findContours(holes_in_plate, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            for hc in h_cnts:
                if 50 < cv2.contourArea(hc) < 5000:
                    hole_count += 1
                    (hx, hy), hr = cv2.minEnclosingCircle(hc)
                    cv2.circle(vis, (int(hx) + rx1, int(hy) + ry1), int(hr), (0, 255, 255), 2)

            result = "PASS" if hole_count == 1 else "FAIL"
            box_color = (0, 255, 0) if result == "PASS" else (0, 0, 255)
            cv2.rectangle(vis, (x + rx1, y + ry1), (x + w + rx1, y + h + ry1), box_color, 2)
            cv2.putText(vis, f"{result} (Holes: {hole_count})", (x + rx1, y + ry1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, box_color, 2)

        msg = String()
        msg.data = result
        self.insp_pub.publish(msg)

        status_col = (0, 255, 0) if result == "PASS" else ((0, 0, 255) if result == "FAIL" else (200, 200, 200))
        cv2.putText(vis, f"CAM 2: INSPECTION | Status: {result}", (12, 26),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.62, status_col, 2)
        return vis

    def process_and_display(self):
        if self.input_frame is None or self.insp_frame is None:
            return
        v1 = self.process_input_camera(self.input_frame)
        v2 = self.process_inspection_camera(self.insp_frame)
        combined = np.hstack([cv2.resize(v1, (540, 405)), cv2.resize(v2, (540, 405))])
        cv2.imshow("Smart Tending Cell - Dual Camera Vision", combined)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = DualCameraVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
