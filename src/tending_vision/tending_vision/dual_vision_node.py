#!/usr/bin/env python3
import json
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

        # Camera 1 (Input Tray): (0.03, 0.20, 0.48), HFOV=0.85 rad
        self.in_cam_x, self.in_cam_y, self.in_cam_z = 0.03, 0.20, 0.48
        self.in_fpx = 320.0 / math.tan(0.85 / 2.0)
        self.part_top_z = 0.042

        self.input_frame = None
        self.insp_frame = None

        self.telemetry = {
            'state': 'WAITING_SUPERVISOR',
            'beacon': 'GREEN',
            'total': 0,
            'target': 3,
            'accepted': 0,
            'rejected': 0,
            'yield_pct': 0.0,
            'avg_cycle_s': 0.0,
            'interlock': 'OK',
            'uptime_s': 0.0,
        }

        self.create_subscription(Image, '/input_camera/image_raw', self.input_cb, 10)
        self.create_subscription(Image, '/inspection_camera/image_raw', self.insp_cb, 10)
        self.create_subscription(String, '/tending/telemetry', self.telemetry_cb, 10)

        self.pose_pub = self.create_publisher(PoseStamped, '/tending/input_part_pose', 10)
        self.count_pub = self.create_publisher(Int32, '/tending/input_part_count', 10)
        self.insp_pub = self.create_publisher(String, '/tending/inspection_result', 10)

        self.create_timer(0.1, self.process_and_display)
        self.get_logger().info('Dual-Camera Vision + Live OEE Telemetry HUD ready.')

    def input_cb(self, msg):
        self.input_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def insp_cb(self, msg):
        self.insp_frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

    def telemetry_cb(self, msg):
        try:
            self.telemetry.update(json.loads(msg.data))
        except Exception:
            pass

    def process_input_camera(self, frame):
        vis = frame.copy()
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        green_mask = cv2.inRange(hsv, np.array([35, 55, 40]), np.array([90, 255, 255]))
        tray_fill = cv2.morphologyEx(green_mask, cv2.MORPH_CLOSE, np.ones((25, 25), np.uint8))
        t_cnts, _ = cv2.findContours(tray_fill, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        parts = []
        if t_cnts:
            tray_cnt = max(t_cnts, key=cv2.contourArea)
            if cv2.contourArea(tray_cnt) > 10000:
                tx, ty, tw, th = cv2.boundingRect(tray_cnt)
                pad = 12
                tray_roi = np.zeros(frame.shape[:2], dtype=np.uint8)
                cv2.rectangle(tray_roi, (tx + pad, ty + pad), (tx + tw - pad, ty + th - pad), 255, -1)
                cv2.rectangle(vis, (tx + pad, ty + pad), (tx + tw - pad, ty + th - pad), (0, 255, 255), 1)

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

    def build_telemetry_hud(self, width=1080, height=130):
        hud = np.full((height, width, 3), (24, 28, 34), dtype=np.uint8)
        cv2.line(hud, (0, 0), (width, 0), (70, 82, 98), 2)

        t = self.telemetry
        font = cv2.FONT_HERSHEY_SIMPLEX
        card_bg = (34, 40, 48)
        card_border = (62, 72, 86)
        label_col = (155, 168, 184)

        cards = [
            (12, 322),    # Card 1: FSM State & CNC Stack Light
            (334, 578),   # Card 2: Production Counters
            (590, 830),   # Card 3: Quality Yield & Avg Cycle
            (842, 1068),  # Card 4: Safety Interlock & Uptime
        ]
        for x1, x2 in cards:
            cv2.rectangle(hud, (x1, 12), (x2, height - 12), card_bg, -1)
            cv2.rectangle(hud, (x1, 12), (x2, height - 12), card_border, 1)

        # Card 1: FSM State & CNC Beacon
        beacon = t.get('beacon', 'GREEN')
        beacon_bgr = (40, 220, 60) if beacon == 'GREEN' else ((0, 195, 255) if beacon == 'AMBER' else (40, 50, 240))
        cv2.putText(hud, "FSM STATE & CNC STACK LIGHT", (24, 34), font, 0.44, label_col, 1, cv2.LINE_AA)
        cv2.putText(hud, str(t.get('state', 'INIT'))[:24], (24, 68), font, 0.56, (240, 245, 250), 2, cv2.LINE_AA)
        cv2.circle(hud, (34, 98), 8, beacon_bgr, -1)
        cv2.circle(hud, (34, 98), 9, (220, 225, 230), 1)
        cv2.putText(hud, f"BEACON: {beacon}", (52, 103), font, 0.48, beacon_bgr, 1, cv2.LINE_AA)

        # Card 2: Production Counters
        tot = int(t.get('total', 0))
        target = int(t.get('target', 3))
        acc = int(t.get('accepted', 0))
        rej = int(t.get('rejected', 0))
        cv2.putText(hud, "PRODUCTION COUNT", (346, 34), font, 0.44, label_col, 1, cv2.LINE_AA)
        cv2.putText(hud, f"TOTAL: {tot} / {target}", (346, 68), font, 0.62, (240, 245, 250), 2, cv2.LINE_AA)
        cv2.putText(hud, f"PASS: {acc}", (346, 103), font, 0.54, (60, 230, 80), 2, cv2.LINE_AA)
        cv2.putText(hud, f"FAIL: {rej}", (462, 103), font, 0.54, (60, 75, 245), 2, cv2.LINE_AA)

        # Card 3: Yield % & Avg Cycle Time
        yield_pct = float(t.get('yield_pct', 0.0))
        avg_c = float(t.get('avg_cycle_s', 0.0))
        cv2.putText(hud, "QUALITY YIELD & CYCLE TIME", (602, 34), font, 0.44, label_col, 1, cv2.LINE_AA)
        yield_str = f"YIELD: {yield_pct:.1f}%" if tot > 0 else "YIELD: --.-%"
        cv2.putText(hud, yield_str, (602, 64), font, 0.56, (240, 245, 250), 2, cv2.LINE_AA)
        # Mini yield bar
        bar_x1, bar_x2, bar_y1, bar_y2 = 602, 816, 74, 84
        cv2.rectangle(hud, (bar_x1, bar_y1), (bar_x2, bar_y2), (55, 62, 72), -1)
        if tot > 0:
            fill_w = int((bar_x2 - bar_x1) * max(0.0, min(100.0, yield_pct)) / 100.0)
            bar_col = (50, 220, 70) if yield_pct >= 66.0 else (0, 185, 255)
            cv2.rectangle(hud, (bar_x1, bar_y1), (bar_x1 + fill_w, bar_y2), bar_col, -1)
        avg_str = f"AVG CYCLE: {avg_c:.1f}s" if avg_c > 0 else "AVG CYCLE: --.-s"
        cv2.putText(hud, avg_str, (602, 107), font, 0.48, (185, 215, 245), 1, cv2.LINE_AA)

        # Card 4: Safety Interlock & Uptime
        interlock = str(t.get('interlock', 'OK'))
        il_bgr = (50, 225, 80) if interlock == 'OK' else ((0, 195, 255) if 'ARMED' in interlock else (45, 55, 245))
        cv2.putText(hud, "SAFETY INTERLOCK", (854, 34), font, 0.44, label_col, 1, cv2.LINE_AA)
        cv2.rectangle(hud, (854, 46), (1054, 80), il_bgr, -1)
        txt_col = (15, 20, 25) if interlock != 'FAULT INHIBIT' else (255, 255, 255)
        cv2.putText(hud, interlock, (866, 69), font, 0.56, txt_col, 2, cv2.LINE_AA)
        uptime = float(t.get('uptime_s', 0.0))
        cv2.putText(hud, f"CELL UPTIME: {uptime:.1f}s", (854, 105), font, 0.46, label_col, 1, cv2.LINE_AA)

        return hud

    def process_and_display(self):
        if self.input_frame is None or self.insp_frame is None:
            return
        v1 = self.process_input_camera(self.input_frame)
        v2 = self.process_inspection_camera(self.insp_frame)
        cams = np.hstack([cv2.resize(v1, (540, 405)), cv2.resize(v2, (540, 405))])
        hud = self.build_telemetry_hud(width=1080, height=130)
        dashboard = np.vstack([cams, hud])
        cv2.imshow("Smart Tending Cell - Dual Camera Vision & OEE HUD", dashboard)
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
