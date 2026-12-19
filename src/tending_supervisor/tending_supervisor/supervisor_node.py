#!/usr/bin/env python3
import csv
import json
import math
import os
import re
import subprocess
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty, Float64, Int32, String
from std_srvs.srv import SetBool, Trigger
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class TendingSupervisorNode(Node):
    def __init__(self):
        super().__init__('supervisor_node')

        self.arm_client = ActionClient(
            self, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory'
        )
        self.arm_joints = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5']

        # Publishers: Reject Pusher, Parallel Gripper, Fixture Clock, CNC Stack Light, Telemetry
        self.reject_pub = self.create_publisher(Float64, '/reject_pusher/cmd_pos', 10)
        self.gripper_pub = self.create_publisher(Float64, '/gripper/cmd_pos', 10)
        self.timer_pub = self.create_publisher(Float64, '/fixture_timer/cmd_pos', 10)
        self.beacon_green_pub = self.create_publisher(Float64, '/cnc_beacon/green', 10)
        self.beacon_amber_pub = self.create_publisher(Float64, '/cnc_beacon/amber', 10)
        self.beacon_red_pub = self.create_publisher(Float64, '/cnc_beacon/red', 10)
        self.state_pub = self.create_publisher(String, '/tending/state', 10)
        self.telemetry_pub = self.create_publisher(String, '/tending/telemetry', 10)

        self.part_names = ['part_good_1', 'part_defect_1', 'part_good_2']
        self.attach_pubs = {
            p: self.create_publisher(Empty, f'/tending/attach/{p}', 10) for p in self.part_names
        }
        self.detach_pubs = {
            p: self.create_publisher(Empty, f'/tending/detach/{p}', 10) for p in self.part_names
        }

        # Vision subscriptions
        self.latest_pose = None
        self.latest_insp = "NONE"
        self.input_part_count = 0
        self.create_subscription(PoseStamped, '/tending/input_part_pose', self.pose_cb, 10)
        self.create_subscription(String, '/tending/inspection_result', self.insp_cb, 10)
        self.create_subscription(Int32, '/tending/input_part_count', self.count_cb, 10)

        # Interlock Fault-Injection & Reset Services
        self.fault_injected = False
        self.create_service(SetBool, '/tending/inject_fault', self.inject_fault_cb)
        self.create_service(Trigger, '/tending/reset_fault', self.reset_fault_cb)

        # 5-DOF Arm Kinematics (meters)
        self.z_shoulder = 0.09616
        self.L1 = 0.11423
        self.L2 = 0.12982
        self.L_grip = 0.070

        # Station coordinates (z = center of 22mm block resting on surface)
        self.fixture_xyz = (-0.16, 0.13, 0.032)       # CNC fixture bed top 0.020 + 0.011
        self.conveyor_drop_xyz = (0.21, 0.02, 0.058)  # conveyor top 0.045 + 0.011

        self.remaining_parts = {
            'part_good_1': (-0.045, 0.190),
            'part_defect_1': (0.030, 0.195),
            'part_good_2': (0.105, 0.170),
        }

        self.csv_path = os.path.expanduser('~/smart_tending_ws/cycle_log.csv')
        if not os.path.exists(self.csv_path):
            with open(self.csv_path, 'w', newline='') as f:
                csv.writer(f).writerow([
                    'cycle_id', 'timestamp', 'part_name', 'det_x', 'det_y',
                    'interlock_ok', 'inspection', 'destination', 'cycle_time_s'
                ])

        self.log_lock = threading.Lock()
        self.cycle_id = 0
        self.accepted_count = 0
        self.rejected_count = 0
        self.cycle_times = []
        self.current_state = 'INITIALIZE'
        self.current_beacon = 'GREEN'
        self.start_time = time.time()

        # Publish OEE telemetry & keep stack light latched at 2 Hz
        self.create_timer(0.5, self.publish_telemetry_and_beacon)

        self.get_logger().info('Smart Tending Supervisor ready (Live CNC Beacon + OEE Telemetry + Pipelined Pick).')
        threading.Thread(target=self.run_state_machine, daemon=True).start()

    def pose_cb(self, msg):
        self.latest_pose = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)

    def insp_cb(self, msg):
        self.latest_insp = msg.data

    def count_cb(self, msg):
        self.input_part_count = msg.data

    def inject_fault_cb(self, req, resp):
        self.fault_injected = req.data
        self.publish_telemetry_and_beacon()
        resp.success = True
        resp.message = f'Interlock fault injection set to {self.fault_injected}'
        return resp

    def reset_fault_cb(self, req, resp):
        self.fault_injected = False
        self.publish_telemetry_and_beacon()
        resp.success = True
        resp.message = 'Fault cleared via deliberate operator reset'
        return resp

    def apply_beacon(self, color):
        self.current_beacon = color
        g, a, r = Float64(), Float64(), Float64()
        g.data = 0.038 if color == 'GREEN' else 0.0
        a.data = 0.055 if color == 'AMBER' else 0.0
        r.data = 0.072 if color == 'RED' else 0.0
        self.beacon_green_pub.publish(g)
        self.beacon_amber_pub.publish(a)
        self.beacon_red_pub.publish(r)

    def publish_telemetry_and_beacon(self):
        with self.log_lock:
            acc = self.accepted_count
            rej = self.rejected_count
            tot = acc + rej
            yield_pct = (100.0 * acc / tot) if tot > 0 else 0.0
            avg_cycle = (sum(self.cycle_times) / len(self.cycle_times)) if self.cycle_times else 0.0
            state = self.current_state
            beacon = self.current_beacon

        if 'FAULT' in state:
            interlock = 'FAULT INHIBIT'
        elif self.fault_injected:
            interlock = 'FAULT ARMED'
        else:
            interlock = 'OK'

        payload = {
            'state': state,
            'beacon': beacon,
            'total': tot,
            'target': len(self.part_names),
            'accepted': acc,
            'rejected': rej,
            'yield_pct': round(yield_pct, 1),
            'avg_cycle_s': round(avg_cycle, 1),
            'interlock': interlock,
            'uptime_s': round(time.time() - self.start_time, 1),
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.telemetry_pub.publish(msg)
        self.apply_beacon(beacon)

    def set_state(self, name):
        with self.log_lock:
            self.current_state = name
        if 'FAULT' in name:
            self.apply_beacon('RED')
        elif name == 'PROCESS_TIMED_5S':
            self.apply_beacon('AMBER')
        else:
            self.apply_beacon('GREEN')

        msg = String()
        msg.data = name
        self.state_pub.publish(msg)
        self.publish_telemetry_and_beacon()
        self.get_logger().info(f'[STATE] {name}')

    def ensure_arm_controller_active(self):
        """Verify arm_group_controller is active; auto-activate if inactive after startup."""
        for attempt in range(10):
            if not rclpy.ok():
                return False
            try:
                out = subprocess.check_output(
                    ['ros2', 'control', 'list_controllers'],
                    timeout=4.0, text=True, stderr=subprocess.DEVNULL
                )
                if re.search(r'arm_group_controller.*\bactive\b', out):
                    self.get_logger().info('[OK] arm_group_controller is ACTIVE.')
                    return True
                self.get_logger().warn(
                    f'arm_group_controller not active (check {attempt + 1}/10). Activating...'
                )
                subprocess.run(
                    ['ros2', 'control', 'set_controller_state', 'arm_group_controller', 'active'],
                    timeout=5.0, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                )
            except Exception:
                pass
            time.sleep(1.5)
        self.get_logger().warn('Proceeding after controller check; ensure Gazebo is unpaused.')
        return False

    def attach_part(self, part_name):
        self.attach_pubs[part_name].publish(Empty())
        time.sleep(0.20)

    def detach_part(self, part_name):
        self.detach_pubs[part_name].publish(Empty())
        time.sleep(0.20)

    def solve_ik(self, tx, ty, tz, mode='grasp'):
        """True vertical-plunge analytical IK (wrist pointing straight down along -Z)."""
        r = math.hypot(tx, ty)
        yaw = math.atan2(ty, tx)
        yaw_offset = math.atan2(0.0193, max(0.14, r))
        theta1 = max(-3.14, min(3.14, yaw - yaw_offset))

        if mode == 'lift':
            return [theta1, 0.25, 0.55, 0.0, 1.20]

        desired_pitch = 3.05 if mode == 'hover' else 3.10
        z_goal = tz + (0.068 if mode == 'hover' else -0.006)

        r_w = max(0.08, min(0.235, (r + 0.018) - self.L_grip * math.sin(desired_pitch)))
        z_w = (z_goal - self.z_shoulder) - self.L_grip * math.cos(desired_pitch)

        d = math.hypot(r_w, z_w)
        d = max(abs(self.L1 - self.L2) + 0.005, min(self.L1 + self.L2 - 0.005, d))

        cos_q3 = max(-1.0, min(1.0, (d * d - self.L1 * self.L1 - self.L2 * self.L2) / (2.0 * self.L1 * self.L2)))
        j3 = math.acos(cos_q3)
        j2 = math.atan2(r_w, z_w) - math.atan2(self.L2 * math.sin(j3), self.L1 + self.L2 * cos_q3)

        j2 = max(-1.57, min(1.57, j2))
        j3 = max(-2.00, min(2.00, j3))
        j5 = max(-1.57, min(1.57, desired_pitch - (j2 + j3)))
        return [theta1, j2, j3, 0.0, j5]

    def move_arm(self, positions, duration_sec=2.0):
        self.arm_client.wait_for_server()
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = self.arm_joints
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        sec = int(duration_sec)
        pt.time_from_start = Duration(sec=sec, nanosec=int((duration_sec - sec) * 1e9))
        goal.trajectory.points = [pt]

        fut = self.arm_client.send_goal_async(goal)
        while not fut.done() and rclpy.ok():
            time.sleep(0.05)
        gh = fut.result()
        if not gh or not gh.accepted:
            self.get_logger().warn('Trajectory rejected by arm_group_controller; re-checking controller state...')
            self.ensure_arm_controller_active()
            return False
        res = gh.get_result_async()
        while not res.done() and rclpy.ok():
            time.sleep(0.05)
        time.sleep(0.20)
        return True

    def move_arm_async(self, positions, duration_sec=0.8):
        t = threading.Thread(target=self.move_arm, args=(positions, duration_sec), daemon=True)
        t.start()
        return t

    def move_gripper(self, jaw_pos, duration_sec=0.8):
        cmd = Float64()
        cmd.data = float(jaw_pos)
        self.gripper_pub.publish(cmd)
        time.sleep(max(0.30, float(duration_sec)))
        return True

    def gz_get_part_pose(self, part_name):
        try:
            out = subprocess.check_output(
                ['gz', 'topic', '-e', '-n', '1', '-t', '/world/smart_tending_world/pose/info'],
                timeout=2.5, text=True, stderr=subprocess.DEVNULL
            )
            m = re.search(rf'name:\s*"{part_name}".*?position\s*\{{([^}}]+)\}}', out, re.DOTALL)
            if m:
                blk = m.group(1)
                x = float(re.search(r'x:\s*([-0-9.eE]+)', blk).group(1))
                y = float(re.search(r'y:\s*([-0-9.eE]+)', blk).group(1))
                z = float(re.search(r'z:\s*([-0-9.eE]+)', blk).group(1))
                return (x, y, z)
        except Exception:
            pass
        return None

    def gz_set_part_pose(self, part_name, x, y, z):
        req = f'name: "{part_name}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}'
        subprocess.run(
            [
                'gz', 'service', '-s', '/world/smart_tending_world/set_pose',
                '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
                '--timeout', '1000', '--req', req
            ],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )

    def convey_part(self, part_name, y_start, y_end, steps=16):
        for i in range(1, steps + 1):
            y = y_start + (y_end - y_start) * (i / steps)
            self.gz_set_part_pose(part_name, 0.21, y, 0.056)
            time.sleep(0.09)

    def fire_reject_pusher(self):
        cmd = Float64()
        cmd.data = 0.160
        self.reject_pub.publish(cmd)
        time.sleep(1.1)
        cmd.data = 0.0
        self.reject_pub.publish(cmd)
        time.sleep(0.7)

    def complete_sort_and_log(self, cycle_num, part_name, px, py, verdict, cycle_start):
        """Background worker: finishes accept drop or reject push while robot picks next part."""
        if verdict == 'PASS':
            self.get_logger().info(f'  [BG SORT] Cycle {cycle_num} ({part_name}) -> Green Accept Bin')
            self.convey_part(part_name, y_start=-0.32, y_end=-0.49, steps=10)
            time.sleep(0.6)
            dest = 'ACCEPT_BIN'
            with self.log_lock:
                self.accepted_count += 1
        else:
            self.get_logger().info(f'  [BG SORT] Cycle {cycle_num} ({part_name}) -> Firing Reject Pusher')
            self.fire_reject_pusher()
            dest = 'REJECT_BIN'
            with self.log_lock:
                self.rejected_count += 1

        elapsed = round(time.time() - cycle_start, 2)
        with self.log_lock:
            self.cycle_times.append(elapsed)
            with open(self.csv_path, 'a', newline='') as f:
                csv.writer(f).writerow([
                    cycle_num, time.strftime('%Y-%m-%d %H:%M:%S'),
                    part_name, f'{px:.3f}', f'{py:.3f}', True, verdict, dest, elapsed
                ])
            self.get_logger().info(
                f'Cycle {cycle_num} COMPLETE ({elapsed}s) | '
                f'Accepted: {self.accepted_count}, Rejected: {self.rejected_count}'
            )
        self.publish_telemetry_and_beacon()

    def run_state_machine(self):
        time.sleep(2.5)
        self.set_state('INITIALIZE')
        self.ensure_arm_controller_active()

        for _ in range(2):
            for p in self.part_names:
                self.detach_pubs[p].publish(Empty())
            time.sleep(0.25)

        self.move_gripper(0.020, 0.6)
        self.move_arm([0.0, 0.0, 0.0, 0.0, 0.0], 1.8)

        fx, fy, fz = self.fixture_xyz
        cx, cy, cz = self.conveyor_drop_xyz
        active_sort_thread = None

        while rclpy.ok() and len(self.remaining_parts) > 0:
            self.set_state('DETECT_INPUT')
            self.latest_pose = None
            while self.latest_pose is None and rclpy.ok():
                time.sleep(0.2)
            if not rclpy.ok():
                break

            px, py, pz = self.latest_pose
            cycle_start = time.time()
            self.cycle_id += 1
            current_cycle = self.cycle_id

            part_name = min(
                self.remaining_parts.keys(),
                key=lambda k: math.hypot(self.remaining_parts[k][0] - px, self.remaining_parts[k][1] - py)
            )

            # 1. DIRECT PICK FROM TRAY -> SWING DIRECTLY TO CNC FIXTURE HOVER
            attempt = 0
            while rclpy.ok():
                attempt += 1
                count_before = self.input_part_count
                self.set_state(f'PICK_PART_ATTEMPT_{attempt}')
                self.get_logger().info(
                    f'Cycle {current_cycle}: Picking {part_name} at ({px:.3f}, {py:.3f}) | Tray count: {count_before}'
                )

                self.move_gripper(0.020, 0.5)
                self.move_arm(self.solve_ik(px, py, pz, 'hover'), 1.8)
                self.move_arm(self.solve_ik(px, py, pz, 'grasp'), 1.4)
                self.move_gripper(0.0022, 0.8)
                self.attach_part(part_name)
                self.move_arm(self.solve_ik(px, py, pz, 'hover'), 1.2)

                self.set_state('VERIFY_PICK_CAM1')
                self.move_arm(self.solve_ik(fx, fy, fz, 'hover'), 1.8)
                time.sleep(0.45)

                if self.input_part_count < count_before:
                    self.get_logger().info(
                        f'  [OK] Camera 1 verified {part_name} picked ({count_before} -> {self.input_part_count}).'
                    )
                    break

                self.get_logger().warn(
                    f'  [RETRY] Camera 1 still sees {self.input_part_count} part(s). Re-localizing...'
                )
                self.detach_part(part_name)
                self.move_gripper(0.020, 0.5)
                self.latest_pose = None
                t0 = time.time()
                while self.latest_pose is None and rclpy.ok() and (time.time() - t0 < 4.0):
                    time.sleep(0.1)
                if self.latest_pose is not None:
                    px, py, pz = self.latest_pose

            self.remaining_parts.pop(part_name)

            # 2. PLACE DIRECTLY INTO CNC MACHINE FIXTURE & HOVER CLEAR
            self.set_state('LOAD_FIXTURE')
            self.move_arm(self.solve_ik(fx, fy, fz, 'grasp'), 1.4)
            self.detach_part(part_name)
            self.move_gripper(0.020, 0.5)
            self.move_arm(self.solve_ik(fx, fy, fz, 'hover'), 1.2)

            # 3. INTERLOCK VERIFICATION (Red Beacon if fault injected)
            self.set_state('VERIFY_INTERLOCKS')
            if self.fault_injected:
                self.set_state('FAULT_INHIBIT_WAIT_RESET')
                while self.fault_injected and rclpy.ok():
                    time.sleep(0.4)

            # 4. TIMED CNC PROCESSING CYCLE (5 SECONDS WITH LIVE CLOCK + AMBER BEACON)
            self.set_state('PROCESS_TIMED_5S')
            steps = 50
            for step in range(steps + 1):
                cmd = Float64()
                cmd.data = (step / steps) * (2.0 * math.pi)
                self.timer_pub.publish(cmd)
                if step % 10 == 0 and step < steps:
                    self.get_logger().info(f'  CNC machining... {5 - step // 10}s remaining')
                time.sleep(0.1)
            reset_cmd = Float64()
            reset_cmd.data = 0.0
            self.timer_pub.publish(reset_cmd)

            # 5. UNLOAD FROM CNC FIXTURE & PLACE ON CONVEYOR
            self.set_state('UNLOAD_TO_CONVEYOR')
            fix_pose = self.gz_get_part_pose(part_name)
            if fix_pose is not None and math.hypot(fix_pose[0] - fx, fix_pose[1] - fy) < 0.12:
                ux, uy, uz = fix_pose[0], fix_pose[1], max(0.031, fix_pose[2])
            else:
                ux, uy, uz = fx, fy, fz

            self.move_arm(self.solve_ik(ux, uy, uz, 'grasp'), 1.4)
            self.move_gripper(0.0022, 0.8)
            self.attach_part(part_name)
            self.move_arm(self.solve_ik(ux, uy, uz, 'hover'), 1.2)

            if active_sort_thread is not None and active_sort_thread.is_alive():
                active_sort_thread.join(timeout=10.0)

            self.move_arm(self.solve_ik(cx, cy, cz, 'hover'), 2.0)
            self.move_arm(self.solve_ik(cx, cy, cz, 'grasp'), 1.4)

            self.detach_part(part_name)
            release_time = time.time()
            self.move_gripper(0.022, 0.35)
            retract_thread = self.move_arm_async(self.solve_ik(cx, cy, cz, 'hover'), 0.65)

            real_pose = self.gz_get_part_pose(part_name)
            wait_left = 1.0 - (time.time() - release_time)
            if wait_left > 0:
                time.sleep(wait_left)

            # 6. CONVEY TO CAMERA 2 INSPECTION (STARTS 1s AFTER RELEASE)
            self.set_state('CONVEY_TO_INSPECTION')
            if real_pose is not None and abs(real_pose[0] - 0.21) <= 0.08 and real_pose[2] >= 0.040:
                y_start = real_pose[1]
            else:
                y_start = cy
            self.convey_part(part_name, y_start=y_start, y_end=-0.16, steps=16)
            retract_thread.join(timeout=6.0)
            time.sleep(0.8)

            # 7. CAMERA 2 HOLE-COUNT INSPECTION
            self.set_state('INSPECT_PART')
            verdict = self.latest_insp
            if verdict not in ('PASS', 'FAIL'):
                time.sleep(1.0)
                verdict = self.latest_insp if self.latest_insp in ('PASS', 'FAIL') else 'FAIL'
            self.get_logger().info(f'  Camera 2 Inspection Decision: {verdict}')

            # 8. ADVANCE TO REJECT PUSHER ZONE (Y = -0.32), THEN HAND OFF TO BACKGROUND SORT
            self.set_state('CONVEY_TO_REJECT_ZONE')
            self.convey_part(part_name, y_start=-0.16, y_end=-0.32, steps=10)

            active_sort_thread = threading.Thread(
                target=self.complete_sort_and_log,
                args=(current_cycle, part_name, px, py, verdict, cycle_start),
                daemon=True
            )
            active_sort_thread.start()

            if len(self.remaining_parts) > 0:
                self.get_logger().info(
                    f'  [PIPELINE] {part_name} reached reject zone -> immediately starting next pick!'
                )

        if active_sort_thread is not None:
            active_sort_thread.join(timeout=15.0)

        self.move_arm([0.0, 0.0, 0.0, 0.0, 0.0], 1.8)
        self.set_state('ALL_PARTS_COMPLETED')
        self.get_logger().info(f'All 3 cycles finished! Log saved to {self.csv_path}')


def main(args=None):
    rclpy.init(args=args)
    node = TendingSupervisorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
