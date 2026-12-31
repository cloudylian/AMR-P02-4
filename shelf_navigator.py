#!/usr/bin/env python3
"""Navigator rak: jembatan antara web AMR Shop (lewat rosbridge) dan Nav2.

Topik (semua std_msgs/String):
  /amr/goal        <- kode rak dari web, mis. "C1", atau "DOCK" untuk pulang
  /amr/cancel      <- isi bebas; batalkan navigasi
  /amr/save_shelf  <- kode rak; simpan posisi robot sekarang ke shelves.yaml
  /amr/status      -> JSON {"state","shelf","progress","distance","message"}
                      state: idle | waiting | navigating | obstacle | reached | failed
  /amr/pose        -> JSON {"x","y","yaw","frame"} posisi robot (5 Hz)
"""
import json
import math
import os

import rclpy
import tf2_ros
import yaml
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String

HEADER = """# Posisi tiap rak di PETA (frame "map"), satuan meter dan radian.
# Isi otomatis: arahkan robot ke depan rak (teleop), lalu jalankan
#   ./scripts/save_shelf.sh C1
# DOCK = titik awal / tempat robot kembali.
"""


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ShelfNavigator(Node):
    def __init__(self):
        super().__init__('shelf_navigator')
        self.file = self.declare_parameter('shelves_file', '').value
        self.base = self.declare_parameter('base_frame', 'base_footprint').value
        self.obstacle_hold = self.declare_parameter('obstacle_hold_sec', 3.0).value

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pub_status = self.create_publisher(String, 'amr/status', latched)
        self.pub_pose = self.create_publisher(String, 'amr/pose', 10)
        self.create_subscription(String, 'amr/goal', self.on_goal, 10)
        self.create_subscription(String, 'amr/cancel', self.on_cancel, 10)
        self.create_subscription(String, 'amr/save_shelf', self.on_save, 10)

        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)

        self.goal_handle = None
        self.goal_seq = 0
        self.shelf = None
        self.state = 'idle'
        self.start_dist = None
        self.recoveries = 0
        self.obstacle_until = 0.0
        self.progress = 0

        self.status('idle', message='Robot siap menerima permintaan.')
        self.create_timer(0.2, self.publish_pose)
        self.get_logger().info(f'Navigator rak siap. File rak: {self.file}')

    # ------------------------------------------------------------------
    def load(self):
        try:
            with open(self.file) as f:
                return {str(k).upper(): v for k, v in (yaml.safe_load(f) or {}).items()}
        except FileNotFoundError:
            return {}

    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def status(self, state, progress=None, distance=None, message=''):
        self.state = state
        if progress is not None:
            self.progress = progress
        data = {'state': state, 'shelf': self.shelf, 'progress': self.progress,
                'distance': distance, 'message': message}
        self.pub_status.publish(String(data=json.dumps(data)))
        self.get_logger().info(f'[{state}] {self.shelf or "-"} {self.progress}% {message}')

    def place(self):
        return 'titik awal' if self.shelf == 'DOCK' else f'rak {self.shelf}'

    def lookup(self, frame):
        t = self.tf_buf.lookup_transform(frame, self.base, Time())
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    # ------------------------------------------------------------------
    def on_goal(self, msg):
        code = msg.data.strip().upper()
        shelves = self.load()   # baca ulang agar hasil save_shelf terbaru ikut dipakai
        if code not in shelves:
            self.shelf = code
            self.status('failed', 0, message=f'Rak {code} tidak ada di shelves.yaml.')
            return
        p = shelves[code]
        if code != 'DOCK' and float(p['x']) == 0.0 and float(p['y']) == 0.0:
            self.shelf = code
            self.status('failed', 0, message=f'Posisi rak {code} belum diisi. '
                        f'Jalankan ./scripts/save_shelf.sh {code} di depan rak.')
            return
        if not self.nav.server_is_ready():
            self.shelf = code
            self.status('failed', 0, message='Nav2 belum siap. Pastikan nav.sh berjalan.')
            return
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(p['x'])
        goal.pose.pose.position.y = float(p['y'])
        yaw = float(p.get('yaw', 0.0))
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        self.goal_seq += 1
        seq = self.goal_seq
        self.shelf = code
        self.start_dist = None
        self.recoveries = 0
        self.obstacle_until = 0.0
        self.status('waiting', 0, message=f'Permintaan ke {"titik awal" if code == "DOCK" else "rak " + code} diterima.')
        fut = self.nav.send_goal_async(
            goal, feedback_callback=lambda fb: self.on_feedback(seq, fb))
        fut.add_done_callback(lambda f: self.on_accepted(seq, f))

    def on_accepted(self, seq, fut):
        if seq != self.goal_seq:
            return
        gh = fut.result()
        if not gh.accepted:
            self.status('failed', message='Nav2 menolak tujuan ini.')
            return
        self.goal_handle = gh
        self.status('navigating', message=f'Menuju {self.place()}.')
        gh.get_result_async().add_done_callback(lambda f: self.on_result(seq, f))

    def on_feedback(self, seq, fb):
        if seq != self.goal_seq:
            return
        f = fb.feedback
        dist = float(f.distance_remaining)
        if dist > 0.0 and (self.start_dist is None or dist > self.start_dist):
            self.start_dist = dist
        pct = 0
        if self.start_dist:
            pct = int(max(0.0, min(1.0, 1.0 - dist / self.start_dist)) * 100)
            pct = max(pct, self.progress)        # progres tidak mundur di layar
        if f.number_of_recoveries > self.recoveries:
            self.recoveries = f.number_of_recoveries
            self.obstacle_until = self.now_sec() + self.obstacle_hold
        if self.now_sec() < self.obstacle_until:
            if self.state != 'obstacle':
                self.status('obstacle', pct, dist, 'Ada hambatan, robot mencari jalan lain.')
        elif self.state != 'navigating' or pct != self.progress:
            self.status('navigating', pct, dist, f'Menuju {self.place()}.')

    def on_result(self, seq, fut):
        if seq != self.goal_seq:
            return
        self.goal_handle = None
        code = fut.result().status
        if code == GoalStatus.STATUS_SUCCEEDED:
            self.status('reached', 100, 0.0, f'Sampai di {self.place()}.')
        elif code == GoalStatus.STATUS_CANCELED:
            self.status('idle', 0, message='Navigasi dibatalkan.')
        else:
            self.status('failed', message='Robot gagal mencapai tujuan.')

    def on_cancel(self, _msg):
        self.goal_seq += 1          # abaikan callback dari goal lama
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        self.status('idle', 0, message='Navigasi dibatalkan.')

    # ------------------------------------------------------------------
    def on_save(self, msg):
        code = msg.data.strip().upper()
        try:
            x, y, yaw = self.lookup('map')
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'Gagal membaca posisi robot di peta: {e}')
            return
        shelves = self.load()
        shelves[code] = {'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 3)}
        os.makedirs(os.path.dirname(self.file), exist_ok=True)
        with open(self.file, 'w') as f:
            f.write(HEADER)
            for k, v in shelves.items():
                f.write(f"{k}: {{x: {v['x']}, y: {v['y']}, yaw: {v['yaw']}}}\n")
        self.get_logger().info(f'Rak {code} disimpan: x={x:.2f} y={y:.2f} yaw={yaw:.2f}')

    def publish_pose(self):
        for frame in ('map', 'odom'):
            try:
                x, y, yaw = self.lookup(frame)
            except Exception:  # noqa: BLE001
                continue
            self.pub_pose.publish(String(data=json.dumps(
                {'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 3), 'frame': frame})))
            return


def main():
    rclpy.init()
    node = ShelfNavigator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
