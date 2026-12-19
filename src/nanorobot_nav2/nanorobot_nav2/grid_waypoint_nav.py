#!/usr/bin/env python3
import json
import math
import os
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from tf2_ros import Buffer, TransformListener

DEFAULT_STORE_FILE = os.path.expanduser(
    "~/amr_ws/src/nanorobot_nav2/config/grid_waypoints.json"
)


def yaw_deg_to_quat(yaw_deg: float):
    rad = math.radians(yaw_deg)
    return 0.0, 0.0, math.sin(rad * 0.5), math.cos(rad * 0.5)


def quat_to_yaw_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


def load_points(path: str):
    if not os.path.exists(path):
        return []
    with open(path, "r", encoding="utf-8") as f:
        data = json.load(f)
    return data.get("points", [])


def save_points(path: str, pts: list):
    parent = os.path.dirname(os.path.abspath(path))
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump({"points": pts}, f, indent=2, ensure_ascii=False)


class GridWaypointNav(Node):
    def __init__(self):
        super().__init__("grid_waypoint_nav")
        self._client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self._goal_handle = None
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

    def get_map_pose(self, timeout_sec: float = 1.5):
        deadline = time.time() + timeout_sec
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                t = self._tf_buffer.lookup_transform(
                    "map",
                    "base_footprint",
                    rclpy.time.Time(),
                )
                x = float(t.transform.translation.x)
                y = float(t.transform.translation.y)
                q = t.transform.rotation
                yaw_deg = quat_to_yaw_deg(q.x, q.y, q.z, q.w)
                return x, y, yaw_deg
            except Exception:
                continue
        return None

    def go_to_point(self, idx: int, marka: str, x: float, y: float, yaw_deg: float) -> bool:
        self.get_logger().info("Menunggu /navigate_to_pose...")
        self._client.wait_for_server()

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.position.z = 0.0

        qx, qy, qz, qw = yaw_deg_to_quat(yaw_deg)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.get_logger().info(
            f">>> Titik #{idx} [{marka}]: x={x:.4f}, y={y:.4f}, yaw={yaw_deg:.2f} deg"
        )
        send_fut = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut)
        self._goal_handle = send_fut.result()

        if not self._goal_handle or not self._goal_handle.accepted:
            self.get_logger().error(f"Titik #{idx} [{marka}] ditolak Nav2!")
            return False

        res_fut = self._goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        status = res_fut.result().status
        self._goal_handle = None

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"<<< Sampai di Titik #{idx} [{marka}]!")
            return True

        self.get_logger().warn(f"Titik #{idx} [{marka}] berhenti (status={status}).")
        return False

    def cancel_goal(self):
        if self._goal_handle is not None:
            self.get_logger().warn("Membatalkan goal aktif...")
            fut = self._goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)


def record_loop(node: GridWaypointNav, store_path: str):
    pts = load_points(store_path)
    print(f"\n=== REKAM TITIK + MARKA (simpan ke: {store_path}) ===")
    print("Arahkan robot manual ke titik tujuan.")
    print("Ketik nama marka lalu tekan [ENTER] (atau langsung [ENTER] untuk marka otomatis).")
    print("Tekan [Ctrl+C] kalau sudah selesai.\n")

    while True:
        nomor = len(pts) + 1
        try:
            raw_marka = input(f"Marka titik #{nomor} (Enter = marka_{nomor}): ").strip()
        except EOFError:
            break

        pose = node.get_map_pose(timeout_sec=1.5)
        if pose is None:
            node.get_logger().warn(
                "Pose map -> base_footprint belum terbaca. Pastikan node aktif & /initialpose sudah di-set."
            )
            continue

        x, y, yaw_deg = pose
        marka = raw_marka if raw_marka else f"marka_{nomor}"
        pts.append({
            "marka": marka,
            "x": round(x, 4),
            "y": round(y, 4),
            "yaw_deg": round(yaw_deg, 2),
        })
        save_points(store_path, pts)
        node.get_logger().info(
            f"Tersimpan #{nomor} [{marka}]: x={x:.4f}, y={y:.4f}, yaw={yaw_deg:.2f} deg"
        )


def main(args=None):
    record_mode = "--record" in sys.argv[1:]
    new_session = "--new" in sys.argv[1:]
    pos = [a for a in sys.argv[1:] if not a.startswith("--")]
    store_path = os.path.expanduser(pos[0]) if pos else DEFAULT_STORE_FILE

    pts = load_points(store_path)
    if new_session and record_mode:
        pts = []
        save_points(store_path, pts)

    rclpy.init(args=args)
    node = GridWaypointNav()
    try:
        if record_mode:
            record_loop(node, store_path)
        else:
            if not pts:
                node.get_logger().warn(f"Belum ada titik tersimpan di {store_path}.")
                return
            node.get_logger().info(
                f"Menjalankan {len(pts)} titik dari {store_path}"
            )
            for i, p in enumerate(pts, start=1):
                marka = str(p.get("marka", f"marka_{i}"))
                ok = node.go_to_point(
                    i,
                    marka,
                    float(p["x"]),
                    float(p["y"]),
                    float(p.get("yaw_deg", 0.0)),
                )
                if not ok:
                    node.get_logger().error("Rute dihentikan karena ada titik gagal.")
                    break
            node.get_logger().info("Selesai semua titik!")
    except KeyboardInterrupt:
        if not record_mode:
            node.cancel_goal()
        print("\nDihentikan.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
