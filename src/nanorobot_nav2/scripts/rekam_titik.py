#!/usr/bin/env python3
import argparse
import json
import math
import os
import time

import rclpy
from rclpy.node import Node
import tf2_ros

DEFAULT_JSON = os.path.expanduser(
    '~/amr_ws/src/nanorobot_nav2/config/jadwal_inspeksi.json'
)


def quat_to_yaw(x, y, z, w):
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class WaypointRecorder(Node):
    def __init__(self):
        super().__init__('waypoint_recorder')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def get_current_pose(self, timeout_sec=10.0):
        print('  Menunggu TF map->base_footprint...', end='', flush=True)
        deadline = time.time() + timeout_sec
        last_err = None
        while time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                trans = self.tf_buffer.lookup_transform(
                    'map',
                    'base_footprint',
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.2),
                )
                t = trans.transform.translation
                r = trans.transform.rotation
                yaw = quat_to_yaw(r.x, r.y, r.z, r.w)
                print(' OK!')
                return round(t.x, 3), round(t.y, 3), round(yaw, 3)
            except Exception as e:
                last_err = e
        print(' GAGAL')
        self.get_logger().warn(f'Gagal baca TF map->base_footprint: {last_err}')
        return None


def load_data(path):
    if os.path.exists(path):
        with open(path, 'r') as f:
            return json.load(f)
    return {
        'home': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
        'pagi': [],
        'siang': [],
        'malam': [],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--profil',
        required=True,
        choices=['home', 'pagi', 'siang', 'malam'],
        help='Pilih profil yang mau direkam',
    )
    parser.add_argument('--file', default=DEFAULT_JSON)
    args = parser.parse_args()

    rclpy.init()
    node = WaypointRecorder()
    data = load_data(args.file)

    print(f'\n=== REKAM TITIK PROFIL: {args.profil.upper()} ===')
    print('Gerakkan robot pakai teleop ke posisi tujuan.')
    print('Tekan ENTER untuk rekam | ketik "q" lalu ENTER untuk simpan & keluar.\n')

    if args.profil == 'home':
        input('Posisikan robot di titik HOME, lalu tekan ENTER...')
        pose = node.get_current_pose(timeout_sec=10.0)
        if pose:
            data['home'] = {'x': pose[0], 'y': pose[1], 'yaw': pose[2]}
            print(f'[OK] HOME disimpan: {data["home"]}')
    else:
        data[args.profil] = []
        idx = 1
        while True:
            cmd = input(f'Titik ke-{idx} (ENTER=rekam, q=selesai): ').strip().lower()
            if cmd == 'q':
                break
            pose = node.get_current_pose(timeout_sec=10.0)
            if pose:
                nama = input(f'  Nama titik (Enter = Titik {idx}): ').strip() or f'Titik {idx}'
                item = {'nama': nama, 'x': pose[0], 'y': pose[1], 'yaw': pose[2]}
                data[args.profil].append(item)
                print(f'  [OK] Tersimpan: {item}')
                idx += 1

    os.makedirs(os.path.dirname(args.file), exist_ok=True)
    with open(args.file, 'w') as f:
        json.dump(data, f, indent=2)
    print(f'\nSelesai! Data tersimpan di: {args.file}')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
