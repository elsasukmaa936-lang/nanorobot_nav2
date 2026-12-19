#!/usr/bin/env python3
import argparse
import json
import math
import os
import time

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy

DEFAULT_JSON = os.path.expanduser(
    '~/amr_ws/src/nanorobot_nav2/config/jadwal_inspeksi.json'
)


def make_pose(nav, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
    pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
    return pose


def input_titik_dadakan():
    titik = []
    print('\n=== MODE INSPEKSI DADAKAN ===')
    print('Format input: x,y,yaw  (contoh: 1.2,0.5,0.0)')
    print('Ketik "gas" untuk mulai jalan | "batal" untuk keluar.\n')
    idx = 1
    while True:
        raw = input(f'Titik dadakan #{idx}: ').strip().lower()
        if raw == 'batal':
            return []
        if raw == 'gas':
            break
        try:
            parts = [float(p.strip()) for p in raw.split(',')]
            if len(parts) == 2:
                parts.append(0.0)
            if len(parts) != 3:
                raise ValueError
            titik.append({'nama': f'Dadakan {idx}', 'x': parts[0], 'y': parts[1], 'yaw': parts[2]})
            print(f'  [+] Masuk antrean: {titik[-1]}')
            idx += 1
        except ValueError:
            print('  [!] Format salah. Pakai x,y,yaw (misal 1.2,0.5,1.57)')
    return titik


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--mode',
        required=True,
        choices=['pagi', 'siang', 'malam', 'dadakan'],
        help='Mode inspeksi',
    )
    parser.add_argument('--file', default=DEFAULT_JSON)
    parser.add_argument('--tunggu', type=float, default=3.0, help='Detik berhenti di tiap titik')
    parser.add_argument('--no-home', action='store_true', help='Jangan pulang ke home setelah selesai')
    args = parser.parse_args()

    if not os.path.exists(args.file):
        print(f'[ERROR] File {args.file} belum ada. Jalankan rekam_titik.py dulu.')
        return

    with open(args.file, 'r') as f:
        data = json.load(f)

    if args.mode == 'dadakan':
        waypoints_data = input_titik_dadakan()
    else:
        waypoints_data = data.get(args.mode, [])

    if not waypoints_data:
        print(f'[INFO] Tidak ada titik untuk mode "{args.mode}". Keluar.')
        return

    rclpy.init()
    nav = BasicNavigator()

    print('Menunggu Nav2 aktif...')
    nav.waitUntilNav2Active()

    print(f'\nMemulai inspeksi mode: {args.mode.upper()} ({len(waypoints_data)} titik)')
    for i, wp in enumerate(waypoints_data, start=1):
        print(f'\n[{i}/{len(waypoints_data)}] Menuju {wp["nama"]} ({wp["x"]}, {wp["y"]}, {wp["yaw"]})...')
        nav.goToPose(make_pose(nav, wp['x'], wp['y'], wp['yaw']))

        while not nav.isTaskComplete():
            feedback = nav.getFeedback()
            if feedback:
                print(f'  Sisa jarak: {feedback.distance_remaining:.2f} m', end='\r')
            time.sleep(0.3)

        result = nav.getResult()
        if result == TaskResult.SUCCEEDED:
            print(f'\n  [OK] Sampai di {wp["nama"]}. Cek sensor {args.tunggu:.0f} detik...')
            time.sleep(args.tunggu)
        else:
            print(f'\n  [GAGAL] Tidak sampai di {wp["nama"]} (status: {result}).')

    if not args.no_home and 'home' in data:
        home = data['home']
        print(f'\nKembali ke HOME ({home["x"]}, {home["y"]}, {home["yaw"]})...')
        nav.goToPose(make_pose(nav, home['x'], home['y'], home['yaw']))
        while not nav.isTaskComplete():
            time.sleep(0.3)
        print(f'Status pulang: {nav.getResult()}')

    print('\nMisi inspeksi selesai.')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
