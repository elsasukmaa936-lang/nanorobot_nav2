#!/usr/bin/env python3
import os
import time
import ctypes
import threading
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float32

# Palet Rainbow High-Sensitivity (kontras tajam di area anomali pipa)
_STOPS = [
    (0.00, np.array([0, 28, 145], dtype=np.float32)),     # Biru tua (ambient / dinding)
    (0.32, np.array([0, 115, 235], dtype=np.float32)),    # Biru cerah
    (0.50, np.array([15, 205, 155], dtype=np.float32)),   # Cyan-Hijau (batas kontur pipa)
    (0.66, np.array([245, 215, 15], dtype=np.float32)),   # Kuning (anomali ringan)
    (0.82, np.array([240, 55, 85], dtype=np.float32)),    # Merah (anomali sedang-tinggi)
    (1.00, np.array([255, 250, 240], dtype=np.float32)),  # Putih (titik kebocoran/panas utama)
]
COLOR_LUT_BGR = np.zeros((256, 3), dtype=np.uint8)
for i in range(256):
    t = i / 255.0
    for k in range(1, len(_STOPS)):
        t0, c0 = _STOPS[k - 1]
        t1, c1 = _STOPS[k]
        if t <= t1:
            f = (t - t0) / (t1 - t0)
            rgb = np.clip(c0 + (c1 - c0) * f, 0, 255).astype(np.uint8)
            COLOR_LUT_BGR[i] = rgb[::-1]
            break

OUT_W, OUT_H = 320, 240
BAR_IDX = np.linspace(0, 255, OUT_W).astype(np.int32)
COLORBAR_STRIP = np.repeat(COLOR_LUT_BGR[BAR_IDX][None, :, :], 12, axis=0)


def clean_pipe_frame(arr_2d: np.ndarray) -> np.ndarray:
    padded = np.pad(arr_2d, 2, mode="edge")
    windows = np.lib.stride_tricks.sliding_window_view(padded, (5, 5))
    med = np.nanmedian(windows, axis=(-2, -1))
    bad_mask = (
        (~np.isfinite(arr_2d))
        | (arr_2d < 10.0)
        | (arr_2d > 150.0)
        | (np.abs(arr_2d - med) > 1.5)
    )
    cleaned = arr_2d.copy()
    cleaned[bad_mask] = med[bad_mask]
    return cleaned


def upscale_pipe_sharp(arr_2d: np.ndarray) -> np.ndarray:
    # 1. Bicubic ke 320x240
    up = cv2.resize(arr_2d, (OUT_W, OUT_H), interpolation=cv2.INTER_CUBIC).astype(np.float32)
    # 2. Bilateral filter: ratakan noise ambient tapi pertahankan tepi lurus pipa
    smooth = cv2.bilateralFilter(up, d=7, sigmaColor=0.65, sigmaSpace=7.0)
    # 3. Unsharp mask ringan pada hasil bilateral agar garis pipa tegas
    blur = cv2.GaussianBlur(smooth, (0, 0), sigmaX=3.5)
    return cv2.addWeighted(smooth, 1.35, blur, -0.35, 0)


class MLX90640Node(Node):
    def __init__(self):
        super().__init__("mlx90640_node")

        rt_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.img_pub = self.create_publisher(CompressedImage, "/thermal/image/compressed", rt_qos)
        self.min_pub = self.create_publisher(Float32, "/thermal/min_temp", rt_qos)
        self.max_pub = self.create_publisher(Float32, "/thermal/max_temp", rt_qos)
        self.center_pub = self.create_publisher(Float32, "/thermal/center_temp", rt_qos)
        self.lat_pub = self.create_publisher(Float32, "/thermal/latency_ms", rt_qos)

        so_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "libmlx90640.so")
        self.lib = ctypes.CDLL(so_path)
        self.lib.mlx_init_16hz.restype = ctypes.c_int
        self.lib.mlx_get_frame.argtypes = [ctypes.POINTER(ctypes.c_float)]
        self.lib.mlx_get_frame.restype = ctypes.c_int

        rc = self.lib.mlx_init_16hz()
        if rc != 0:
            raise RuntimeError(f"Gagal inisialisasi MLX90640 C driver (kode {rc})")

        self.get_logger().info("MLX90640 Pipe Inspection Mode (e=0.92, Span 1.5C) aktif!")
        self.prev_arr = None
        self.s_min = None
        self.s_max = None
        self.running = True
        self.thread = threading.Thread(target=self._read_loop, daemon=True)
        self.thread.start()

    def _read_loop(self):
        c_buf = (ctypes.c_float * 768)()
        last_pub_t = time.monotonic()
        jpeg_params = [int(cv2.IMWRITE_JPEG_QUALITY), 88]

        while self.running and rclpy.ok():
            t0 = time.monotonic()
            rc = self.lib.mlx_get_frame(c_buf)
            if rc != 0:
                time.sleep(0.002)
                continue

            arr = np.ctypeslib.as_array(c_buf).reshape((24, 32)).copy()
            arr = clean_pipe_frame(arr)

            # Temporal filter 0.30 meredam fluktuasi acak sehingga pipa kecil (delta 1-2C) stabil
            if self.prev_arr is not None:
                arr = 0.30 * self.prev_arr + 0.70 * arr
            self.prev_arr = arr.copy()

            t_min = float(np.min(arr))
            t_max = float(np.max(arr))
            t_center = float(np.mean(arr[11:13, 15:17]))

            # Kunci baseline ambient di persentil 20% agar background tidak ikut berkedip
            p_min = float(np.percentile(arr, 20))
            p_max = float(np.percentile(arr, 99.5))
            if self.s_min is None:
                self.s_min, self.s_max = p_min, p_max
            else:
                self.s_min += (p_min - self.s_min) * 0.35
                self.s_max += (p_max - self.s_max) * 0.35

            # Sensitivitas tinggi: selisih 1.5C pada pipa PVC sudah memenuhi seluruh spektrum warna
            span = max(self.s_max - self.s_min, 1.5)
            up = upscale_pipe_sharp(arr)
            idx = np.clip(np.round((up - self.s_min) / span * 255.0), 0, 255).astype(np.int32)
            bgr = COLOR_LUT_BGR[idx].copy()

            # Crosshair di tengah (160, 120)
            bgr[119:121, 148:172] = 255
            bgr[108:132, 159:161] = 255

            # Marker hot-spot hanya muncul jika ada titik yang minimal +0.8C lebih panas dari ambient
            if (t_max - p_min) >= 0.8:
                max_y, max_x = np.unravel_index(np.argmax(up), up.shape)
                cv2.circle(bgr, (int(max_x), int(max_y)), 4, (0, 0, 235), -1, cv2.LINE_AA)
                cv2.circle(bgr, (int(max_x), int(max_y)), 5, (255, 255, 255), 1, cv2.LINE_AA)

            now_mono = time.monotonic()
            sensor_ms = (now_mono - t0) * 1000.0
            fps = 1.0 / max(now_mono - last_pub_t, 1e-3)
            last_pub_t = now_mono

            canvas = np.zeros((OUT_H + 44, OUT_W, 3), dtype=np.uint8)
            canvas[:OUT_H, :, :] = bgr
            canvas[OUT_H:OUT_H + 12, :, :] = COLORBAR_STRIP

            cv2.putText(canvas, f"~{t_center:.1f}C", (168, 114),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 0, 0), 2, cv2.LINE_AA)
            cv2.putText(canvas, f"~{t_center:.1f}C", (168, 114),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.50, (255, 255, 255), 1, cv2.LINE_AA)

            cv2.putText(canvas, f"Min:{t_min:.1f}C  Tgh:{t_center:.1f}C  Max:{t_max:.1f}C", (6, OUT_H + 26),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.43, (235, 235, 235), 1, cv2.LINE_AA)
            cv2.putText(canvas, f"Pi:{sensor_ms:.0f}ms ({fps:.1f}FPS) e=0.92 [Pipe]", (6, OUT_H + 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.40, (120, 230, 160), 1, cv2.LINE_AA)

            ok, enc = cv2.imencode(".jpg", canvas, jpeg_params)
            if not ok:
                continue

            now = self.get_clock().now().to_msg()
            msg = CompressedImage()
            msg.header.stamp = now
            msg.header.frame_id = "thermal_camera_link"
            msg.format = "jpeg"
            msg.data = enc.tobytes()
            self.img_pub.publish(msg)

            for pub, val in (
                (self.min_pub, t_min),
                (self.max_pub, t_max),
                (self.center_pub, t_center),
                (self.lat_pub, float(sensor_ms)),
            ):
                m = Float32()
                m.data = val
                pub.publish(m)


def main():
    rclpy.init()
    node = MLX90640Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
