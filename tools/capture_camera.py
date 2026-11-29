#!/usr/bin/env python3
"""실행 중인 시뮬레이터에서 카메라 영상 + 정답 라벨 영상을 일정 간격으로 저장 (camera_stats.py 비교용).

사용: python3 tools/capture_camera.py <출력 폴더> [--n 10] [--every 2.0] [--timeout 120]
출력: <출력 폴더>/img_<k>.png (BGR), lab_<k>.png (mono8, 2 흰 차선 3 노란 차선)
"""
import argparse
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class Cap(Node):
    def __init__(self, a):
        super().__init__('capture_camera')
        self.a, self.k, self.last, self.pending = a, 0, 0.0, {}
        q = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, a.image_topic, self.on_img, q)
        self.create_subscription(Image, a.label_topic, self.on_lab, q)

    def stamp(self, m):
        return m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec

    def on_lab(self, m):
        st = self.stamp(m)
        lab = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width)
        img = self.pending.pop(st, None)
        if img is not None:
            self.save(img, lab)

    def on_img(self, m):
        """라벨은 영상 다음에 발행되므로 영상을 잠시 들고 있다가 같은 시각 라벨이 오면 함께 저장 (없으면 영상만)"""
        now = time.time()
        if now - self.last < self.a.every or self.k >= self.a.n:
            return
        img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        if m.encoding == 'rgb8':
            img = img[..., ::-1]
        self.last = now
        if self.a.no_label:
            self.save(img, None)
        else:
            self.pending[self.stamp(m)] = img.copy()
            for k in sorted(self.pending)[:-3]:            # 오래 기다린 영상은 라벨 없이
                self.save(self.pending.pop(k), None)

    def save(self, img, lab):
        if self.k >= self.a.n:
            return
        cv2.imwrite(os.path.join(self.a.out, f'img_{self.k:03d}.png'), img)
        if lab is not None:
            cv2.imwrite(os.path.join(self.a.out, f'lab_{self.k:03d}.png'), lab)
        self.k += 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--n', type=int, default=10)
    ap.add_argument('--every', type=float, default=2.0)
    ap.add_argument('--timeout', type=float, default=120.0)
    ap.add_argument('--image_topic', default='/sensing/camera/arducam/image_raw')
    ap.add_argument('--label_topic', default='/ground_truth/camera/arducam/labels')
    ap.add_argument('--no_label', action='store_true')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    n = Cap(a)
    t0 = time.time()
    while rclpy.ok() and n.k < a.n and time.time() - t0 < a.timeout:
        rclpy.spin_once(n, timeout_sec=0.1)
    print(f'{n.k} 장 저장 → {a.out}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
