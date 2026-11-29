#!/usr/bin/env python3
"""실행 중인 시뮬레이터에서 비콘을 차로 가운데로 몰면서 카메라 차선 학습 데이터 (TuSimple 형식 ROI) 저장.

제어: /ground_truth/lanes (base_link 3D 차선) 에서 내 차로 양쪽 선을 찾아 가운데를 따라감.
      헤딩 편차를 일부러 섞음 (출발 때 ±30° 이내로 틀어져 있다가 바로잡기, 주행 중 가끔 흔들기, 옆으로 치우치기).
      도로 기준 헤딩은 ±30° (11시~1시 방향) 를 넘지 않음.
정답: 내 차로 양쪽 선 2 개. 3D 선을 카메라로 투영해 점선 빈칸도 이어서 그림 (실기 정답 규칙과 같음).
      라벨 영상에 선이 실제로 보이는 곳까지만 (언덕 너머·가려진 먼 곳은 자름).
출력: <out>/images/<name>_<k>.jpg (ROI 1600x320), <out>/label.json (줄마다 {lanes, h_samples, raw_file}),
      <out>/meta.csv (프레임별 도로 기준 헤딩·옆 치우침·속도)
사용: python3 tools/collect_lane_drive.py <out> --name <이름> [--n 30] [--every 1.0] [--speed 1.5] [--seed 1]
"""
import argparse
import csv
import json
import math
import os
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

ROI = (450, 950)
SIZE = (1600, 320)
H_SAMPLES = np.linspace(0, SIZE[1] - 1, 56).astype(int).tolist()
MAX_HEAD = math.radians(30.0)


def quat_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def stamp_ns(h):
    return h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


def ego_pair(pts):
    """base_link 차선 점 → (왼쪽 선 점, 오른쪽 선 점) 각 (N, 4: x y z painted) x 오름차순, 없으면 None"""
    best = {}
    for lid in np.unique(pts['line_id']):
        b = pts[pts['line_id'] == lid]
        b = b[np.argsort(b['x'])]
        near = b[(b['x'] > -2.0) & (b['x'] < 10.0)]
        if len(near) < 3:
            continue
        c = np.polyfit(near['x'], near['y'], 1)
        y5 = np.polyval(c, 0.0)                     # 비콘 위치에서 옆 거리 (헤딩이 틀어져도 내 차로를 바르게 고름)
        arr = np.stack([b['x'], b['y'], b['z'], b['painted']], -1).astype(float)
        best[int(lid)] = (y5, arr, c)
    lefts = [v for v in best.values() if v[0] > 0]
    rights = [v for v in best.values() if v[0] < 0]
    L = min(lefts, key=lambda v: v[0]) if lefts else None
    R = max(rights, key=lambda v: v[0]) if rights else None
    return L, R


class Collector(Node):
    def __init__(self, a):
        super().__init__('collect_lane_drive')
        self.a = a
        self.rng = np.random.default_rng(a.seed)
        q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, a.image_topic, self.on_img, q)
        self.create_subscription(Image, a.label_topic, self.on_lab, q)
        self.create_subscription(PointCloud2, '/ground_truth/lanes', self.on_lanes, q)
        self.create_subscription(CameraInfo, a.info_topic, self.on_info, q)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, q)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.K = self.D = self.cam_frame = None
        self.lanes = {}            # stamp → 구조 배열
        self.imgs = {}             # stamp → BGR
        self.v = 0.0
        self.state = None          # (lateral e, heading of road rel. robot psi, lane width)
        self.k, self.last_save = 0, None
        self.last_img = None                    # 마지막 영상 수신 시각 (시뮬레이터가 죽으면 끊김)
        self.t0 = time.time()
        # 헤딩 편차: 출발 때 50% 확률로 ±(5~30)° 틀어진 채 시작 → 수 초에 걸쳐 바로잡음
        self.bias = float(self.rng.uniform(5, 30) * self.rng.choice([-1, 1])) if self.rng.random() < 0.5 else 0.0
        self.bias_hold = float(self.rng.uniform(2, 4))
        self.bias_t = time.time()
        self.off = float(self.rng.uniform(-0.5, 0.5))   # 차로 가운데에서 옆으로 [m]
        self.off_t = time.time()
        os.makedirs(os.path.join(a.out, 'images'), exist_ok=True)
        self.fj = open(os.path.join(a.out, 'label.json'), 'a')
        newm = not os.path.exists(os.path.join(a.out, 'meta.csv'))
        self.fm = open(os.path.join(a.out, 'meta.csv'), 'a', newline='')
        self.mw = csv.writer(self.fm)
        if newm:
            self.mw.writerow(['image', 'cond', 'heading_deg', 'lateral_m', 'lane_width_m', 'speed', 'n_lanes', 'contrast'])
        self.create_timer(0.05, self.control)

    # ---------------------------------------------------------------- 입력
    def on_info(self, m):
        if self.K is None:
            self.K = np.array(m.k, float).reshape(3, 3)
            self.D = np.array(m.d, float)
            self.cam_frame = m.header.frame_id

    def on_odom(self, m):
        self.v = float(m.twist.twist.linear.x)

    def on_lanes(self, m):
        pts = point_cloud2.read_points(m, field_names=('x', 'y', 'z', 'line_id', 'painted'))
        pts = np.asarray(pts)
        self.lanes[stamp_ns(m.header)] = pts
        for k in sorted(self.lanes)[:-20]:
            del self.lanes[k]
        L, R = ego_pair(pts)
        if L is not None and R is not None:
            cL, cR = L[2], R[2]
            e = 0.5 * (cL[1] + cR[1])                     # x=0 에서 차로 가운데 y (왼쪽 +)
            psi = math.atan(0.5 * (cL[0] + cR[0]))        # 도로 방향 (비콘 기준, 왼쪽 +)
            self.state = (e, psi, cL[1] - cR[1], time.time())
        elif L is not None or R is not None:
            c = (L or R)[2]
            w = self.state[2] if self.state else 3.5
            e = c[1] - w / 2 if L is not None else c[1] + w / 2
            self.state = (e, math.atan(c[0]), w, time.time())

    def on_img(self, m):
        self.last_img = time.time()
        img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
        if m.encoding == 'rgb8':
            img = img[..., ::-1]
        self.imgs[stamp_ns(m.header)] = img.copy()
        for k in sorted(self.imgs)[:-4]:
            del self.imgs[k]

    def on_lab(self, m):
        st = stamp_ns(m.header)
        img = self.imgs.pop(st, None)
        if img is None or self.K is None or self.k >= self.a.n:
            return
        if self.v < 0.6 * self.a.speed or self.state is None:          # 센서타워 펴는 중·출발 전
            return
        if self.last_save is not None and st - self.last_save < self.a.every * 1e9:
            return
        if not self.lanes:
            return
        lk = min(self.lanes, key=lambda k: abs(k - st))
        if abs(lk - st) > 60_000_000:
            return
        try:
            tr = self.tf.lookup_transform(self.cam_frame, 'base_link', rclpy.time.Time())
        except Exception:
            return
        R = quat_R(tr.transform.rotation)
        t = np.array([tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z])
        lab = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width)
        lanes = self.gt(self.lanes[lk], lab, R, t)
        self.last_save = st
        name = f'{self.a.name}_{self.k:03d}.jpg'
        roi = cv2.resize(img[ROI[0]:ROI[1]], SIZE, interpolation=cv2.INTER_AREA)
        g = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY).astype(float)
        con = []                                  # 선마다 대비 (선 위 - 양옆 노면, 중앙값) — 안 보이는 선 걸러낼 때
        for ln in lanes:
            d = [g[y, x - 2:x + 3].mean() - np.r_[g[y, x - 18:x - 10], g[y, x + 10:x + 18]].mean()
                 for x, y in zip(ln, H_SAMPLES) if 20 <= x < SIZE[0] - 20 and y > SIZE[1] * 0.4]
            con.append(round(float(np.median(d)), 1) if d else None)
        cv2.imwrite(os.path.join(self.a.out, 'images', name), roi, [cv2.IMWRITE_JPEG_QUALITY, self.a.jpeg])
        self.fj.write(json.dumps({'lanes': lanes, 'h_samples': H_SAMPLES, 'raw_file': f'images/{name}'}) + '\n')
        self.fj.flush()
        e, psi, w, _ = self.state
        self.mw.writerow([f'images/{name}', self.a.cond, round(-math.degrees(psi), 1), round(-e, 2), round(w, 2),
                          round(self.v, 2), len(lanes), json.dumps(con)])
        self.fm.flush()
        self.k += 1

    # ---------------------------------------------------------------- 정답
    def project(self, P, R, t):
        """base_link 점 (N,3) → 원본 화소 (N,2), 앞에 있고 화각 근처인 것만 유효 (mask)"""
        C = P @ R.T + t
        ok = C[:, 2] > 0.5
        n = np.zeros((len(P), 2))
        n[ok] = C[ok, :2] / C[ok, 2:3]
        ok &= (np.abs(n[:, 0]) < 1.3) & (np.abs(n[:, 1]) < 1.0)
        uv = np.full((len(P), 2), np.nan)
        if ok.any():
            q, _ = cv2.projectPoints(np.c_[n[ok], np.ones(ok.sum())], np.zeros(3), np.zeros(3), self.K, self.D)
            uv[ok] = q.reshape(-1, 2)
        return uv

    def gt(self, pts, lab, R, t):
        H, W = lab.shape
        mask = cv2.dilate(((lab == 2) | (lab == 3)).astype(np.uint8), np.ones((7, 7), np.uint8))
        sx, sy = SIZE[0] / W, SIZE[1] / (ROI[1] - ROI[0])
        out = []
        for side in ego_pair(pts):
            if side is None:
                continue
            arr = side[1]
            arr = arr[arr[:, 0] > 0.3]
            uv = self.project(arr[:, :3], R, t)
            # 보이는 끝: 도색된 점이 라벨 영상에서 확인되는 가장 먼 곳 (확인 안 되는 도색 구간이 8 m 넘게 이어지면 끝)
            last, miss, prev_x = None, 0.0, None
            for i, (p, q) in enumerate(zip(arr, uv)):
                dx = 0.0 if prev_x is None else p[0] - prev_x
                prev_x = p[0]
                if np.isnan(q[0]):
                    continue
                u, v = int(round(q[0])), int(round(q[1]))
                inside = 0 <= u < W and ROI[0] - 40 <= v < H
                if not inside or p[3] < 0.5:
                    continue
                if mask[min(v, H - 1), u]:
                    last, miss = i, 0.0
                else:
                    miss += max(dx, 1.0)
                    if miss > 8.0 and last is not None:
                        break
            if last is None:
                continue
            cut = min(last + 2, len(arr) - 1)
            q = uv[:cut + 1]
            good = ~np.isnan(q[:, 0])
            q = q[good]
            if len(q) < 2:
                continue
            xr = q[:, 0] * sx
            yr = (q[:, 1] - ROI[0]) * sy
            xs = [-2] * len(H_SAMPLES)
            for j, hy in enumerate(H_SAMPLES):
                for a_ in range(len(yr) - 1):               # 가까운 쪽부터 첫 교차
                    y0, y1 = yr[a_], yr[a_ + 1]
                    if (y0 - hy) * (y1 - hy) <= 0 and y0 != y1:
                        f = (hy - y0) / (y1 - y0)
                        x = xr[a_] + f * (xr[a_ + 1] - xr[a_])
                        if 0 <= x < SIZE[0]:
                            xs[j] = int(round(x))
                        break
            if sum(x >= 0 for x in xs) >= self.a.min_points:
                out.append(xs)
        return out

    # ---------------------------------------------------------------- 제어
    def control(self):
        now = time.time()
        msg = Twist()
        if self.state is None or now - self.state[3] > 1.0:
            msg.linear.x = 0.5 * self.a.speed
            self.pub.publish(msg)
            return
        e, psi, w, _ = self.state
        # 헤딩 편차: 유지 시간이 지나면 0 으로 → 가끔 (15%) 새 편차 (작은 것 위주, 최대 ±30°)
        if now - self.bias_t > self.bias_hold:
            self.bias_t = now
            if self.bias != 0.0:
                self.bias, self.bias_hold = 0.0, float(self.rng.uniform(4, 10))
            elif self.rng.random() < 0.3:
                self.bias = float(np.clip(self.rng.normal(0, 12), -30, 30))
                self.bias_hold = float(self.rng.uniform(1.5, 3.5))
            else:
                self.bias_hold = float(self.rng.uniform(3, 8))
        if now - self.off_t > 8.0:
            self.off_t = now
            self.off = float(self.rng.uniform(-0.5, 0.5))
        lim = max(0.2, w / 2 - 0.6)
        off = float(np.clip(self.off, -lim, lim))
        err = e - off                                       # 목표 지점까지 옆 거리 (왼쪽 +)
        bias = math.radians(self.bias) if abs(e) < w / 2 - 0.4 else 0.0    # 선 가까우면 편차 끔
        theta = float(np.clip(0.6 * err, -0.35, 0.35)) + bias              # 도로 기준 목표 헤딩
        theta = float(np.clip(theta, -MAX_HEAD, MAX_HEAD))
        head = -psi                                         # 도로 기준 지금 헤딩 (왼쪽 +)
        msg.linear.x = self.a.speed
        msg.angular.z = float(np.clip(2.0 * (theta - head) + self.v * 0.0, -0.8, 0.8))
        self.pub.publish(msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--name', required=True)
    ap.add_argument('--cond', default='')
    ap.add_argument('--n', type=int, default=30)
    ap.add_argument('--every', type=float, default=1.0, help='저장 간격 [s, 시뮬레이터 시각]')
    ap.add_argument('--speed', type=float, default=1.5)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--timeout', type=float, default=150.0)
    ap.add_argument('--jpeg', type=int, default=95)
    ap.add_argument('--min_points', type=int, default=6)
    ap.add_argument('--image_topic', default='/sensing/camera/arducam/image_raw')
    ap.add_argument('--info_topic', default='/sensing/camera/arducam/camera_info')
    ap.add_argument('--label_topic', default='/ground_truth/camera/arducam/labels')
    a = ap.parse_args()
    rclpy.init()
    n = Collector(a)
    t0 = time.time()
    while rclpy.ok() and n.k < a.n and time.time() - t0 < a.timeout:
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.last_img is not None and time.time() - n.last_img > 10.0:
            print('영상 끊김 (시뮬레이터 멈춤) → 이 맵 끝냄', flush=True)
            break
    n.pub.publish(Twist())
    print(f'{n.k} 장 저장 → {a.out} ({a.name})', flush=True)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
