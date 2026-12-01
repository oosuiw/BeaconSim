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
from std_msgs.msg import Float32MultiArray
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
        self.kappa_gt = 0.0
        self.w_odom = 0.0
        self.trace = None
        if a.observe:
            os.makedirs(os.path.join(a.out, 'trace'), exist_ok=True)
            self.trace = open(os.path.join(a.out, 'trace', f'{a.tag or a.name}.csv'), 'w')
            self.trace.write('t,e_gt,psi_gt,kappa_gt,v,w,e_est,psi_est,kappa_est\n')
        self.obs, self.departed, self.arc_m, self.vis = [], False, 0.0, []     # --observe: 별도 제어기가 몰 때 정답 기준 기록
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
            self.mw.writerow(['image', 'cond', 'heading_deg', 'lateral_m', 'lane_width_m', 'speed', 'n_lanes', 'contrast', 'policy', 'learner_lat_err', 'learner_head_err', 'vis', 'kappa_gt'])
        # DAgger: 학습 중인 인지(learner) 의 차로 추정으로 몰기 (--learner 토픽), 정답 제어기(expert) 와 섞기
        self.learner = None                         # (e, psi, w, 받은 시각)
        self.mode, self.mode_t = 'expert', 0.0
        self.cl = {'learner_s': 0.0, 'expert_s': 0.0, 'interventions': 0, 'fallback_s': 0.0, 'abs_e_learner': [], 'abs_e_all': []}
        self.last_ctrl = time.time()
        if a.learner:
            self.create_subscription(Float32MultiArray, a.learner, self.on_learner, 10)
        self.create_timer(0.05, self.control)

    # ---------------------------------------------------------------- 입력
    def on_info(self, m):
        if self.K is None:
            self.K = np.array(m.k, float).reshape(3, 3)
            self.D = np.array(m.d, float)
            self.cam_frame = m.header.frame_id

    def on_learner(self, m):
        d = m.data
        self.learner = (float(d[1]), float(d[2]), float(d[3]), time.time()) if d[0] > 0.5 else None
        self.learner_k = float(d[7]) if len(d) > 7 else 0.0

    def on_odom(self, m):
        self.v = float(m.twist.twist.linear.x)
        self.w_odom = float(m.twist.twist.angular.z)

    def on_lanes(self, m):
        pts = point_cloud2.read_points(m, field_names=('x', 'y', 'z', 'line_id', 'painted'))
        pts = np.asarray(pts)
        self.lanes[stamp_ns(m.header)] = pts
        for k in sorted(self.lanes)[:-20]:
            del self.lanes[k]
        L, R = ego_pair(pts)
        ks = []
        for side in (L, R):                               # 정답 곡률: 선마다 -2~25 m 2차식
            if side is None:
                continue
            q = side[1][(side[1][:, 0] > -2) & (side[1][:, 0] < 25)]
            if len(q) >= 8:
                c2 = np.polyfit(q[:, 0], q[:, 1], 2)
                ks.append(2 * c2[0] / (1 + c2[1] ** 2) ** 1.5)
        if ks:
            self.kappa_gt = float(np.mean(ks))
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
        lm = ((lab == 2) | (lab == 3)).astype(np.uint8)
        vis = None
        if lm[ROI[0]:ROI[1]].sum() > 200:                 # 차선 보임: (차선 화소 밝기 - 바로 옆 노면) / 노면, ROI 안
            gy = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)[ROI[0]:ROI[1]].astype(np.float32)
            l2 = lm[ROI[0]:ROI[1]]
            ring = (cv2.dilate(l2, np.ones((15, 15), np.uint8)) - cv2.dilate(l2, np.ones((5, 5), np.uint8))) > 0
            core = cv2.erode(l2, np.ones((3, 3), np.uint8)) > 0
            if core.sum() > 50 and ring.sum() > 200:
                rb = float(np.median(gy[ring]))
                vis = (float(np.median(gy[core])) - rb) / max(rb, 5.0)
                self.vis.append(vis)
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
                          round(self.v, 2), len(lanes), json.dumps(con), self.mode,
                          '' if self.learner is None else round(abs(self.learner[0] - e), 3),
                          '' if self.learner is None else round(math.degrees(abs(self.learner[1] - psi)), 2),
                          '' if vis is None else round(vis, 3), round(self.kappa_gt, 5)])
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
    def law(self, e, psi, w, off, bias_deg):
        """도로 기준 차로 가운데 추종 (expert·learner 같은 제어 법칙, 입력 추정만 다름)"""
        lim = max(0.2, w / 2 - 0.6)
        err = e - float(np.clip(off, -lim, lim))            # 목표 지점까지 옆 거리 (왼쪽 +)
        bias = math.radians(bias_deg) if abs(e) < w / 2 - 0.4 else 0.0    # 선 가까우면 편차 끔
        theta = float(np.clip(0.6 * err, -0.35, 0.35)) + bias              # 도로 기준 목표 헤딩
        theta = float(np.clip(theta, -MAX_HEAD, MAX_HEAD))
        return float(np.clip(2.0 * (theta - (-psi)), -0.8, 0.8))

    def control(self):
        now = time.time()
        dt, self.last_ctrl = now - self.last_ctrl, now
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
            elif self.rng.random() < 0.3 and not self.a.no_bias:
                self.bias = float(np.clip(self.rng.normal(0, 12), -30, 30))
                self.bias_hold = float(self.rng.uniform(1.5, 3.5))
            else:
                self.bias_hold = float(self.rng.uniform(3, 8))
        if now - self.off_t > 8.0:
            self.off_t = now
            self.off = 0.0 if self.a.no_bias else float(self.rng.uniform(-0.5, 0.5))
        if self.a.observe:                                 # 별도 제어기(lane_follow_node)가 몲: 정답 기준 기록만
            if self.v > 0.2:
                self.obs.append((now, e, psi, w, self.kappa_gt, self.learner is not None and now - self.learner[3] < 0.5, self.v, self.w_odom))
                if self.trace is not None:
                    L = self.learner
                    self.trace.write(f"{now:.2f},{e:.3f},{psi:.4f},{self.kappa_gt:.5f},{self.v:.2f},{self.w_odom:.3f},"
                                     f"{'' if L is None else f'{L[0]:.3f}'},{'' if L is None else f'{L[1]:.4f}'},{getattr(self, 'learner_k', 0.0):.5f}\n")
                if self.a.test_radius > 0 and abs(self.kappa_gt) > 0.7 / self.a.test_radius:
                    self.arc_m += self.v * dt
                if abs(e) > w / 2 - 0.3:
                    self.departed = True
            return
        msg.linear.x = self.a.speed
        cmd = self.law(e, psi, w, self.off, self.bias)
        if self.a.learner and self.v > 0.3:
            if now - self.mode_t > 2.0:                     # 2 초마다 β 확률로 expert, 아니면 learner
                self.mode_t = now
                self.mode = 'expert' if self.rng.random() < self.a.beta else 'learner'
            danger = abs(e) > w / 2 - 0.45 or abs(psi) > math.radians(25)
            stale = self.learner is None or now - self.learner[3] > 0.5
            if self.mode == 'learner' and danger:            # 개입: 선에 붙거나 크게 틀어지면 정답 제어기가 잡음
                self.cl['interventions'] += 1
                self.mode, self.mode_t = 'expert', now + 2.0
            if self.mode == 'learner' and stale:
                self.cl['fallback_s'] += dt
                cmd_use = cmd
            elif self.mode == 'learner':
                le, lpsi, lw, _ = self.learner
                pert = self.a.perturb or not self.a.no_bias          # 수집(편차 켬)에서는 learner 도 흔들어 스스로 바로잡게
                cmd_use = self.law(le, lpsi, lw, self.off, self.bias) if pert else self.law(le, lpsi, lw, 0.0, 0.0)
                self.cl['learner_s'] += dt
                self.cl['abs_e_learner'].append(abs(e))
            else:
                cmd_use = cmd
                self.cl['expert_s'] += dt
            self.cl['abs_e_all'].append(abs(e))
            cmd = cmd_use
        msg.angular.z = cmd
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
    ap.add_argument('--learner', default='', help='DAgger: 학습 중인 인지의 차로 추정 토픽 (std_msgs/Float32MultiArray [유효, e, psi, 폭])')
    ap.add_argument('--beta', type=float, default=0.0, help='DAgger: 정답 제어기로 모는 확률 (2 초 구간마다)')
    ap.add_argument('--observe', action='store_true', help='시험: /cmd_vel 을 내지 않고 정답 기준으로 기록만 (다른 제어기가 몲), 이탈하면 끝')
    ap.add_argument('--test_radius', type=float, default=0.0, help='시험 코스 반경 (곡선 구간 구분, 0 = 직선)')
    ap.add_argument('--arc_m', type=float, default=120.0, help='시험: 곡선(또는 직선) 구간을 이만큼 달리면 끝')
    ap.add_argument('--tag', default='', help='시험 결과 줄에 붙일 이름 (조건)')
    ap.add_argument('--perturb', action='store_true', help='DAgger: learner 가 몰 때도 헤딩·옆 편차를 넣어 스스로 바로잡게 함')
    ap.add_argument('--no_bias', action='store_true', help='일부러 넣는 헤딩 편차·옆 치우침 끔 (폐루프 평가용)')
    ap.add_argument('--min_points', type=int, default=6)
    ap.add_argument('--image_topic', default='/sensing/camera/arducam/image_raw')
    ap.add_argument('--info_topic', default='/sensing/camera/arducam/camera_info')
    ap.add_argument('--label_topic', default='/ground_truth/camera/arducam/labels')
    a = ap.parse_args()
    rclpy.init()
    n = Collector(a)
    t0 = time.time()
    while rclpy.ok() and (a.observe or n.k < a.n) and time.time() - t0 < a.timeout:
        rclpy.spin_once(n, timeout_sec=0.05)
        if a.observe and (n.departed or (a.test_radius > 0 and n.arc_m >= a.arc_m)
                          or (a.test_radius <= 0 and len(n.obs) > 0 and n.obs[-1][0] - n.obs[0][0] > a.arc_m / max(a.speed, 0.3))):
            break
        if n.last_img is not None and time.time() - n.last_img > 10.0:
            print('영상 끊김 (시뮬레이터 멈춤) → 이 맵 끝냄', flush=True)
            break
    if not a.observe:
        n.pub.publish(Twist())
    if a.observe:
        O = np.array([(o[1], o[2], o[3], o[4], o[5], o[6]) for o in n.obs]) if n.obs else np.zeros((0, 6))
        TW = np.array([(o[0], o[7]) for o in n.obs]) if n.obs else np.zeros((0, 2))
        seg = np.ones(len(O), bool) if a.test_radius <= 0 else np.abs(O[:, 3]) > 0.7 / a.test_radius
        def stat(m):
            if m.sum() < 5:
                return None
            E = np.abs(O[m, 0])
            return {'cte_mean': round(float(E.mean()), 3), 'cte_p95': round(float(np.percentile(E, 95)), 3), 'cte_max': round(float(E.max()), 3),
                    'head_err_deg_mean': round(float(np.degrees(np.abs(O[m, 1])).mean()), 2), 'lost_frac': round(float(1 - O[m, 4].mean()), 3),
                    'v_mean': round(float(O[m, 5].mean()), 2), 'kappa_gt_mean': round(float(np.abs(O[m, 3]).mean()), 5), 'ticks': int(m.sum()),
                    'wdot_rms': round(float(np.sqrt(np.mean((np.diff(TW[m, 1]) / np.maximum(np.diff(TW[m, 0]), 1e-3)) ** 2))), 3)}   # 조향 떨림: yaw rate 변화율 RMS [rad/s²]
        rec = {'name': a.name, 'tag': a.tag, 'test_radius': a.test_radius, 'departed': bool(n.departed), 'arc_m': round(n.arc_m, 1),
               'vis_mean': round(float(np.mean(n.vis)), 3) if n.vis else None, 'seg': stat(seg), 'all': stat(np.ones(len(O), bool)),
               'time_s': round(float(n.obs[-1][0] - n.obs[0][0]), 1) if n.obs else 0.0}
        with open(os.path.join(a.out, 'test_runs.jsonl'), 'a') as f:
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
        print(f"시험 {a.tag} R={a.test_radius}: 이탈 {rec['departed']} 곡선 {rec['arc_m']} m, 구간 {rec['seg']}", flush=True)
    if a.learner and not a.observe:
        c = n.cl
        tot = c['learner_s'] + c['expert_s'] + c['fallback_s']
        rec = {'name': a.name, 'learner_frac': round(c['learner_s'] / max(tot, 1e-6), 3), 'interventions': c['interventions'],
               'fallback_s': round(c['fallback_s'], 1), 'drive_s': round(tot, 1),
               'abs_e_learner_mean': round(float(np.mean(c['abs_e_learner'])), 3) if c['abs_e_learner'] else None,
               'abs_e_learner_p95': round(float(np.percentile(c['abs_e_learner'], 95)), 3) if c['abs_e_learner'] else None}
        with open(os.path.join(a.out, 'closed_loop.jsonl'), 'a') as f:
            f.write(json.dumps(rec) + '\n')
    print(f'{n.k} 장 저장 → {a.out} ({a.name})', flush=True)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
