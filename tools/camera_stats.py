#!/usr/bin/env python3
"""카메라 영상 통계 — 실기 ROI 영상과 시뮬레이터 영상을 같은 지표로 잰다 (UFLD 입력과 같은 ROI 1600x320 기준).

입력
  real : ROI 영상 폴더 + metadata.csv(domain 열: day/night) + TuSimple 라벨(json lines, 선택)
  sim  : capture_camera.py 가 저장한 원본 1920x1200 영상(+ 라벨 영상) → Y=450:950 잘라 1600x320 으로 줄임
지표 (영상마다, 이후 조건별 분포 p5/p50/p95)
  lum_mean / lum_std        밝기 평균·표준편차 (0~255)
  lum_far / lum_mid / lum_near  위(먼 곳)·가운데·아래(가까운 곳) 1/3 밝기
  sharp                     선명도: 라플라시안 분산
  noise                     잡음: 노면 영역(아래 중앙) 고주파 잔차의 MAD×1.48
  sat                       채도 평균 (HSV S, 0~255)
  road_rg / road_bg         노면 색: R/G, B/G (색온도·화이트밸런스 지표, 1 = 무채색)
  lane_contrast             차선 대비: 차선 점 밝기 / 양옆 노면 밝기, 영상 안 상위 20% 점 (점선 빈칸 제외 목적, 라벨이 있을 때)
사용:
  python3 tools/camera_stats.py real <ROI폴더> [--labels test_label.json] --out real.json
  python3 tools/camera_stats.py sim <캡처폴더> --out sim.json
  python3 tools/camera_stats.py compare real.json sim.json
"""
import argparse
import csv
import glob
import json
import os
import sys

import cv2
import numpy as np

ROI_TOP, ROI_BOTTOM, W, H = 450, 950, 1600, 320
H_SAMPLES = np.linspace(0, H - 1, 56).astype(int)


def to_roi(img):
    if img.shape[0] == H and img.shape[1] == W:
        return img
    return cv2.resize(img[ROI_TOP:ROI_BOTTOM], (W, H), interpolation=cv2.INTER_LINEAR)


def lane_points_from_label(lab):
    """라벨 영상(픽셀 = 클래스, 2 흰 차선 3 노란 차선) → [(x, y)] (ROI 좌표)"""
    lab = cv2.resize(lab[ROI_TOP:ROI_BOTTOM], (W, H), interpolation=cv2.INTER_NEAREST)
    ys, xs = np.nonzero((lab == 2) | (lab == 3))
    if len(xs) > 4000:
        k = np.random.default_rng(0).choice(len(xs), 4000, replace=False)
        xs, ys = xs[k], ys[k]
    return list(zip(xs.tolist(), ys.tolist()))


def stats(bgr, lane_pts=None):
    g = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
    o = {'lum_mean': float(g.mean()), 'lum_std': float(g.std())}
    t = H // 3
    o['lum_far'], o['lum_mid'], o['lum_near'] = (float(g[:t].mean()), float(g[t:2 * t].mean()), float(g[2 * t:].mean()))
    o['sharp'] = float(cv2.Laplacian(g, cv2.CV_32F).var())
    road = g[int(H * 0.72):, int(W * 0.35):int(W * 0.65)]
    hp = road - cv2.GaussianBlur(road, (0, 0), 2.0)
    o['noise'] = float(1.4826 * np.median(np.abs(hp - np.median(hp))))
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    o['sat'] = float(hsv[..., 1].mean())
    patch = bgr[int(H * 0.72):, int(W * 0.35):int(W * 0.65)].reshape(-1, 3).astype(np.float32)
    b, gg, r = np.median(patch, 0) + 1e-3
    o['road_rg'], o['road_bg'] = float(r / gg), float(b / gg)
    if lane_pts:
        on, off = [], []
        for x, y in lane_pts:
            if 20 <= x < W - 20:                       # 라벨 ±3 px 안 최댓값 vs 양옆 15~20 px 노면
                on.append(g[y, x - 3:x + 4].max())
                off.append(0.5 * (g[y, x - 20:x - 14].mean() + g[y, x + 15:x + 21].mean()))
        if len(on) > 20:
            ratio = (np.array(on) + 1.0) / (np.array(off) + 1.0)       # 점선 빈칸 점도 라벨에 있어 상위 20% 점의 대비
            o['lane_contrast'] = float(np.percentile(ratio, 80))
    return o


def summarize(rows):
    keys = sorted({k for r in rows for k in r if k not in ('cond', 'file')})
    out = {}
    for c in sorted({r['cond'] for r in rows}):
        rs = [r for r in rows if r['cond'] == c]
        out[c] = {'n': len(rs)}
        for k in keys:
            v = np.array([r[k] for r in rs if k in r], float)
            if len(v):
                out[c][k] = [round(float(np.percentile(v, q)), 3) for q in (5, 50, 95)]
    return out


def run_real(d, labels, limit):
    lab = {}
    if labels and os.path.exists(labels):
        for line in open(labels):
            j = json.loads(line)
            pts = [(x, y) for ln in j['lanes'] for x, y in zip(ln, j['h_samples']) if x >= 0]
            lab[os.path.basename(j['raw_file'])] = pts
    meta = {}
    mp = os.path.join(d, 'metadata.csv')
    if os.path.exists(mp):
        for r in csv.DictReader(open(mp)):
            meta[os.path.basename(r['image'])] = r.get('domain', 'all')
    files = sorted(glob.glob(os.path.join(d, 'images', '*.png')) or glob.glob(os.path.join(d, '*.png')))
    if limit:
        files = files[::max(1, len(files) // limit)]
    rows = []
    for f in files:
        b = os.path.basename(f)
        s = stats(to_roi(cv2.imread(f)), lab.get(b))
        s['cond'], s['file'] = meta.get(b, 'all'), b
        rows.append(s)
    return rows


def run_sim(d, limit):
    rows = []
    files = sorted(glob.glob(os.path.join(d, '*', 'img_*.png')))
    if limit:
        files = files[::max(1, len(files) // limit)]
    for f in files:
        lf = f.replace('img_', 'lab_')
        pts = lane_points_from_label(cv2.imread(lf, cv2.IMREAD_GRAYSCALE)) if os.path.exists(lf) else None
        s = stats(to_roi(cv2.imread(f)), pts)
        s['cond'], s['file'] = os.path.basename(os.path.dirname(f)), os.path.basename(f)
        rows.append(s)
    return rows


def compare(a, b):
    A, B = json.load(open(a)), json.load(open(b))
    keys = sorted({k for c in list(A.values()) + list(B.values()) for k in c if k != 'n'})
    for ca in A:
        print(f'\n== 실기 {ca} (n={A[ca]["n"]})' + ''.join(f' | {cb} (n={B[cb]["n"]})' for cb in B))
        for k in keys:
            print(f'  {k:<14} {str(A[ca].get(k, "-")):<24}' + ''.join(f' {str(B[cb].get(k, "-")):<24}' for cb in B))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['real', 'sim', 'compare'])
    ap.add_argument('path')
    ap.add_argument('path2', nargs='?')
    ap.add_argument('--labels')
    ap.add_argument('--out')
    ap.add_argument('--limit', type=int, default=0, help='영상 수 상한 (고르게 뽑음)')
    a = ap.parse_args()
    if a.mode == 'compare':
        compare(a.path, a.path2)
        return
    rows = run_real(a.path, a.labels, a.limit) if a.mode == 'real' else run_sim(a.path, a.limit)
    s = summarize(rows)
    if a.out:
        json.dump(s, open(a.out, 'w'), ensure_ascii=False, indent=1)
    json.dump(s, sys.stdout, ensure_ascii=False, indent=1)


if __name__ == '__main__':
    main()
