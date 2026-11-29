#!/usr/bin/env python3
"""시뮬레이터 카메라 영상 + 정답 라벨 영상 → TuSimple 형식 차선 시험 세트 (ROI 잘라 줄임).

입력: <캡처 루트>/<조건>/img_XXX.png, lab_XXX.png  (tools/capture_camera.py 결과, 라벨: 2 흰 차선, 3 노란 차선)
출력: <출력>/images/<조건>_<k>.png (ROI 1600x320), test_label.json (줄마다 {lanes, h_samples, raw_file}),
      metadata.csv (image, domain = 조건 이름)
정답: 내 차로 양쪽 선 2개 (실기 시험 세트와 같은 규칙). 56 개 가로줄마다 차선 화소 덩어리를 찾고, 아래에서 위로
      차로 가운데를 따라가며 바로 왼쪽·오른쪽 덩어리를 고름. 점선 빈칸·가려진 곳은 -2 (보이는 곳만 정답).
사용: python3 tools/sim_lane_tusimple.py <캡처 루트> <출력> [--roi 450 950] [--size 1600 320]
"""
import argparse
import csv
import glob
import json
import os

import cv2
import numpy as np


def runs(row):
    """1 차원 마스크 → 덩어리 가운데 x 목록"""
    xs = np.nonzero(row)[0]
    if len(xs) == 0:
        return []
    cut = np.nonzero(np.diff(xs) > 3)[0]
    out, a = [], 0
    for c in list(cut) + [len(xs) - 1]:
        seg = xs[a:c + 1]
        out.append(float(seg.mean()))
        a = c + 1
    return out


def ego_lines(mask, hs, W, x0):
    """mask (H, W) 차선 화소 → (왼쪽 선, 오른쪽 선) 각 len(hs) 개 x (-2 = 없음)"""
    n = len(hs)
    left, right = [-2] * n, [-2] * n
    mid = x0
    width = None                                     # 지금 줄의 차로 폭 [px] (위로 갈수록 좁아짐)
    for i in range(n - 1, -1, -1):                   # 아래(가까운 곳)부터
        cs = runs(mask[hs[i]])
        ls = [c for c in cs if c < mid]
        rs = [c for c in cs if c > mid]
        lim = (0.75 * width) if width else W * 0.45
        lc = max(ls) if ls and mid - max(ls) < lim else None
        rc = min(rs) if rs and min(rs) - mid < lim else None
        if lc is not None:
            left[i] = int(round(lc))
        if rc is not None:
            right[i] = int(round(rc))
        if lc is not None and rc is not None:
            mid = 0.5 * (lc + rc)
            width = rc - lc
        elif width:
            width *= 0.97                            # 위로 갈수록 좁아짐 (한쪽만 보일 때 추정)
            if lc is not None:
                mid = lc + width / 2
            elif rc is not None:
                mid = rc - width / 2
    return left, right


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src')
    ap.add_argument('out')
    ap.add_argument('--roi', type=int, nargs=2, default=[450, 950])
    ap.add_argument('--size', type=int, nargs=2, default=[1600, 320])
    ap.add_argument('--min_points', type=int, default=6, help='선마다 보이는 점이 이보다 적으면 정답에서 뺌')
    a = ap.parse_args()
    W, H = a.size
    hs = np.linspace(0, H - 1, 56).astype(int).tolist()
    os.makedirs(os.path.join(a.out, 'images'), exist_ok=True)
    rows, n_lines = [], []
    with open(os.path.join(a.out, 'test_label.json'), 'w') as fj:
        for d in sorted(glob.glob(os.path.join(a.src, '*'))):
            cond = os.path.basename(d).rsplit('_', 1)[0] if os.path.basename(d)[-1].isdigit() else os.path.basename(d)
            for f in sorted(glob.glob(os.path.join(d, 'img_*.png'))):
                lf = f.replace('img_', 'lab_')
                if not os.path.exists(lf):
                    continue
                img = cv2.imread(f)
                lab = cv2.imread(lf, cv2.IMREAD_GRAYSCALE)
                roi = cv2.resize(img[a.roi[0]:a.roi[1]], (W, H), interpolation=cv2.INTER_LINEAR)
                lm = cv2.resize(lab[a.roi[0]:a.roi[1]], (W, H), interpolation=cv2.INTER_NEAREST)
                mask = (lm == 2) | (lm == 3)
                cx = 1003.85 * W / img.shape[1]       # 주점 x (카메라는 차로 가운데를 봄)
                L, R = ego_lines(mask, hs, W, cx)
                lanes = [ln for ln in (L, R) if sum(x >= 0 for x in ln) >= a.min_points]
                name = f'{os.path.basename(d)}_{os.path.basename(f)[4:-4]}.png'
                cv2.imwrite(os.path.join(a.out, 'images', name), roi)
                fj.write(json.dumps({'lanes': lanes, 'h_samples': hs, 'raw_file': f'images/{name}'}) + '\n')
                rows.append({'image': f'images/{name}', 'domain': cond})
                n_lines.append(len(lanes))
    with open(os.path.join(a.out, 'metadata.csv'), 'w', newline='') as fm:
        w = csv.DictWriter(fm, fieldnames=['image', 'domain'])
        w.writeheader()
        w.writerows(rows)
    c = np.bincount(n_lines, minlength=3)
    print(f'{len(rows)} 장 → {a.out}  (정답 선 0/1/2 개: {c[0]}/{c[1]}/{c[2]})')


if __name__ == '__main__':
    main()
