#!/usr/bin/env python3
"""노면 데칼 텍스처 만들기 → assets/textures/decals/

  - damage_*.png : ambientCG AsphaltDamageSet001/002 (CC0) 의 조각별 잘라내기 (색 + 불투명도 → RGBA), 법선은 *_n.png
  - skid.png     : 급제동 타이어 자국 (절차 생성, 한 줄) — 길이 방향 = 세로(v)
  - oil_*.png    : 기름·냉각수 얼룩 (절차 생성)
사용: python tools/make_decals.py <ambientCG 압축 푼 폴더 (AsphaltDamageSet001/ ...)>
"""
import glob
import json
import os
import sys

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, 'assets', 'textures', 'decals')


def fbm(h, w, seed, octaves=5, base=4):
    rng = np.random.default_rng(seed)
    out = np.zeros((h, w))
    amp, tot = 1.0, 0.0
    for o in range(octaves):
        n = base * 2 ** o
        g = rng.random((n + 1, n + 1))
        out += amp * cv2.resize(g, (w, h), interpolation=cv2.INTER_CUBIC)
        tot += amp
        amp *= 0.5
    return out / tot


def damage(src):
    meta = []
    k = 0
    for aset in ('AsphaltDamageSet001', 'AsphaltDamageSet002'):
        d = os.path.join(src, aset)
        col = cv2.imread(glob.glob(d + '/*_Color.png')[0], cv2.IMREAD_COLOR)
        op = cv2.imread(glob.glob(d + '/*_Opacity.png')[0], 0)
        nrm = cv2.imread(glob.glob(d + '/*_NormalGL.png')[0], cv2.IMREAD_COLOR)
        n, lab, st, _ = cv2.connectedComponentsWithStats((op > 20).astype(np.uint8), 8)
        for i in range(1, n):
            x, y, w, h, area = st[i]
            if area < 4000:
                continue
            pad = 4
            x0, y0, x1, y1 = max(x - pad, 0), max(y - pad, 0), min(x + w + pad, op.shape[1]), min(y + h + pad, op.shape[0])
            a = op[y0:y1, x0:x1] * (lab[y0:y1, x0:x1] == i)
            rgba = np.dstack([col[y0:y1, x0:x1], a]).astype(np.uint8)
            name = f'damage_{k}'
            cv2.imwrite(os.path.join(OUT, name + '.png'), rgba)
            cv2.imwrite(os.path.join(OUT, name + '_n.png'), nrm[y0:y1, x0:x1])
            # 원본 세트 한 장 ≈ 2 m (ambientCG 표기 없음 → 포트홀·패치 크기로 가정)
            meta.append({'name': name, 'aspect': round(w / h, 3), 'size_m': round(2.0 * max(w, h) / op.shape[0], 3),
                         'kind': 'patch' if aset.endswith('1') else 'gravel'})
            k += 1
    return meta


def skid():
    h, w = 1024, 64                      # 세로 = 길이 방향
    rng = np.random.default_rng(3)
    u = (np.arange(w) + 0.5) / w
    prof = np.clip(1 - np.abs(u - 0.5) / 0.5, 0, 1) ** 0.35          # 가장자리 부드럽게
    tread = 0.75 + 0.25 * np.sin(u * np.pi * 9) ** 2                  # 트레드 줄무늬 (길이 방향)
    n = fbm(h, w, 11, 4, 3)
    streak = cv2.resize(rng.random((h // 64, w)), (w, h), interpolation=cv2.INTER_CUBIC)
    v = (np.arange(h) + 0.5) / h
    ends = np.clip(v / 0.12, 0, 1) * np.clip((1 - v) / 0.05, 0, 1)   # 시작(약하게) ~ 끝(진하게 멈춤)
    gain = 0.35 + 0.65 * v                                            # 멈출수록 진함
    a = prof[None, :] * tread[None, :] * (0.55 + 0.45 * n) * (0.7 + 0.3 * streak) * ends[:, None] * gain[:, None]
    a = np.clip(a * 1.5, 0, 1)
    rgb = np.full((h, w, 3), (16, 16, 18), np.uint8)
    cv2.imwrite(os.path.join(OUT, 'skid.png'), np.dstack([rgb, (a * 255).astype(np.uint8)]))


def oil(k):
    s = 512
    n = fbm(s, s, 100 + k, 6, 3)
    yy, xx = np.mgrid[0:s, 0:s] / s - 0.5
    r = np.hypot(xx * (1 + 0.3 * k % 2), yy)
    m = np.clip((0.42 - r + 0.22 * (n - 0.5)) / 0.06, 0, 1)
    core = np.clip((0.3 - r + 0.2 * (n - 0.5)) / 0.15, 0, 1)
    a = m * (0.35 + 0.4 * core) * (0.8 + 0.2 * fbm(s, s, 200 + k, 4, 8))
    rgb = np.dstack([np.full((s, s), 14), np.full((s, s), 13), np.full((s, s), 11)]).astype(np.uint8)
    cv2.imwrite(os.path.join(OUT, f'oil_{k}.png'), np.dstack([rgb, (np.clip(a, 0, 1) * 255).astype(np.uint8)]))


def puddle(k):
    """물웅덩이: 알파 = 가장자리가 들쭉날쭉한 덩어리, 색 = 어두운 물, ORM (G = 거칠기 거의 0) → 하늘·주변 반사"""
    s = 512
    n = fbm(s, s, 300 + k, 6, 2)
    yy, xx = np.mgrid[0:s, 0:s] / s - 0.5
    r = np.hypot(xx * (1.0 + 0.6 * (k % 2)), yy * (1.0 + 0.4 * ((k + 1) % 2)))
    a = np.clip((0.40 - r + 0.30 * (n - 0.5)) / 0.04, 0, 1)
    rgb = np.dstack([np.full((s, s), 12), np.full((s, s), 12), np.full((s, s), 13)]).astype(np.uint8)
    cv2.imwrite(os.path.join(OUT, f'puddle_{k}.png'), np.dstack([rgb, (a * 235).astype(np.uint8)]))
    orm = np.dstack([np.full((s, s), 0), np.full((s, s), 6), np.full((s, s), 255)]).astype(np.uint8)   # BGR: B=금속 0, G=거칠기, R=AO
    orm[..., 0] = 0
    cv2.imwrite(os.path.join(OUT, f'puddle_{k}_orm.png'), orm)


def main():
    os.makedirs(OUT, exist_ok=True)
    meta = {'damage': damage(sys.argv[1]), 'skid': 'skid.png', 'oil': [f'oil_{k}.png' for k in range(3)],
            'puddle': [f'puddle_{k}.png' for k in range(4)]}
    for k in range(4):
        puddle(k)
    skid()
    for k in range(3):
        oil(k)
    json.dump(meta, open(os.path.join(OUT, 'meta.json'), 'w'), indent=1)
    open(os.path.join(OUT, 'LICENSE.txt'), 'w').write(
        'damage_*: ambientCG AsphaltDamageSet001/002 (https://ambientcg.com), CC0 1.0 — 조각별로 잘라 RGBA 로 다시 저장.\n'
        'skid.png, oil_*.png: BeaconSim 절차 생성 (tools/make_decals.py).\n')
    print(len(meta['damage']), '파손 조각')


if __name__ == '__main__':
    main()
