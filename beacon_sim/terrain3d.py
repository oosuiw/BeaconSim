"""Terrain3D (Godot GDExtension, MIT) 용 높이맵·제어맵 — 도로 주변 넓은 지형 (화면 전용).

도로 가까이(중심선에서 TERRAIN_W 안)는 기존 지형 메시(scene._terrain, 라이다·라벨이 쓰는 것)와 같은 높이 식(_side_ground)을 쓰고,
그 바깥은 맵 시드 잡음 언덕이 멀어질수록 커짐 (지평선의 산·구릉). 포장 위는 노면 아래로 내림.
터널 위 산은 기존 덮개 메시(static_terrain__cover)가 그대로 맡음 (여기 높이는 띠 지형과 같아 터널 안을 막지 않음).
좌표: Godot (x = map x, y = map z, z = -map y), origin 을 뺀 값. 픽셀 (i, j) → (x0 + i·sp, z0 + j·sp).
"""
import json
import os

import numpy as np

SPACING = 1.0          # 정점 간격 [m] (포장 끝 경계가 매끄럽게)
MARGIN = 500.0         # 도로 경계 상자 바깥 여유 [m]
SINK = 0.35            # 포장 아래로 내리는 깊이 [m]
FAR_AMP = 45.0         # 먼 언덕 최대 높이 [m]
FAR_RAMP = (30.0, 350.0)   # 지형 띠 끝에서 언덕이 커지기 시작·다 커지는 거리 [m]


def _noise(x, y, seed, octaves=4, base=1 / 260.0):
    """값 잡음 fBm (numpy, 0~1 근처). x (W,) 열 좌표, y (H,) 행 좌표 → (H, W) 격자.
    격자라 쌍선형 보간이 축별로 나뉨: 값 = Vy · gᵀ · Uxᵀ (행렬곱 세 번)"""
    rng = np.random.default_rng(seed)
    out = np.zeros((len(y), len(x)))
    amp, f, tot = 1.0, base, 0.0

    def interp(c):
        i0 = np.floor(c).astype(int)
        fc = c - i0
        fc = fc * fc * (3 - 2 * fc)
        U = np.zeros((len(c), 64))
        r = np.arange(len(c))
        np.add.at(U, (r, i0 % 64), 1 - fc)
        np.add.at(U, (r, (i0 + 1) % 64), fc)
        return U

    for _ in range(octaves):
        g = rng.random((64, 64))
        ox, oy = rng.uniform(0, 64, 2)
        out += amp * (interp(y * f + oy) @ g.T @ interp(x * f + ox).T)
        tot += amp
        amp *= 0.5
        f *= 2.0
    return out / tot


def build(m, origin, out_dir):
    """맵 → out_dir/terrain_h.f32, terrain_c.u32 (행 우선, Godot z 방향 행) + 정보 dict"""
    meta = os.path.join(out_dir, 'info.json')
    if os.path.isfile(meta):                       # 같은 정적 장면(같은 맵) 재사용
        try:
            return json.load(open(meta))
        except Exception:  # noqa: BLE001
            pass
    from scipy.spatial import cKDTree
    from .scene import TERRAIN_W, _side_ground
    pv = float(m.paved_t)
    ss = np.r_[np.arange(0.0, m.length, 1.0), m.length]
    cx, cy, cz, th = m.frame(ss)
    gx0, gx1 = cx.min() - MARGIN, cx.max() + MARGIN
    gy0, gy1 = cy.min() - MARGIN, cy.max() + MARGIN
    # Godot: x = mx - ox, z = -(my - oy) → z 최소는 my 최대
    x0 = float(np.floor((gx0 - origin[0]) / SPACING) * SPACING)
    z0 = float(np.floor((-(gy1 - origin[1])) / SPACING) * SPACING)
    W = int(np.ceil((gx1 - gx0) / SPACING)) + 1
    H = int(np.ceil((gy1 - gy0) / SPACING)) + 1
    gx = x0 + np.arange(W) * SPACING
    gz = z0 + np.arange(H) * SPACING
    MX = (gx[None, :] + origin[0]) * np.ones((H, 1))
    MY = (-gz[:, None] + origin[1]) * np.ones((1, W))
    P = np.c_[MX.ravel(), MY.ravel()]
    _, idx = cKDTree(np.c_[cx, cy]).query(P, workers=-1)
    dx, dy = P[:, 0] - cx[idx], P[:, 1] - cy[idx]
    sr = ss[idx] + dx * np.cos(th[idx]) + dy * np.sin(th[idx])
    s = np.clip(sr, 0.0, m.length)
    over = np.maximum(np.maximum(-sr, sr - m.length), 0.0)      # 도로 양 끝 너머: 끝점까지 실제 거리
    t = -dx * np.sin(th[idx]) + dy * np.cos(th[idx])
    side = np.where(t >= 0, 1.0, -1.0)
    d = np.hypot(np.abs(t), over) - pv
    dmax = TERRAIN_W - pv
    h = np.empty(len(P))
    road = (d <= 0) & (over <= 0)
    d = np.maximum(d, 0.0)
    h[road] = m.surface_z(s[road], t[road]) - SINK
    # 띠 안·밖: 기존 지형 메시와 같은 식 (띠 밖은 띠 끝 높이에서 시작)
    off = ~road
    dc = np.minimum(d[off], dmax)
    so, sd = s[off], side[off]
    hz = np.empty(off.sum())
    for sg in (-1.0, 1.0):
        k = sd == sg
        hz[k] = m.surface_z(so[k], sg * pv) + _side_ground(m, so[k], sg, dc[k])
    # 먼 언덕: 띠 끝에서 멀어질수록 (부드럽게) 커짐. 잡음은 맵 시드로 결정
    far = np.clip((d[off] - dmax - FAR_RAMP[0]) / (FAR_RAMP[1] - FAR_RAMP[0]), 0, 1)
    far = far * far * (3 - 2 * far)
    seed = int(m.params.seed) * 7919 + 13
    n = _noise(gx + origin[0], -gz + origin[1], seed).ravel()[off]
    hz += far * FAR_AMP * np.clip((n - 0.3) / 0.5, 0, 1) ** 1.3
    h[off] = hz
    h = (h - origin[2]).astype(np.float32).reshape(H, W)
    # 제어맵: 비트0 = 자동 셰이더 (경사로 풀/바위)
    c = np.ones((H, W), np.uint32)
    os.makedirs(out_dir, exist_ok=True)
    hp, cp = os.path.join(out_dir, 'terrain_h.f32'), os.path.join(out_dir, 'terrain_c.u32')
    h.tofile(hp)
    c.tofile(cp)
    tex = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'assets', 'textures', 'terrain'))
    info = {'w': W, 'h': H, 'x0': x0, 'z0': z0, 'spacing': SPACING, 'height': os.path.abspath(hp),
            'control': os.path.abspath(cp), 'tex_dir': tex}
    json.dump(info, open(meta, 'w'))
    return info
