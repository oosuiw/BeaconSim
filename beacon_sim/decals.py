"""노면 데칼 (카메라 화면 전용 — 라이다·정답 라벨은 그대로): 급제동 자국, 기름 얼룩, 노면 파손 조각.

  맵 (맵 시드):  파손 조각 (포트홀·땜질 자국) 차로 위 약 120 m 에 하나, 지나간 급제동 자국 약 400 m 에 한 쌍, 기름 얼룩 약 250 m 에 하나
  사고 (시나리오 시드): 사고 차마다 뒤(상류)로 이어진 급제동 자국 한 쌍 (8~30 m, 사고 차 각도로 휘어 들어감), 차 주변 기름·냉각수 얼룩 1~3 개
→ [{'tex', 'normal'(없으면 None), 'T' (map 4x4, 중심, x = 길이 방향, z = 노면 법선), 'len', 'wid', 'alpha'}]
"""
import json
import os

import numpy as np

from .common import ROOT

DECAL_DIR = os.path.join(ROOT, 'assets', 'textures', 'decals')


def available():
    return os.path.isfile(os.path.join(DECAL_DIR, 'meta.json'))


def _meta():
    return json.load(open(os.path.join(DECAL_DIR, 'meta.json')))


def _tex(name):
    return os.path.abspath(os.path.join(DECAL_DIR, name))


def _pose(m, s, t, yaw):
    T = m.pose(float(s), float(t))
    c, sn = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -sn, 0], [sn, c, 0], [0, 0, 1]])
    T = T.copy()
    T[:3, :3] = T[:3, :3] @ R
    return T


def _skid_pair(m, out, s_end, t_end, yaw_end, dir_, length, track, rng, strength=1.0):
    """멈춘 지점 (s_end, t_end) 에서 상류로 length 만큼, 끝 각도 yaw_end 로 휘어 들어가는 두 줄 (각 줄 2~3 토막)"""
    nseg = 3 if length > 15 else 2
    seg = length / nseg
    drift = float(rng.normal(0, 0.6))                    # 상류 시작점의 옆 치우침
    for j in range(nseg):
        f0, f1 = j / nseg, (j + 1) / nseg                # 0 = 끝(멈춘 곳), 1 = 시작(상류)
        fm = (f0 + f1) / 2
        yaw = yaw_end * (1 - fm) ** 2                     # 멈출 때만 크게 틀어짐
        s_c = s_end - dir_ * (fm * length)
        t_c = t_end + drift * fm ** 2
        for side in (-1, 1):
            T = _pose(m, s_c, t_c + side * track / 2, yaw)
            if dir_ < 0:                                  # 텍스처 세로(v) = 진행 방향 (끝이 진함)
                T[:3, :2] *= -1
            out.append({'tex': _tex('skid.png'), 'normal': None, 'T': T, 'len': seg + 0.4, 'wid': 0.24,
                        'alpha': float(np.clip(strength * (0.65 + 0.35 * (1 - fm)), 0, 1))})


def map_decals(m):
    if not available():
        return []
    meta = _meta()
    rng = np.random.default_rng(int(m.params.seed) * 5591 + 3)
    p = m.params
    out = []
    lanes = p.lanes

    def lane_t(side):
        return m.lane_center_t(int(rng.integers(lanes)), side)

    def ok(s):
        return 20 < s < m.length - 20 and not m.in_tunnel(s, margin=5)
    # 파손 조각
    s = float(rng.uniform(10, 120))
    while s < m.length:
        if ok(s):
            d = meta['damage'][int(rng.integers(len(meta['damage'])))]
            side = int(rng.choice([-1, 1]))
            t = lane_t(side) + float(rng.normal(0, 0.9))
            L = d['size_m'] * float(rng.uniform(0.6, 1.4))
            out.append({'tex': _tex(d['name'] + '.png'), 'normal': _tex(d['name'] + '_n.png'),
                        'T': _pose(m, s, t, float(rng.uniform(-np.pi, np.pi))), 'len': L, 'wid': L / d['aspect'], 'alpha': 1.0})
        s += float(rng.exponential(120.0))
    # 지나간 급제동 자국
    s = float(rng.uniform(50, 400))
    while s < m.length:
        if ok(s):
            side = int(rng.choice([-1, 1]))
            _skid_pair(m, out, s, lane_t(side), float(rng.normal(0, 0.05)), 1 if side < 0 else -1,
                       float(rng.uniform(10, 35)), 1.55, rng, strength=float(rng.uniform(0.35, 0.8)))
        s += float(rng.exponential(400.0))
    # 기름 얼룩
    s = float(rng.uniform(20, 250))
    while s < m.length:
        if ok(s):
            side = int(rng.choice([-1, 1]))
            L = float(rng.uniform(0.6, 2.0))
            out.append({'tex': _tex(meta['oil'][int(rng.integers(len(meta['oil'])))]), 'normal': None,
                        'T': _pose(m, s, lane_t(side) + float(rng.normal(0, 0.5)), float(rng.uniform(-np.pi, np.pi))),
                        'len': L, 'wid': L * float(rng.uniform(0.6, 1.0)), 'alpha': float(rng.uniform(0.5, 0.9))})
        s += float(rng.exponential(250.0))
    return out


def puddle_decals(m, env, seed):
    """젖은 노면 물웅덩이 (env.wet > 0.25): 바퀴 자국 사이·가장자리 낮은 곳, 젖은 정도에 비례 (터널 안 제외)"""
    wet = float(getattr(env, 'wet', 0.0))
    if not available() or wet <= 0.25:
        return []
    meta = _meta()
    if 'puddle' not in meta:
        return []
    rng = np.random.default_rng(int(seed) * 7411 + 5)
    p = m.params
    out = []
    s = float(rng.uniform(0, 40))
    while s < m.length - 5:
        s += float(rng.exponential(60.0 / wet))
        if m.in_tunnel(s, margin=5) or s >= m.length - 5:
            continue
        side = int(rng.choice([-1, 1]))
        lane = int(rng.integers(p.lanes))
        tc = m.lane_center_t(lane, side)
        t = tc + float(rng.choice([0.0, -0.9, 0.9, -1.6, 1.6], p=[0.15, 0.25, 0.25, 0.175, 0.175])) + float(rng.normal(0, 0.15))
        L = float(rng.uniform(0.8, 3.5)) * (0.6 + 0.6 * wet)
        k = int(rng.integers(len(meta['puddle'])))
        name = meta['puddle'][k]
        out.append({'tex': _tex(name), 'normal': None, 'orm': _tex(name.replace('.png', '_orm.png')),
                    'T': _pose(m, s, t, float(rng.uniform(-0.3, 0.3))), 'len': L, 'wid': L * float(rng.uniform(0.35, 0.7)),
                    'alpha': float(np.clip(0.55 + 0.45 * wet, 0, 1))})
    return out


def accident_decals(m, scn):
    """사고 차 뒤 급제동 자국 + 차 주변 얼룩 (scn: traffic.Scenario)"""
    if not available():
        return []
    from .traffic import NONVEH_KINDS
    meta = _meta()
    rng = np.random.default_rng(int(scn.sp.seed) * 6151 + 19)
    out = []
    for spec, s, t, yaw in scn.accident:
        if spec.kind == 'pedestrian' or spec.kind in NONVEH_KINDS:
            continue
        if rng.random() < 0.8:
            # 사고 차 후미(진행 방향 기준)에서 상류로. yaw: 진행 방향 기준 차 각도 (traffic 규약과 같은 부호)
            back = s - scn.dir * spec.length * 0.3
            # 끝 각도 = 사고 차 각도 (진행 방향 기준, accident_poses 와 같은 규약: 역방향이면 _skid_pair 가 180° 돌림)
            _skid_pair(m, out, back, t, float(np.clip(yaw, -0.6, 0.6)), scn.dir, float(rng.uniform(8, 30)), max(spec.width - 0.25, 1.3), rng, strength=float(rng.uniform(0.7, 1.0)))
        for _ in range(int(rng.integers(1, 4))):
            L = float(rng.uniform(0.8, 2.6))
            out.append({'tex': _tex(meta['oil'][int(rng.integers(len(meta['oil'])))]), 'normal': None,
                        'T': _pose(m, s + float(rng.normal(0, spec.length / 2)), t + float(rng.normal(0, 0.8)),
                                   float(rng.uniform(-np.pi, np.pi))),
                        'len': L, 'wid': L * float(rng.uniform(0.6, 1.0)), 'alpha': float(rng.uniform(0.6, 0.95))})
    return out
