"""도로변 실사 소품 (Poly Haven CC0 모델, assets/props/polyhaven/variants/*.gltf) 배치 — 맵마다 결정적.

화면(Godot)은 glTF 를 그대로 불러 텍스처째 그리고, 라이다(RGL)는 같은 파일의 메시로 레이캐스트한다.
배치 (국내 고속도로변 기준, 포장 끝 = m.paved_t 바깥):
  풀(고사리·쐐기풀)  0.5~8 m 사면, 무리 지어 (roadside_clutter 밀도)
  바위               3~15 m, 드물게
  전신주             한쪽, 15~25 m, 40~60 m 간격, 길이의 약 40 % 구간
  철망 울타리         도로 경계, 8~15 m, 일부 구간 (판 1.9 m + 기둥). 라이다는 기둥만 (철망은 대부분 구멍)
  콘크리트 방호블록    바깥 길어깨 한 줄 3~8 개, 약 2 km 에 한 번 (임시 작업 구간)
  도로 낙하물         폐타이어·녹슨 휠·상자·쓰레기 봉투·시멘트 포대·플라스틱 상자·나무 상자 (road_debris 개/km).
                     70 % 바깥 갓길, 30 % 차로 위 (차로 위는 납작하고 무른 것만: 상자·봉투·포대·타이어). 라벨 accident (도로 위 장애물)
터널 안·갠트리 근처에는 두지 않음 (낙하물은 터널 안에도).
"""
import json
import os

import numpy as np

from .common import ROOT

PH_DIR = os.path.join(ROOT, 'assets', 'props', 'polyhaven')
VAR_DIR = os.path.join(PH_DIR, 'variants')
# variants/ 가 아닌 파일 (원본 그대로 쓰는 풀, tools/lighten_tree.py 로 경량화한 나무)
PATHS = {'grass_medium': 'grass_medium_02/grass_medium_02_1k.gltf', 'grass_bermuda': 'grass_bermuda_01/grass_bermuda_01_1k.gltf',
         **{k: f'{k}/{k}_1k.gltf' for k in ('old_tyre', 'rusted_wheel_rim_01', 'cardboard_box_01', 'trashbag', 'cement_bag',
                                            'plastic_crate_01', 'wooden_crate_01')},
         **{k: f'{k}/{k}_lite.gltf' for k in ('island_tree_01', 'island_tree_02', 'island_tree_03', 'jacaranda_tree',
                                               'fir_tree_01', 'pine_tree_01')}}

# 이름 → (라벨 클래스, 배율, 라이다에 넣을지)
SPEC = {
    'fern_a': ('terrain', 1.0, True), 'fern_b': ('terrain', 1.0, True), 'fern_c': ('terrain', 1.0, True), 'fern_d': ('terrain', 1.0, True),
    'nettle_tall_a': ('terrain', 4.0, True), 'nettle_tall_b': ('terrain', 4.0, True),
    'nettle_medium_a': ('terrain', 4.5, True), 'nettle_medium_b': ('terrain', 5.0, True),
    'boulder': ('terrain', 1.0, True), **{f'rock_moss_{i}': ('terrain', 0.6, True) for i in range(1, 7)},
    'epole_1': ('pole', 1.6, True), 'epole_2': ('pole', 1.6, True), 'epole_3': ('pole', 1.6, True),
    'fence_panel': ('barrier', 1.0, False), 'fence_post': ('pole', 1.0, True),
    'concrete_barrier_a': ('barrier', 1.0, True), 'concrete_barrier_b': ('barrier', 1.0, True),
    'grass_medium': ('terrain', 1.0, True), 'grass_bermuda': ('terrain', 1.0, True),
    'island_tree_01': ('terrain', 1.0, True), 'island_tree_02': ('terrain', 1.0, True), 'island_tree_03': ('terrain', 1.2, True),
    'jacaranda_tree': ('terrain', 0.8, True), 'fir_tree_01': ('terrain', 1.0, True), 'pine_tree_01': ('terrain', 1.0, True),
    'old_tyre': ('accident', 1.1, True), 'rusted_wheel_rim_01': ('accident', 1.0, True), 'cardboard_box_01': ('accident', 1.3, True),
    'trashbag': ('accident', 1.0, True), 'cement_bag': ('accident', 1.0, True), 'plastic_crate_01': ('accident', 1.4, True),
    'wooden_crate_01': ('accident', 1.2, True),
}
ROAD_DEBRIS = ['old_tyre', 'rusted_wheel_rim_01', 'cardboard_box_01', 'trashbag', 'cement_bag', 'plastic_crate_01', 'wooden_crate_01']
DEBRIS_IN_LANE = ['old_tyre', 'cardboard_box_01', 'trashbag', 'cement_bag']
_LIE = {'old_tyre': 0.08, 'rusted_wheel_rim_01': 0.08}      # 서 있는 원본 → 눕힘 (두께 절반만큼 올림)
GRASS = ['grass_medium', 'grass_bermuda']
TREES = [('island_tree_01', 0.17), ('island_tree_02', 0.17), ('island_tree_03', 0.16), ('jacaranda_tree', 0.10),
         ('fir_tree_01', 0.20), ('pine_tree_01', 0.20)]
PLANTS = ['fern_a', 'fern_b', 'fern_c', 'fern_d', 'nettle_tall_a', 'nettle_tall_b', 'nettle_medium_a', 'nettle_medium_b']
ROCKS = ['boulder'] + [f'rock_moss_{i}' for i in range(1, 7)]
POLES = ['epole_1', 'epole_2', 'epole_3']


def available():
    return os.path.isfile(os.path.join(VAR_DIR, 'variants.json'))


def path(name):
    return os.path.join(PH_DIR, PATHS[name]) if name in PATHS else os.path.join(VAR_DIR, name + '.gltf')


_MESH = {}


def mesh(name):
    """라이다용 (v, f) — 로컬 (x 전방, y 왼쪽, z 위), 배율 적용. glTF (x, y 위, z) → (x, -z, y)"""
    if name not in _MESH:
        from . import glb_load
        g = glb_load.load(path(name))
        vs, fs, n = [], [], 0
        for p in g['prims']:
            vs.append(p['v'])
            fs.append(p['f'] + n)
            n += len(p['v'])
        V = np.concatenate(vs)
        V = np.c_[V[:, 0], -V[:, 2], V[:, 1]] * SPEC[name][1]
        _MESH[name] = (V.astype(np.float32), np.concatenate(fs).astype(np.int32))
    return _MESH[name]


def _yaw(T, a):
    c, s = np.cos(a), np.sin(a)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    T = T.copy()
    T[:3, :3] = T[:3, :3] @ R
    return T


def place(m):
    """맵 → [(이름, T (4x4 map 좌표, 로컬 x 전방 y 왼쪽 z 위))] (맵 시드로 결정적)"""
    if not available():
        return []
    from .scene import _side_ground
    p = m.params
    rng = np.random.default_rng(int(p.seed) * 977 + 41)
    dens = float(getattr(p, 'roadside_clutter', 0.0))
    pv = m.paved_t
    out = []

    def ok(s, margin=30.0):
        from .overpass import near
        return 5.0 < s < m.length - 5.0 and not m.in_tunnel(s, margin=margin) and all(abs(s - g) > 25 for g in m.gantries) \
            and not near(m, s, 5.0)

    def at(name, s, side, d, yaw=None, z_extra=0.0):
        ground = float(_side_ground(m, s, side, d)) + float(m.surface_z(s, side * pv) - m.surface_z(s, side * (pv + d)))
        T = m.pose(s, side * (pv + d))
        T = T.copy()
        T[:3, 3] = T[:3, 3] + T[:3, 2] * (ground + z_extra)
        out.append((name, _yaw(T, float(rng.uniform(-np.pi, np.pi)) if yaw is None else yaw)))

    # 풀: 무리 지어
    if dens > 0:
        for side in (-1, 1):
            s = float(rng.uniform(2, 10))
            while s < m.length - 2:
                s += float(rng.exponential(8.0 / dens))
                if not ok(s, 5.0):
                    continue
                d0 = 0.5 + float(rng.exponential(2.0))
                if d0 > 8.0:
                    continue
                for _ in range(int(rng.integers(2, 7))):
                    at(str(rng.choice(PLANTS + GRASS)), s + float(rng.uniform(-1.5, 1.5)), side, d0 + float(rng.uniform(-0.6, 0.6)))
    # 나무: 포장 끝 10~40 m, 무리 지어 (낮은 나무 3 종·활엽수·전나무·소나무 3 그루 묶음)
    if dens > 0:
        names = [t[0] for t in TREES]
        w = np.array([t[1] for t in TREES])
        for side in (-1, 1):
            s = float(rng.uniform(10, 60))
            while s < m.length - 5:
                s += float(rng.exponential(120.0 / dens))
                if not ok(s, 20.0):
                    continue
                for _ in range(int(rng.integers(1, 4))):
                    at(str(rng.choice(names, p=w / w.sum())), s + float(rng.uniform(-8, 8)), side, float(rng.uniform(10, 40)), z_extra=-0.1)
    # 바위: 드물게
    for side in (-1, 1):
        s = float(rng.uniform(20, 200))
        while s < m.length:
            if ok(s):
                at(str(rng.choice(ROCKS)), s, side, float(rng.uniform(3, 15)), z_extra=-0.15)
            s += float(rng.exponential(250.0))
    # 전신주: 한쪽, 길이의 약 40 % 구간
    side = int(rng.choice([-1, 1]))
    a = float(rng.uniform(0, m.length * 0.6))
    b = a + m.length * 0.4
    d = float(rng.uniform(15, 25))
    pole = str(rng.choice(POLES))
    s = a
    while s < b:
        if ok(s):
            at(pole, s, side, d + float(rng.uniform(-0.5, 0.5)), yaw=np.pi / 2 if side < 0 else -np.pi / 2)
        s += float(rng.uniform(40, 60))
    # 철망 울타리: 도로 경계, 양쪽 각각 일부 구간 (판 1.9 m 마다 기둥)
    for side in (-1, 1):
        if rng.random() < 0.5:
            continue
        a = float(rng.uniform(0, m.length * 0.7))
        L = float(rng.uniform(150, 500))
        d = float(rng.uniform(8, 15))
        s = a
        while s < min(a + L, m.length - 5):
            if ok(s, 10.0):
                at('fence_post', s, side, d, yaw=0.0)
                at('fence_panel', s + 0.98, side, d, yaw=0.0)
            s += 1.96
    # 도로 낙하물 (따로 뽑는 난수: 기존 배치 재현성 유지)
    rd = float(getattr(p, 'road_debris', -1.0))
    drng = np.random.default_rng(int(p.seed) * 389 + 7)
    if rd < 0:
        rd = float(drng.uniform(0.0, 5.0))
    if rd > 0:
        Rx = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)      # 로컬 x 축 -90°: 원본의 얇은 축(로컬 -y) → 위
        s = float(drng.uniform(20, 300))
        while s < m.length - 20:
            s += float(drng.exponential(1000.0 / rd))
            if not (20 < s < m.length - 20):
                continue
            side = int(drng.choice([-1, 1]))
            if drng.random() < 0.7:
                name = str(drng.choice(ROAD_DEBRIS))
                t0 = side * (p.barrier_half + p.inner_shoulder + p.lanes * p.lane_width + 0.4)
                t = t0 + side * float(drng.uniform(0, max(m.edge_t - abs(t0) - 0.6, 0.1)))
            else:
                name = str(drng.choice(DEBRIS_IN_LANE))
                t = m.lane_center_t(int(drng.integers(p.lanes)), side) + float(drng.uniform(-1.2, 1.2))
            T = m.pose(s, t)
            T = _yaw(T, float(drng.uniform(-np.pi, np.pi)))
            if name in _LIE:
                T = T.copy()
                T[:3, :3] = T[:3, :3] @ Rx
                T[:3, 3] = T[:3, 3] + m.pose(s, t)[:3, 2] * _LIE[name] * SPEC[name][1]   # 노면 법선 방향으로 두께 절반
            out.append((name, T))
    # 콘크리트 방호블록: 바깥 길어깨 한 줄 (임시 작업 구간)
    sh = getattr(p, 'outer_shoulder', 3.0)
    for side in (-1, 1):
        s = float(rng.uniform(300, 2000))
        while s < m.length - 50:
            if ok(s):
                kind = str(rng.choice(['concrete_barrier_a', 'concrete_barrier_b']))
                t = side * (m.edge_t - sh * 0.4)
                for k in range(int(rng.integers(3, 9))):
                    sk = s + k * 1.6
                    T = m.pose(sk, t)
                    T = _yaw(T, float(rng.uniform(-0.03, 0.03)))
                    out.append((kind, T))
            s += float(rng.uniform(1500, 2500))
    return out


def instances_by_name(m):
    """→ {이름: [T, ...]}"""
    d = {}
    for name, T in place(m):
        d.setdefault(name, []).append(T)
    return d


def summary(m):
    c = {}
    for name, _ in place(m):
        c[name] = c.get(name, 0) + 1
    return c


def variants_meta():
    return json.load(open(os.path.join(VAR_DIR, 'variants.json')))
