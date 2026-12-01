"""도로 모델(roadgen.RoadModel) → 3D 씬 메시와 NPC 교통.

같은 정의를 sim_core(RGL 레이캐스트), camera_node(래스터 렌더), app(뷰어), export(PCD)가 함께 쓴다.
NPC 위치는 시뮬레이션 시각의 결정적 함수라 프로세스 간 상태 공유가 필요 없다.
"""
from dataclasses import dataclass

import numpy as np

from .roadgen import RoadModel

# 시맨틱 클래스 id (RGL entity id = 점별 정답 라벨)
CLASS = {
    'road': 1, 'lane_white': 2, 'lane_yellow': 3, 'guardrail': 4, 'barrier': 5,
    'terrain': 6, 'tunnel': 7, 'vehicle': 8, 'robot': 9, 'sign': 10, 'pole': 11, 'accident': 12, 'pedestrian': 13,
    'truck': 14, 'bus': 15, 'trailer': 16,
}
# 주행 차량 라벨: 승용(car) = 'vehicle'(8), 트럭 = 14, 버스 = 15, 세미 트레일러의 트레일러 = 16 (라이다 정답에서 차종으로 다시 매김). 사고 차량은 12

# 반사율(0~1). LiDAR intensity 계산과 raydrop에 쓴다. 실차 로그로 보정할 값.
RETRO = {
    'road': 0.10, 'lane_white': 0.55, 'lane_yellow': 0.45, 'guardrail': 0.35, 'barrier': 0.30,
    'terrain': 0.15, 'tunnel': 0.40, 'vehicle': 0.25, 'robot': 0.30, 'sign': 0.90, 'pole': 0.30,
    'accident': 0.25, 'pedestrian': 0.20, 'truck': 0.30, 'bus': 0.30, 'trailer': 0.30,
}

# 레이더 RCS (dBsm)
RCS = {'vehicle_car': 10.0, 'vehicle_truck': 20.0, 'truck': 20.0, 'bus': 20.0, 'trailer': 20.0, 'guardrail': 0.0, 'barrier': -5.0,
       'tunnel': 5.0, 'sign': 15.0, 'pole': -5.0, 'road': -50.0, 'terrain': -50.0,
       'lane_white': -50.0, 'lane_yellow': -50.0, 'robot': 0.0, 'accident': 10.0, 'pedestrian': -5.0}

COLOR = {
    'road': (0.23, 0.225, 0.212),       # 아스팔트: 실기 낮 노면 R/G 1.03 · B/G 0.88 (약간 따뜻함)
    'lane_white': (0.92, 0.92, 0.90), 'lane_yellow': (0.95, 0.75, 0.10),
    'guardrail': (0.70, 0.72, 0.74), 'barrier': (0.62, 0.62, 0.60), 'terrain': (0.30, 0.42, 0.22),
    'tunnel': (0.55, 0.55, 0.52), 'sign': (0.05, 0.40, 0.20), 'pole': (0.55, 0.55, 0.55),
}

MESH_DS = 2.0          # 노면/구조물 종방향 샘플 간격 [m]
PAINT_Z = 0.003        # 차선 도료 두께 (z-fighting 방지)
TUNNEL_WALL_H = 4.0
TUNNEL_CROWN = 8.0
TUNNEL_COVER = 12.0    # 터널 위 산 높이 (노면 기준)
TERRAIN_W = 80.0


@dataclass
class Part:
    name: str
    cls: str
    v: np.ndarray
    f: np.ndarray
    color: tuple = None
    retro: float = None
    sth: np.ndarray = None     # 정점별 (s, t, h): 터널 조명 등 후처리용

    def __post_init__(self):
        self.v = np.asarray(self.v, dtype=np.float32)
        self.f = np.asarray(self.f, dtype=np.int32)
        if self.color is None:
            self.color = COLOR.get(self.cls, (0.5, 0.5, 0.5))
        if self.retro is None:
            self.retro = RETRO.get(self.cls, 0.2)


_BOX_F = [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
          [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]]


def _box_pts(lo, hi):
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    return np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])


class MeshBuilder:
    def __init__(self, model: RoadModel = None):
        self.m = model
        self.v, self.f, self.sth, self.n = [], [], [], 0

    def add(self, v, f, sth=None):
        v = np.asarray(v, dtype=np.float64).reshape(-1, 3)
        self.v.append(v)
        self.f.append(np.asarray(f).reshape(-1, 3) + self.n)
        self.sth.append(np.zeros((len(v), 3)) if sth is None else np.asarray(sth, float).reshape(-1, 3))
        self.n += len(v)

    def grid(self, s, t, h, closed=False, flip=False):
        """(ns, nt) 격자 (s, t, h) → 노면 좌표 메시. 각 행은 같은 s의 횡단 단면."""
        s = np.asarray(s, float)
        if s.ndim == 1:
            s = s[:, None]
        S, Tt, H = np.broadcast_arrays(s, np.asarray(t, float), np.asarray(h, float))
        P = self.m.point(S, Tt, H)
        ns, nt = P.shape[:2]
        idx = np.arange(ns * nt).reshape(ns, nt)
        cols = nt if closed else nt - 1
        j0, j1 = np.arange(cols), (np.arange(cols) + 1) % nt
        a, b, c, d = idx[:-1][:, j0], idx[:-1][:, j1], idx[1:][:, j1], idx[1:][:, j0]
        f = np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3), np.stack([a, c, d], -1).reshape(-1, 3)])
        if flip:
            f = f[:, ::-1]
        self.add(P.reshape(-1, 3), f, np.stack([S, Tt, H], -1).reshape(-1, 3))

    def sweep(self, s0, s1, profile, closed=False, flip=False, ds=MESH_DS):
        """횡단 프로파일 [(t, h), ...]를 s0→s1로 스윕."""
        n = max(int(np.ceil((s1 - s0) / ds)), 1)
        s = np.linspace(s0, s1, n + 1)
        prof = np.asarray(profile, float)
        self.grid(s, prof[None, :, 0], prof[None, :, 1], closed=closed, flip=flip)

    def box_at(self, s, t, lo, hi, reverse=False):
        """노면 포즈(s, t) 로컬 상자. lo/hi: (전방, 좌측, 위) 범위."""
        T = self.m.pose(s, t, reverse)
        p = _box_pts(lo, hi)
        w = p @ T[:3, :3].T + T[:3, 3]
        sth = np.c_[np.full(8, s), np.full(8, t), p[:, 2]]
        self.add(w, _BOX_F, sth)

    def local_box(self, lo, hi):
        self.add(_box_pts(lo, hi), _BOX_F)

    def build(self, name, cls, **kw):
        if not self.v:
            return None
        return Part(name, cls, np.concatenate(self.v), np.concatenate(self.f), sth=np.concatenate(self.sth), **kw)


def _open_intervals(a, b, holes):
    """[a, b]에서 holes 구간을 뺀 구간 목록."""
    out = [(a, b)]
    for h0, h1 in sorted(holes):
        nxt = []
        for x0, x1 in out:
            if h1 <= x0 or h0 >= x1:
                nxt.append((x0, x1))
            else:
                if h0 > x0:
                    nxt.append((x0, h0))
                if h1 < x1:
                    nxt.append((h1, x1))
        out = nxt
    return [(x0, x1) for x0, x1 in out if x1 - x0 > 0.05]


def tunnel_profile(m: RoadModel, side):
    """한 방향 터널 내공 단면 [(t, h)] : 바깥 벽 하단 → 아치 → 중앙 벽 하단."""
    t_in, t_out = side * m.params.barrier_half, side * (m.edge_t + 0.3)
    tc, half = (t_in + t_out) / 2, abs(t_in - t_out) / 2
    th = np.linspace(0, np.pi, 25)
    arch_t = tc + np.sign(t_out - t_in) * half * np.cos(th)          # 바깥 → 안쪽
    arch_h = TUNNEL_WALL_H + (TUNNEL_CROWN - TUNNEL_WALL_H) * np.sin(th)
    return np.vstack([[t_out, -0.02], np.c_[arch_t, arch_h], [t_in, -0.02]])


def _portal_outer(ring, t_lo, t_hi, h_top):
    """내공 단면 각 점을 중심에서 바깥 사각형으로 방사 투영."""
    c = np.array([(ring[0, 0] + ring[-1, 0]) / 2, TUNNEL_WALL_H * 0.5])
    out = []
    for q in ring:
        d = q - c
        best = np.inf
        for k, (lo, hi) in enumerate([(t_lo, t_hi), (-0.02, h_top)]):
            if abs(d[k]) < 1e-9:
                continue
            for bnd in (lo, hi):
                tt = (bnd - c[k]) / d[k]
                if tt > 0:
                    qq = c + tt * d
                    if t_lo - 1e-6 <= qq[0] <= t_hi + 1e-6 and -0.02 - 1e-6 <= qq[1] <= h_top + 1e-6:
                        best = min(best, tt)
        out.append(c + best * d)
    return np.array(out)


def _rail_segments(p, side, a, b):
    """바깥 방호시설 구간 [(시작, 끝, 'guardrail'|'concrete')] — mixed 는 200~800 m 구간마다 무작위 (맵 시드로 결정)"""
    kind = getattr(p, 'outer_rail', 'guardrail')
    if kind in ('guardrail', 'concrete'):
        return [(a, b, kind)]
    rng = np.random.default_rng(p.seed * 7 + (3 if side > 0 else 5))
    out, s0 = [], a
    k = 'concrete' if rng.random() < 0.5 else 'guardrail'
    while s0 < b:
        s1 = min(b, s0 + rng.uniform(200, 800))
        out.append((s0, s1, k))
        k = 'guardrail' if k == 'concrete' else 'concrete'
        s0 = s1
    return out


def build_static(m: RoadModel):
    p = m.params
    L = m.length
    parts = []
    tun = m.tunnels

    # 노면: 중앙분리대 아래 평탄 + 양쪽 횡단경사
    mb = MeshBuilder(m)
    pv = m.paved_t
    mbc = MeshBuilder(m)                      # 콘크리트 포장 구간
    for a, b, kind in _pavement_segments(m):
        mm = mbc if kind == 'concrete' else mb
        if m.rough is not None:               # 노면 굴곡: 촘촘한 격자 (0.5 m × 0.2 m)
            sg = np.r_[np.arange(a, b, 0.5), b]
            tg = np.r_[np.arange(-pv, pv, 0.2), pv]
            mm.grid(sg, tg[None, :], 0.0)
        else:
            mm.sweep(a, b, [(-pv, 0), (-p.barrier_half, 0), (p.barrier_half, 0), (pv, 0)])
    if mb.v:
        parts.append(mb.build('road', 'road'))
    if mbc.v:                                 # 밝은 회색, 라이다 밝기 1.6배
        parts.append(mbc.build('road_concrete', 'road', color=CONCRETE_COLOR, retro=RETRO['road'] * 1.6))
    parts += _road_patches(m)
    parts += _road_marks(m)

    # 차선 도색: 구간별 상태 (양호 / 희미함 / 끊김 / 희소). 결정적 난수
    parts += _paint(m)

    # 중앙분리대 (콘크리트 방호벽 0.81m). 터널 구간은 터널 벽으로 대체
    mb = MeshBuilder(m)
    bh = p.barrier_half
    prof = [(bh, 0.0), (0.18, 0.08), (0.12, 0.81), (-0.12, 0.81), (-0.18, 0.08), (-bh, 0.0)]
    for a, b in _open_intervals(0, L, tun):
        mb.sweep(a, b, prof, flip=True)
    parts.append(mb.build('barrier', 'barrier'))

    # 바깥 방호시설, 터널 구간 제외: W빔 가드레일(상자 근사 + 지주 4m 간격) 또는 콘크리트 방호벽(갓길 쪽 면이 가장자리)
    mb, mbc = MeshBuilder(m), MeshBuilder(m)
    for side in (-1, 1):
        tg = side * m.guardrail_t
        for a, b in _open_intervals(0, L, [(x0 - 5, x1 + 5) for x0, x1 in tun]):
            for a2, b2, kind in _rail_segments(p, side, a, b):
                if kind == 'concrete':
                    tc = tg + side * 0.25                         # 방호벽 중심 (도로 쪽 아랫면 ≈ 가장자리 + 0.05 m)
                    prof = [(tc + x, z) for x, z in ((0.3, 0.0), (0.18, 0.08), (0.12, 0.81), (-0.12, 0.81),
                                                      (-0.18, 0.08), (-0.3, 0.0))]      # 중앙분리대와 같은 단면·방향
                    mbc.sweep(a2, b2, prof, flip=True)
                else:
                    mb.sweep(a2, b2, [(tg - 0.05, 0.45), (tg + 0.05, 0.45), (tg + 0.05, 0.76), (tg - 0.05, 0.76)], closed=True)
                    for sp in np.arange(a2 + 1.0, b2, 4.0):
                        mb.box_at(sp, tg + side * 0.10, (-0.06, -0.06, 0.0), (0.06, 0.06, 0.70))
    parts.append(mb.build('guardrail', 'guardrail'))
    if mbc.v:
        parts.append(mbc.build('barrier', 'barrier'))
    g = _gutter(m)
    if g is not None:
        parts.append(g)
    parts += _studs(m) or []
    nw = _noise_walls(m)
    if nw is not None:
        parts.append(nw)

    # 조명주 (50m 간격, 터널 밖): Kenney 가로등 2 종 중 맵마다 하나 (높이 10 m, 기둥 0.2 m, 팔 ~1.9 m — 램프 위치는 street_lights 와 같음)
    #   배치(맵마다): 양쪽 길가(외팔) 또는 중앙분리대 위(양팔, 국내 고속도로에 흔함)
    mb = MeshBuilder(m)
    name = ('light-curved', 'light-square')[int(p.seed) % 2]
    top = 0.675 if name == 'light-curved' else 0.6
    ax = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]                       # glTF: 팔 = -z → 로컬 좌측(도로 쪽)
    if light_layout(m) == 'median':
        for sp in np.arange(25.0, L, 50.0):
            if m.in_tunnel(sp, margin=10) or _under_overpass(m, sp):
                continue
            o = _place_prop(m, name + '-double', sp, 0.0, ax, (4.0, 4.0, 10.0 / top), stretch=(1, 0.1, 0.55, 1.1, True))
            for v, f, sth in o['frame'] + o['panel'] + o['face'] + o['mark'] + o['lamp']:
                mb.add(v, f, sth)
    else:
        for side in (-1, 1):
            tp = side * (m.guardrail_t + 1.0)
            for sp in np.arange(25.0, L, 50.0):
                if m.in_tunnel(sp, margin=10) or _under_overpass(m, sp):
                    continue
                o = _place_prop(m, name, sp, tp, ax, (4.0, 4.0, 10.0 / top), reverse=side > 0, stretch=(1, 0.1, 0.55, 1.1))
                for v, f, sth in o['frame'] + o['panel'] + o['face'] + o['mark'] + o['lamp']:
                    mb.add(v, f, sth)
    parts.append(mb.build('poles', 'pole'))

    # 갠트리 + 표지판 (하행 쪽): Kenney City Kit Roads 문형 표지 (CC0, assets/props/kenney) 를 실제 폭·높이로
    parts += _gantries(m)
    parts += _overhead_arms(m)
    parts += _curve_signs(m)
    from . import overpass
    parts += overpass.build(m)                    # 육교 (상판·기둥·교대·성토 진입로)
    if str(getattr(p, 'facilities', 'on')) != 'off':
        from . import facilities                  # 국내 시설물: 시선유도표지·갈매기표지·기점거리표·비상전화
        parts += facilities.build(m)[0]

    # 터널 (방향별 단독 터널) + 갱문
    lining, portal = MeshBuilder(m), MeshBuilder(m)
    for s0, s1 in tun:
        for side in (-1, 1):
            ring = tunnel_profile(m, side)
            lining.sweep(s0, s1, ring, flip=(side > 0))
            t_out = ring[0, 0]
            t_lo, t_hi = sorted([t_out + side * 6.0, 0.0])
            outer = _portal_outer(ring, t_lo, t_hi, TUNNEL_COVER)
            for sg in (s0, s1):
                portal.grid(np.full((2, len(ring)), sg), np.stack([ring[:, 0], outer[:, 0]]),
                            np.stack([ring[:, 1], outer[:, 1]]))
    parts.append(lining.build('tunnel', 'tunnel'))
    parts.append(portal.build('portal', 'tunnel'))

    # 지형: 성토 사면 + 터널 구간 산지
    parts.extend(_terrain(m))
    # 예전 덤불 상자(_clutter)는 쓰지 않음 — 도로변 실사 풀·나무(roadside.py, roadside_clutter 밀도)로 대체
    return [q for q in parts if q is not None]


# ------------------------------------------------------------------ 외부 소품 (Kenney City Kit Roads, CC0)

_PROP_DIR = __import__('os').path.join(__import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__))),
                                       'assets', 'props', 'kenney')
_PROP_CACHE = {}
SIGNAL_COL = (0.06, 0.06, 0.07)          # 신호등·장치 몸체 (짙은 회색)


def _prop(name):
    """소품 glb → [(v (N,3) glTF 축, f, 면 색 (M,3) 0~1)] (캐시). debris-* 는 Car Kit 폴더 (팔레트가 다름)"""
    if name not in _PROP_CACHE:
        import cv2
        from . import glb_load
        os_ = __import__('os')
        d = os_.path.join(os_.path.dirname(_PROP_DIR), 'kenney_car') if name.startswith('debris-') else _PROP_DIR
        g = glb_load.load(os_.path.join(d, name + '.glb'))
        tex = cv2.imread(os_.path.join(d, 'Textures', 'colormap.png'))[..., ::-1] / 255.0
        th, tw = tex.shape[:2]
        out = []
        for p in g['prims']:
            c = p['uv'][p['f']].mean(1)
            col = tex[np.clip((c[:, 1] * th).astype(int), 0, th - 1), np.clip((c[:, 0] * tw).astype(int), 0, tw - 1)]
            out.append((p['v'], p['f'], col))
        _PROP_CACHE[name] = out
    return _PROP_CACHE[name]


def _place_prop(m, name, s, t, axes, scale, offset=(0, 0, 0), reverse=False, stretch=None):
    """소품을 노면 포즈 (s, t) 에. axes: glTF (x, y, z) → 로컬 (전방, 좌측, 위) 3x3, scale: 로컬 축별 배율.
    → {'frame', 'panel', 'face', 'mark', 'lamp': [(v, f, sth)]}  (면 색으로 나눔: 녹색 = 표지판 면, 흰색 = 표지 글씨,
       짙은 회색 = 판 뒷면·몸체, 주황 = 등, 나머지(연보라) = 기둥·틀). 팔레트 칸 안 그라데이션 때문에 밝기 하나로 가르면 한 판이 갈림"""
    T = m.pose(s, t, reverse)
    out = {'frame': [], 'panel': [], 'face': [], 'mark': [], 'lamp': []}
    for v, f, col in _prop(name):
        lv = (np.asarray(axes, float) @ v.T).T * np.asarray(scale, float) + np.asarray(offset, float)
        if stretch is not None:                 # (축, 시작, 끝, 늘릴 길이[, 대칭]): 시작~끝 구간만 늘리고 끝 바깥(매달린 장치)은 그대로 밀어냄
            a_, x0, x1, add = stretch[:4]
            sym = len(stretch) > 4 and stretch[4]   # 대칭: 양쪽 팔 (|u| 기준)
            u = np.abs(lv[:, a_]) if sym else lv[:, a_]
            un = np.where(u <= x0, u, np.where(u >= x1, u + add, x0 + (u - x0) * (1 + add / (x1 - x0))))
            lv[:, a_] = np.sign(lv[:, a_]) * un if sym else un
        w = lv @ T[:3, :3].T + T[:3, 3]
        lum = col.mean(1)
        sat = col.max(1) - col.min(1)
        kind = np.full(len(f), 'frame', object)
        kind[lum < 0.47] = 'panel'
        kind[(col[:, 1] - col[:, 0] > 0.15) & (col[:, 1] > col[:, 2])] = 'face'
        kind[(lum > 0.88) & (sat < 0.12)] = 'mark'
        kind[(col[:, 0] > 0.8) & (col[:, 2] < 0.5)] = 'lamp'
        for k in out:
            sel = kind == k
            if sel.any():
                used, inv = np.unique(f[sel].ravel(), return_inverse=True)
                out[k].append((w[used], inv.reshape(-1, 3), np.c_[np.full(len(used), s), np.full(len(used), t), lv[used, 2]]))
    return out


def _gantries(m: RoadModel):
    """문형 표지 갠트리 (하행 쪽, m.gantries 위치): 기둥 = 바깥 가드레일 밖 0.6 m 와 중앙 0.8 m, 높이 7.2 m.
    표지판은 한국 고속도로 녹색 (라벨 sign), 기둥·가로보는 pole. 3 종 중 s 로 고름."""
    pole, sign, mark = MeshBuilder(m), MeshBuilder(m), MeshBuilder(m)
    # glTF: 폭 = z (기둥 ±0.47), 높이 = y (0.71~0.82), 표지 면 법선 = -x → 로컬: 전방 = x, 좌측 = -z, 위 = y
    #   → 면이 -s 쪽(하행 차가 오는 쪽)을 봄. (예전엔 반대로 놓여 다가오는 차에 뒷면이 보였음)
    ax = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
    names = ('sign-highway', 'sign-highway-wide', 'sign-highway-detailed')
    for g in m.gantries:
        tr, tl = -(m.guardrail_t + 0.6), -0.8
        span = abs(tl - tr)
        name = names[int(g) % 3]
        hmax = 0.82 if name.endswith('detailed') else 0.71
        sc = (3.0, span / 0.94, 7.2 / hmax)                            # 앞뒤 두께는 얇게 (판 ~0.3 m)
        o = _place_prop(m, name, g, (tr + tl) / 2, ax, sc)
        for v, f, sth in o['frame']:
            pole.add(v, f, sth)
        for v, f, sth in o['panel'] + o['face'] + o['lamp']:
            sign.add(v, f, sth)
        for v, f, sth in o['mark']:
            mark.add(v, f, sth)
    return [pole.build('gantry', 'pole'), sign.build('sign', 'sign'), mark.build('sign_mark', 'sign', color=(0.92, 0.92, 0.92))]


CURVE_SIGN_R = 1000.0        # 이보다 급한 굽은 길 앞에 경고 표지 [m]


def _curve_signs(m: RoadModel):
    """굽은 길 주의 표지 (노란 경고 표지판, Kenney road-sign-warning): 반지름 CURVE_SIGN_R 미만이 50 m 넘게 이어지는 굽은 길
    시작 120 m 앞, 방향마다 바깥 갓길 가드레일 밖 0.8 m. 판 0.9 m, 높이 약 2.6 m. 판은 라벨 sign, 기둥은 pole.
    방향: t<0 쪽 차로는 +s 로 진행 (갠트리와 같은 방향 규약), t>0 쪽은 -s."""
    pole, sign = MeshBuilder(m), MeshBuilder(m)
    k = np.abs(np.asarray(m.kappa, float))
    ss = np.asarray(m.s, float)[:len(k)]
    curv = k > 1.0 / CURVE_SIGN_R
    segs, i = [], 0
    while i < len(curv):
        if curv[i]:
            j = i
            while j + 1 < len(curv) and curv[j + 1]:
                j += 1
            if ss[j] - ss[i] > 50.0:
                segs.append((ss[i], ss[j]))
            i = j + 1
        else:
            i += 1
    # glTF: 판 앞면 법선 = -x, 폭 = z (±0.074), 높이 = y (0.5) → 로컬 전방 = x: 면이 -s 쪽을 봄 (t<0 쪽, +s 로 오는 차),
    #   t>0 쪽은 reverse 로 +s 쪽을 봄 (-s 로 오는 차)
    ax = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
    sc = (4.0, 0.9 / 0.148, 2.6 / 0.5)
    for a, b in segs:
        for side, s in ((-1, a - 120.0), (1, b + 120.0)):
            if not (10.0 < s < m.length - 10.0) or m.in_tunnel(s, margin=30) or any(abs(s - g) < 40 for g in m.gantries) \
                    or _under_overpass(m, s, 10.0):
                continue
            o = _place_prop(m, 'road-sign-warning', s, side * (m.guardrail_t + 0.8), ax, sc, reverse=side > 0)
            for v, f, sth in o['frame'] + o['panel'] + o['mark']:
                pole.add(v, f, sth)
            for v, f, sth in o['lamp'] + o['face']:
                sign.add(v, f, sth)
    return [pole.build('curve_sign_pole', 'pole'), sign.build('curve_sign', 'sign', color=(0.95, 0.76, 0.08))]


def _overhead_arms(m: RoadModel):
    """길가 기둥 + 차로 위로 뻗은 팔 + 매달린 장치 (신호등 모델: 전광판·단속카메라 같은 도로 위 구조물 자리).
    양쪽, 0.8~2 km 마다, 높이 6.5 m, 팔 ~7 m (기둥에서 차로 쪽으로, 바깥 차로 위까지). 장치는 다가오는 차를 봄. 라벨 pole (짙은 몸체)."""
    p = m.params
    rng = np.random.default_rng(int(p.seed) * 13 + 5)
    pole, dev = MeshBuilder(m), MeshBuilder(m)
    # glTF: 팔 = -z, 높이 = y (0.51), 등 = -x 쪽 → 로컬: 전방 = x, 좌측 = -z, 위 = y
    ax = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
    k = 6.5 / 0.51
    for side in (-1, 1):
        s = float(rng.uniform(200, 900))
        while s < m.length - 50:
            if not m.in_tunnel(s, margin=40) and all(abs(s - g) > 60 for g in m.gantries) and not _under_overpass(m, s, 10.0):
                o = _place_prop(m, 'traffic-light-hanging', s, side * (m.guardrail_t + 1.0), ax, (k, k, k), reverse=side > 0,
                                stretch=(1, 0.6, 2.3, 3.8))
                for v, f, sth in o['frame']:
                    pole.add(v, f, sth)
                for v, f, sth in o['panel'] + o['face'] + o['mark'] + o['lamp']:
                    dev.add(v, f, sth)
            s += float(rng.uniform(800, 2000))
    return [pole.build('overhead_arm', 'pole'), dev.build('overhead_dev', 'pole', color=SIGNAL_COL)]


def _paint(m: RoadModel):
    """차선 도색 메시. 상태가 나쁜 구간은 끊김/희소 처리하고, 밝기가 다른 구간은 반사율·색 대비를 바꾼 별도 파트.
    밝기 배율 g: 1 = 기본, < 1 바램(노면 쪽으로), > 1 새 도색(더 밝음). 라이다 세기·raydrop·카메라 색 모두 g 를 따름."""
    p = m.params
    L = m.length
    hw = p.line_width / 2
    rng = np.random.default_rng(p.seed * 7 + 99)
    asphalt = np.array(COLOR['road'])
    builders = {}                              # (cls, 밝기 배율 g) → MeshBuilder
    var = float(getattr(p, 'paint_var', 0.0))
    pg = float(getattr(p, 'paint_gain', 1.0))         # 시험용 전체 도색 밝기 배율
    pds = 0.5 if m.rough is not None else 2.5       # 노면 굴곡이 있으면 도색도 촘촘히 (노면 아래로 묻히지 않게)
    vrng = np.random.default_rng(p.seed * 7 + 131)  # 밝기 편차 전용 (기존 마모 난수 순서는 그대로)

    def line_gain_fn():
        """선 하나의 밝기 배율 g(s) = 바탕 × 느린 흐려짐 (파장 30~200 m 두 개).
        바탕: 0.6·var 확률로 거의 지워진 선 U(0.03, 0.35), 나머지는 exp(N(0.5·var, 0.6·var)) (보통 ~ 새 도색).
        var = 1 ≈ 실기 bag 4개 (정렬 좋은 bag: 한 장면 안 밝은 선 / 어두운 선 중앙값 8~10배, 선별 밝기 7 ~ 50~79)"""
        if var <= 0:
            return None
        if vrng.random() < 0.6 * var:
            base = vrng.uniform(0.03, 0.35)
        else:
            base = float(np.exp(vrng.normal(0.5 * var, 0.6 * var)))
        waves = [(vrng.uniform(0, 0.25 * var), vrng.uniform(30.0, 200.0), vrng.uniform(0, 2 * np.pi)) for _ in range(2)]
        return lambda x: float(np.clip(base * (1 - sum(a * (0.5 + 0.5 * np.sin(2 * np.pi * x / lam + ph))
                                                       for a, lam, ph in waves)), 0.03, 3.3))

    paves = _pavement_segments(m)                      # 바랜 도색은 그 자리 포장 색 쪽으로 (콘크리트 위에서 아스팔트색 줄이 되던 것)
    cur = {'pave': paves[0][2]}

    def pave_at(x):
        for a, b, k in paves:
            if a <= x < b:
                return k
        return paves[-1][2]

    def mb_for(cls, g):
        key = (cls, round(g, 1) if g <= 1 else round(g * 4) / 4, cur['pave'])
        if key not in builders:
            builders[key] = MeshBuilder(m)
        return builders[key]

    for side in (-1, 1):
        for ln in m.lines():
            if ln.kind == 'road_border':
                continue
            cls = 'lane_yellow' if ln.kind == 'yellow_solid' else 'lane_white'
            if ln.kind == 'white_dashed':
                dashes, a = [], 0.0
                while a < L:
                    dashes.append((a, min(a + p.dash_len, L)))
                    a += p.dash_len + p.dash_gap
            else:
                dashes = [(0.0, L)]
            segs = sorted((a, b, k, st) for sd, key, a, b, k, st in m.wear if sd == side and key == ln.key)
            t = side * ln.offset
            lf = line_gain_fn()

            def cond_at(x):
                for a, b, k, st in segs:
                    if a <= x < b:
                        return k, st
                return 'good', 0.0

            # 상태 경계에서 도색 조각을 나눈다
            cuts = sorted({0.0, L} | {a for a, _, _, _ in segs} | {b for _, b, _, _ in segs})
            for d0, d1 in dashes:
                inner = [c for c in cuts if d0 < c < d1]
                bounds = [d0] + inner + [d1]
                for x0, x1 in zip(bounds[:-1], bounds[1:]):
                    k, st = cond_at((x0 + x1) / 2)
                    pieces = [(x0, x1)]
                    fade = 0.0
                    if k == 'faded':
                        fade = 0.4 + 0.5 * st
                    elif k == 'broken':                        # 벗겨진 자리: 0.3~3m 구멍이 st 비율만큼
                        out, x = [], x0
                        while x < x1:
                            seg = float(rng.uniform(0.3, 3.0))
                            if rng.random() > 0.65 * st:
                                out.append((x, min(x + seg, x1)))
                            x += seg
                        pieces = out
                    elif k == 'sparse':
                        if ln.kind == 'white_dashed':           # 점선: 일부 도막만 남음
                            pieces = [(x0, x1)] if rng.random() > 0.5 + 0.4 * st else []
                        else:                                   # 실선: 짧은 토막만
                            out, x = [], x0
                            while x < x1:
                                out.append((x, min(x + 1.0, x1)))
                                x += 4.0 + 6.0 * st
                            pieces = out
                    for a, b in pieces:
                        if b - a <= 0.05:
                            continue
                        cur['pave'] = pave_at(0.5 * (a + b))
                        if lf is None:
                            mb_for(cls, max((1 - fade) * pg, 0.03)).sweep(a, b, [(t - hw, PAINT_Z), (t + hw, PAINT_Z)], ds=pds)
                            continue
                        n = max(1, int(np.ceil((b - a) / 5.0)))             # 5 m 토막마다 선 밝기 편차를 겹침
                        edges = np.linspace(a, b, n + 1)
                        for c0, c1 in zip(edges[:-1], edges[1:]):
                            g = (1 - fade) * lf((c0 + c1) / 2) * pg
                            mb_for(cls, max(g, 0.03)).sweep(c0, c1, [(t - hw, PAINT_Z), (t + hw, PAINT_Z)], ds=pds)
    out = []
    for (cls, g, pave), mb in sorted(builders.items()):
        base = np.array(COLOR[cls])
        under = np.array(CONCRETE_COLOR) if pave == 'concrete' else asphalt
        col = tuple(np.clip(under + (base - under) * g, 0, 1))              # 밝은 새 도색은 더 하얗게 (상한 1), 바래면 바탕 포장 색으로
        retro = min(1.6, RETRO['road'] + (RETRO[cls] - RETRO['road']) * g)     # 새 도색 상한 약 3.3배
        name = cls if g == 1 else f'{cls}_faded{int(round(g * 100))}'       # '_faded' = Godot 라벨에서 차선으로 묶는 표시
        part = mb.build(name, cls, color=col, retro=retro)
        if part is not None:
            out.append(part)
    return out


def _mountain(m: RoadModel, s):
    """터널 위/주변 산 높이 (노면 기준)."""
    s = np.asarray(s, float)
    H = np.zeros_like(s)
    for a, b in m.tunnels:
        ramp = 120.0
        k = np.minimum(np.clip((s - (a - ramp)) / ramp, 0, 1), np.clip(((b + ramp) - s) / ramp, 0, 1))
        H = np.maximum(H, TUNNEL_COVER * k * k * (3 - 2 * k))
    return H


def _gutter(m: RoadModel):
    """측구: 방호시설 앞 노면 위 콘크리트 띠 (L형 측구, 방호벽 쪽으로 살짝 올라감) + 가드레일 구간 연석.
    실기 라이다에서 노면 높이의 밝은 띠(아스팔트 5~8 → 11~17)로 찍혀 차선과 헷갈리는 것을 재현.
    라벨은 콘크리트 구조물이라 'barrier' (밝기 모델도 방호벽과 같음)."""
    p, L, tun = m.params, m.length, m.tunnels
    wo = min(float(getattr(p, 'gutter_w', 0.0)), p.outer_shoulder + 0.25 - 0.3)       # 바깥 차선(실선)과 겹치지 않게
    wm = min(float(getattr(p, 'gutter_med_w', 0.0)), p.inner_shoulder - 0.25)
    ch = float(getattr(p, 'curb_h', 0.0))
    if wo <= 0.05 and wm <= 0.05:
        return None
    mb = MeshBuilder(m)
    open_iv = _open_intervals(0, L, [(x0 - 5, x1 + 5) for x0, x1 in tun])
    for side in (-1, 1):
        if wo > 0.05:
            t1 = m.edge_t + 0.25                                   # 콘크리트 방호벽 아랫면 = 가드레일 지주 앞
            for a, b in open_iv:
                for a2, b2, kind in _rail_segments(p, side, a, b):
                    prof = [(side * (t1 - wo), 0.004), (side * (t1 - 0.3 * wo), 0.006), (side * t1, 0.03)]
                    if kind != 'concrete' and ch > 0.02:               # 가드레일 구간: 측구 바깥 연석
                        prof += [(side * t1, ch), (side * (t1 + 0.15), ch), (side * (t1 + 0.15), 0.0)]
                    mb.sweep(a2, b2, prof, flip=side < 0)     # 노면과 같은 방향 (t 증가 = 위쪽 면)
        if wm > 0.05:
            t0 = p.barrier_half
            for a, b in _open_intervals(0, L, tun):
                mb.sweep(a, b, [(side * (t0 + wm), 0.004), (side * (t0 + 0.3 * wm), 0.006), (side * t0, 0.03)],
                         flip=side > 0)
    return mb.build('gutter', 'barrier')


CONCRETE_COLOR = (0.50, 0.495, 0.47)


def _pavement_segments(m: RoadModel):
    """[(s0, s1, 'asphalt'|'concrete')] — mixed 는 300~1500 m 구간마다 바뀜 (맵 시드로 결정)"""
    kind = getattr(m.params, 'pavement', 'asphalt')
    if kind in ('asphalt', 'concrete'):
        return [(0.0, m.length, kind)]
    r = np.random.default_rng(m.params.seed * 19 + 1)
    out, s, k = [], 0.0, 'concrete' if r.random() < 0.5 else 'asphalt'
    while s < m.length:
        e = min(m.length, s + float(r.uniform(300, 1500)))
        out.append((s, e, k))
        k = 'asphalt' if k == 'concrete' else 'concrete'
        s = e
    return out


def _road_marks(m: RoadModel):
    """노면 위 가는 선들 (카메라에서 차선과 헷갈리는 요소, 라벨은 노면):
    - 콘크리트 가로 이음매 (5~6 m 마다, 어두운 2 cm 선)
    - 균열·실링 (세로·가로·구불구불, 어두운 1.5~4 cm 선)
    - 포장 이음매 (차선 옆 세로 경계: 어둡거나 밝은 3~8 cm 띠)"""
    p = m.params
    r = np.random.default_rng(p.seed * 23 + 9)
    pv = m.paved_t
    dark, light = MeshBuilder(m), MeshBuilder(m)
    Z = 0.0012
    for a, b, kind in _pavement_segments(m):
        if kind != 'concrete':
            continue
        gap = float(r.uniform(5.0, 6.0))
        for s in np.arange(a + gap / 2, b, gap):
            for side in (-1, 1):
                t0, t1 = side * (p.barrier_half + 0.2), side * (m.edge_t - 0.1)
                dark.grid(np.array([s, s + 0.02]), np.linspace(min(t0, t1), max(t0, t1), 40)[None, :], Z)   # 노면 격자만큼 촘촘히 (굴곡 아래로 묻히지 않게)
    dens = float(getattr(p, 'cracks', 0.0))
    if dens > 0:
        n = int(r.poisson(dens * 6.0 * m.length / 100.0))
        for _ in range(n):
            s0 = float(r.uniform(0, m.length - 5))
            side = r.choice([-1, 1])
            w = float(r.uniform(0.015, 0.04))
            typ = r.choice(['long', 'trans', 'wiggle'], p=[0.45, 0.25, 0.3])
            if typ == 'trans':                          # 가로: 차로 하나 정도
                tc = side * float(r.uniform(p.barrier_half + 0.5, m.edge_t - 0.5))
                L = float(r.uniform(1.0, p.lane_width))
                ts = np.linspace(tc - L / 2, tc + L / 2, 16)
                ss = s0 + np.cumsum(r.normal(0, 0.02, 16))
                for i in range(15):
                    dark.grid(np.array([ss[i], ss[i] + w]), np.array([[min(ts[i], ts[i + 1]), max(ts[i], ts[i + 1])]]), Z)
            else:
                L = float(r.uniform(3.0, 40.0))
                k = max(2, int(L / 0.5))
                ss = s0 + np.linspace(0, L, k)
                t = side * float(r.uniform(p.barrier_half + 0.3, m.edge_t - 0.3))
                amp = 0.02 if typ == 'long' else 0.15
                ts = t + np.cumsum(r.normal(0, amp, k))
                ts = np.clip(ts, -pv + 0.2, pv - 0.2)
                for i in range(k - 1):
                    tt = 0.5 * (ts[i] + ts[i + 1])
                    dark.grid(np.array([ss[i], ss[i + 1]]), np.array([[tt - w / 2, tt + w / 2]]), Z)
    sp = float(getattr(p, 'seams', 0.0))
    if sp > 0:
        for side in (-1, 1):
            for ln in m.lines():
                if ln.kind == 'road_border' or r.random() > sp:
                    continue
                off = float(r.uniform(0.1, 0.4)) * r.choice([-1, 1])
                w = float(r.uniform(0.03, 0.08))
                mbx = dark if r.random() < 0.6 else light
                s = float(r.uniform(0, 200))
                while s < m.length:
                    L = float(r.uniform(50, 400))
                    tt = side * (ln.offset + off)
                    mbx.sweep(s, min(s + L, m.length), [(tt - w / 2, Z), (tt + w / 2, Z)], ds=0.5)
                    s += L + float(r.uniform(20, 300))
    out = []
    if dark.v:
        out.append(dark.build('road_mark_dark', 'road', color=(0.10, 0.10, 0.10), retro=RETRO['road'] * 0.7))
    if light.v:
        out.append(light.build('road_mark_light', 'road', color=(0.36, 0.355, 0.34), retro=RETRO['road'] * 1.2))
    return out


def _road_patches(m: RoadModel):
    """보수 패치: 노면 위 얇은 덧씌움 (높이는 노면 굴곡 격자에 이미 들어감). 밝기·색 배율별 파트 (라벨은 노면)"""
    if not m.patches:
        return []
    groups = {}
    for s0, s1, t0, t1, dh, gain, col in m.patches:
        key = (round(gain, 1), round(col, 1))
        mb = groups.setdefault(key, MeshBuilder(m))
        sg = np.r_[np.arange(s0, s1, 0.5), s1]
        mb.grid(sg, np.linspace(t0, t1, max(2, int((t1 - t0) / 0.2) + 1))[None, :], 0.0015)
    out = []
    for (gain, col), mb in sorted(groups.items()):
        c = tuple(float(np.clip(x * col, 0, 1)) for x in COLOR['road'])
        out.append(mb.build(f'road_patch_{int(gain * 10)}_{int(col * 10)}', 'road', color=c, retro=RETRO['road'] * gain))
    return out


def _studs(m: RoadModel):
    """도로표지병: 선 위 작은 재귀반사 돌기 (0.1 × 0.12 × 0.02 m). 라벨 sign → 라이다 밝기 60~150 (실기 노면 최상위 밝기 점)"""
    p = m.params
    dens = float(getattr(p, 'studs', 0.0))
    if dens <= 0:
        return None
    rng = np.random.default_rng(p.seed * 13 + 5)
    out = {}
    for side in (-1, 1):
        for ln in m.lines():
            if ln.kind == 'road_border' or rng.random() > dens:
                continue
            col = (0.95, 0.78, 0.15) if ln.kind == 'yellow_solid' else (0.92, 0.92, 0.90)
            mb = out.setdefault(col, MeshBuilder(m))
            gap = float(rng.uniform(4.0, 20.0))
            for s in np.arange(rng.uniform(0, gap), m.length, gap):
                if m.in_tunnel(s, margin=-5) and rng.random() < 0.5:
                    continue
                mb.box_at(float(s), side * ln.offset, (-0.05, -0.06, 0.0), (0.05, 0.06, 0.02))
    return [mb.build('stud', 'sign', color=c, retro=0.9) for c, mb in out.items()] or None


def _noise_walls(m: RoadModel):
    """방음벽: 바깥쪽 구간 (100~600 m), 높이 3~7 m, 가드레일·방호벽 1.2 m 뒤. 라벨 barrier"""
    p = m.params
    frac = float(getattr(p, 'noise_wall', 0.0))
    if frac <= 0:
        return None
    rng = np.random.default_rng(p.seed * 17 + 3)
    mb = MeshBuilder(m)
    for side in (-1, 1):
        s = float(rng.uniform(0, 300))
        while s < m.length:
            L = float(rng.uniform(100, 600))
            if rng.random() < frac:
                h = float(rng.uniform(3.0, 7.0))
                tw = side * (m.guardrail_t + 1.2)
                for a, b in _open_intervals(s, min(s + L, m.length), [(x0 - 10, x1 + 10) for x0, x1 in m.tunnels]):
                    mb.sweep(a, b, [(tw - 0.08, 0.0), (tw + 0.08, 0.0), (tw + 0.08, h), (tw - 0.08, h)], closed=True)
            s += L
    return mb.build('noise_wall', 'barrier') if mb.v else None


def _side_ground(m: RoadModel, s, side, d):
    """포장 끝에서 바깥으로 d [m] 지점의 지면 높이 (포장 끝 노면 기준).
    성토 1:2 사면(기본 1.5 m 아래, 골짜기면 더 깊게) 과 절토 사면(터널 산·언덕, 1:1.5) 중 높은 쪽"""
    s = np.asarray(s, float)
    d = np.asarray(d, float)
    hill = _mountain(m, s)
    fill = np.full(np.shape(s), 1.5)
    if m.relief is not None:
        r = np.interp(s, m.s, m.relief[:, 0 if side < 0 else 1])
        hill = np.maximum(hill, np.maximum(r, 0.0))
        fill = fill + np.maximum(-r, 0.0)
    if np.ndim(d) > np.ndim(s):
        hill, fill = hill[..., None], fill[..., None]
    base = -np.minimum(0.5 * d, fill)
    cut = np.clip(d / np.maximum(1.5 * hill, 1e-3), 0, 1)
    return np.maximum(base, hill * cut)


def _clutter(m: RoadModel):
    """도로 밖 수풀·덤불 (지형 클래스 상자): 포장 끝 바깥 0.3~9 m, 성토 사면 높이를 따라. 밀도 = roadside_clutter"""
    p = m.params
    dens = float(getattr(p, 'roadside_clutter', 0.0))
    if dens <= 0:
        return None
    rng = np.random.default_rng(p.seed * 11 + 7)
    pv = m.paved_t
    mb = MeshBuilder(m)
    for side in (-1, 1):
        s = 2.0
        while s < m.length - 2.0:
            s += float(rng.exponential(6.0 / dens))
            if m.in_tunnel(s, margin=5) or s >= m.length - 2.0:
                continue
            for _ in range(int(rng.integers(1, 4))):                  # 덤불 무리 (포장 끝 가까이 많이)
                d = 0.3 + float(rng.exponential(1.8))
                if d > 9.0:
                    continue
                # 지형 모델(_terrain)과 같은 높이: 성토 1:2 사면(최대 1.5 m 아래)과 절토 사면 중 높은 쪽, 포장 끝 높이 기준
                ground = float(_side_ground(m, s, side, d))
                ground += float(m.surface_z(s, side * pv) - m.surface_z(s, side * (pv + d)))
                h = float(rng.choice([rng.uniform(0.1, 0.4), rng.uniform(0.4, 1.6)], p=[0.6, 0.4]))
                L, W = float(rng.uniform(0.3, 2.5)), float(rng.uniform(0.3, 1.5))
                mb.box_at(s + rng.uniform(-1.5, 1.5), side * (pv + d), (-L / 2, -W / 2, ground - 0.05), (L / 2, W / 2, ground + h))
    return mb.build('terrain', 'terrain')


def _terrain(m: RoadModel):
    pv = m.paved_t
    ts = np.array([pv, pv + 1, pv + 2, pv + 4, pv + 7, pv + 11, pv + 16, pv + 24, pv + 35, pv + 50, TERRAIN_W])
    s = np.arange(0, m.length, 5.0)
    s = np.r_[s, m.length]
    mb = MeshBuilder(m)
    for side in (-1, 1):
        t = side * ts[None, :]
        d = np.broadcast_to(ts[None, :] - pv, (len(s), len(ts)))
        h = _side_ground(m, s, side, d)                        # 성토 사면 / 절토 사면 (터널 산·언덕)
        # h는 '포장 끝 노면 높이' 기준 → point()가 쓰는 해당 t의 노면 높이 기준으로 환산
        h = h + m.surface_z(s[:, None], side * pv) - m.surface_z(s[:, None], t)
        mb.grid(s, t, h, flip=(side > 0))
    # 터널 구간 노면 위를 덮는 산 (따로: 화면에서 Terrain3D 를 쓸 때도 이 덮개는 그대로 보임)
    cover = MeshBuilder(m)
    for a, b in m.tunnels:
        st = np.r_[np.arange(a, b, 5.0), b]
        tt = np.linspace(-pv, pv, 9)[None, :]
        h = _mountain(m, st)[:, None] + m.surface_z(st[:, None], 0.0) - m.surface_z(st[:, None], tt)
        cover.grid(st, tt, h)
    return [mb.build('terrain', 'terrain'), cover.build('terrain_cover', 'terrain')]


# ---------------------------------------------------------------- 차량 메시

def vehicle_mesh(kind, length, width, height, model='', variant=0):
    """차량 로컬 좌표(원점: 바닥 중심, x 전방) 메시. model 이 있으면 차종별 절차 메시 (vehicles)."""
    if model:
        from . import vehicles
        return vehicles.mesh(model, variant)
    if kind in _PROP_GLB:                      # 사고 현장 소품 (라바콘·이동식 방호벽·경고등): Kenney 메시를 실치수로
        return _prop_mesh(kind, length, width, height)
    mb = MeshBuilder()
    if kind == 'pedestrian':
        from . import humans
        if humans.available():                 # 사람 모델 (Quaternius CC0, 서 있는 자세): variant 0 작업자 / 1 일반
            return humans.mesh(variant, height)
    if kind == 'pedestrian':                   # (모델 없을 때) 사람: 다리 2 · 몸통 · 팔 2 · 머리 (x 전방, length = 몸 두께, width = 어깨 폭)
        h, d, w = height, length, width
        leg = 0.47 * h
        for y0, y1 in ((0.06, 0.30), (-0.30, -0.06)):                       # 다리
            mb.local_box([-d / 2 * 0.7, y0 * w, 0.0], [d / 2 * 0.7, y1 * w, leg])
        for y0, y1 in ((0.38, 0.5), (-0.5, -0.38)):                          # 팔
            mb.local_box([-d / 2 * 0.5, y0 * w, leg + 0.08], [d / 2 * 0.5, y1 * w, 0.82 * h])
        mb.local_box([-d / 2, -w * 0.36, leg], [d / 2, w * 0.36, 0.84 * h])
        mb.local_box([-0.11, -0.09, 0.85 * h], [0.11, 0.09, h])
        return np.concatenate(mb.v).astype(np.float32), np.concatenate(mb.f).astype(np.int32)
    if kind == 'car':
        mb.local_box([-length / 2, -width / 2, 0.25], [length / 2, width / 2, 0.85])
        mb.local_box([-length / 2 + 0.9, -width / 2 + 0.1, 0.85], [length / 2 - 1.3, width / 2 - 0.1, height])
        for sx in (-1, 1):
            for sy in (-1, 1):
                cx, cy = sx * (length / 2 - 0.8), sy * (width / 2 - 0.15)
                mb.local_box([cx - 0.33, cy - 0.12, 0.0], [cx + 0.33, cy + 0.12, 0.66])
    else:
        mb.local_box([length / 2 - 2.2, -width / 2, 0.4], [length / 2, width / 2, 2.9])
        mb.local_box([-length / 2, -width / 2, 0.9], [length / 2 - 2.4, width / 2, height])
        for sx in (-0.38, -0.25, 0.38):
            for sy in (-1, 1):
                cx, cy = sx * length, sy * (width / 2 - 0.2)
                mb.local_box([cx - 0.5, cy - 0.2, 0.0], [cx + 0.5, cy + 0.2, 1.0])
    return np.concatenate(mb.v).astype(np.float32), np.concatenate(mb.f).astype(np.int32)


_PROP_GLB = {'cone': 'construction-cone', 'barrier_prop': 'construction-barrier', 'warn_light': 'construction-light',
             'debris_bumper': 'debris-bumper', 'debris_door': 'debris-door', 'debris_tire': 'debris-tire',
             'debris_spoiler': 'debris-spoiler-a', 'debris_plate': 'debris-plate-a'}       # 파편: Kenney Car Kit (CC0)


def _prop_mesh(kind, length, width, height):
    """소품 glb → 로컬 (원점 바닥 중심, x 전방(긴 쪽), y 왼쪽, z 위), 바운딩 박스를 (length, width, height) 에 맞춤"""
    ax = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)      # glTF (x, y 위, z) → (x, -z, y)
    vs, fs, n = [], [], 0
    for v, f, _c in _prop(_PROP_GLB[kind]):
        vs.append(v @ ax.T)
        fs.append(f + n)
        n += len(v)
    V = np.concatenate(vs)
    lo, hi = V.min(0), V.max(0)
    if kind == 'barrier_prop':                                      # glTF 에서 긴 쪽이 z → 로컬 y. 전방(x) 으로 돌림
        V = V[:, [1, 0, 2]] * [1, -1, 1]
        lo, hi = V.min(0), V.max(0)
    elif kind.startswith('debris_'):                                # 파편: 땅에 눕힘 (가장 긴 축 = x, 가장 얇은 축 = z)
        o = np.argsort(-(hi - lo))
        R = np.zeros((3, 3))
        R[np.arange(3), o] = 1.0
        if np.linalg.det(R) < 0:
            R[1] *= -1
        V = V @ R.T
        lo, hi = V.min(0), V.max(0)
    ctr = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
    V = (V - ctr) * (np.array([length, width, height]) / np.maximum(hi - lo, 1e-6))
    return V.astype(np.float32), np.concatenate(fs).astype(np.int32)


def vehicle_lamps(kind, length, width, height, model='', variant=0):
    """전조등(흰색)·후미등(빨강) 상자 메시 → [(v, f, color)]. 렌더링 전용 (야간/악천후 발광)."""
    if model:
        from . import vehicles
        return vehicles.lamps(model, variant)
    out = []
    if kind == 'pedestrian' or kind in _PROP_GLB:
        return out
    zl, zh = (0.55, 0.75) if kind == 'car' else (0.6, 0.85)
    for sy in (-1, 1):
        y0 = sy * (width / 2 - 0.35)
        for x, col in [(length / 2 + 0.01, (1.0, 0.97, 0.85)), (-length / 2 - 0.06, (1.0, 0.08, 0.05))]:
            mb = MeshBuilder()
            mb.local_box([x - 0.05 if x > 0 else x, y0 - 0.18, zl], [x if x > 0 else x + 0.05, y0 + 0.18, zh])
            out.append((np.concatenate(mb.v).astype(np.float32), np.concatenate(mb.f).astype(np.int32), col))
    return out


def _under_overpass(m: RoadModel, s, margin=3.0):
    from . import overpass
    return overpass.near(m, s, margin)


def light_layout(m: RoadModel):
    """조명주 배치: 'side'(양쪽 길가 외팔) | 'median'(중앙분리대 양팔). 맵 설정 street_light_layout, random 이면 맵 시드로 반반"""
    want = str(getattr(m.params, 'street_light_layout', 'random'))
    if want in ('side', 'median'):
        return want
    return 'median' if np.random.default_rng(int(m.params.seed) * 131 + 5).random() < 0.5 else 'side'


def street_lights(m: RoadModel, with_s=False):
    """조명주 램프 위치 (map 좌표, 터널 밖) — 야간 렌더 광원. with_s 면 각 램프의 s 도 함께."""
    pts, ss = [], []
    med = light_layout(m) == 'median'
    for side in (-1, 1):
        tp = 0.0 if med else side * (m.guardrail_t + 1.0)
        for sp in np.arange(25.0, m.length, 50.0):
            if m.in_tunnel(sp, margin=10) or _under_overpass(m, sp):
                continue
            pts.append(m.point(sp, tp + side * 1.8 if med else tp - side * 1.8, 9.7))
            ss.append(sp)
    P = np.array(pts) if pts else np.zeros((0, 3))
    return (P, np.array(ss)) if with_s else P


def street_lights_on(m: RoadModel, s_lamps, env, seed=0):
    """램프별 켜짐 (bool 배열). 가로등 있는 구간(partial: 400~1500 m 덩어리, 터널 입출구 앞뒤 150 m 는 항상) + 고장."""
    n = len(s_lamps)
    if env is None or env.time_of_day == 'day' or env.street_mode == 'none' or n == 0:
        return np.zeros(n, bool)
    rng = np.random.default_rng(int(env.seed) * 7919 + seed + 17)
    lit = np.ones(n, bool)
    if env.street_mode == 'partial':
        lit[:] = False
        a = float(rng.uniform(-500, 0))
        while a < m.length:
            L = float(rng.uniform(400, 1500))
            if rng.random() < env.street_coverage:
                lit |= (s_lamps >= a) & (s_lamps < a + L)
            a += L
        for ta, tb in m.tunnels:                     # 터널 입출구 조명 (완화 구간)
            lit |= ((s_lamps > ta - 150) & (s_lamps < ta)) | ((s_lamps > tb) & (s_lamps < tb + 150))
    lit &= rng.random(n) >= env.lamp_fail
    return lit


def tunnel_light(m: RoadModel, sth):
    """정점별 조명 계수 (1=주간, 터널 안쪽으로 40m에 걸쳐 0.4까지 감소)."""
    s, t, h = sth[:, 0], sth[:, 1], sth[:, 2]
    k = np.ones(len(s))
    for a, b in m.tunnels:
        inside = (s > a) & (s < b) & (np.abs(t) < m.edge_t + 0.5) & (h < TUNNEL_CROWN - 0.05)
        depth = np.minimum(s - a, b - s)
        k = np.where(inside, np.minimum(k, 1.0 - 0.6 * np.clip(depth / 40.0, 0, 1)), k)
    return k
