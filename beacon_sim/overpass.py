"""고속도로를 가로지르는 육교 (맵마다 0~2 개, 맵 시드로 결정).

상판: 가로 도로 축(도로 법선에서 skew 만큼 돌림)을 따라 가드레일 밖 ABUT_OUT 까지, 아래 여유 높이 CLEAR, 두께 DECK_H, 난간 포함.
기둥: Kenney City Kit Roads bridge-pillar (CC0) 를 실치수로 — 중앙분리대(폭이 되면) 와 양쪽 가드레일 밖 PIER_OUT, 줄마다 2 개 + 가로보.
양 끝: 교대 벽 + 지면까지 내려가는 성토 진입로 (윗면 포장, 옆면 1:1.5 사면).
라벨: 상판·난간·기둥·가로보·교대 = barrier (콘크리트 구조물), 진입로 윗면 = road, 사면 = terrain.
"""
import numpy as np

CLEAR = 5.5          # 노면에서 상판 아래까지 [m]
DECK_H = 1.3         # 상판(거더 포함) 두께 [m]
PIER_W = 1.0         # 기둥 굵기 [m]
PIER_OUT = 1.5       # 가드레일 밖 기둥 위치 [m]
ABUT_OUT = 12.0      # 가드레일 밖 교대 위치 [m]
RAMP_L = 55.0        # 성토 진입로 길이 [m]


def plan(m):
    """→ [{'s', 'skew', 'w'}] (맵 시드로 결정). 터널·갠트리·맵 끝을 피함"""
    if hasattr(m, '_overpass_plan'):
        return m._overpass_plan
    p = m.params
    want = str(getattr(p, 'overpass', 'random'))
    rng = np.random.default_rng(int(p.seed) * 313 + 29)
    n = {'off': 0}.get(want, None)
    if n is None:
        n = int(rng.choice([0, 1, 2], p=[0.3, 0.5, 0.2])) if want == 'random' else int(want)
    out = []
    for _ in range(40):
        if len(out) >= n:
            break
        s = float(rng.uniform(200.0, m.length - 200.0))
        if m.in_tunnel(s, margin=150) or any(abs(s - g) < 120 for g in m.gantries) or any(abs(s - o['s']) < 400 for o in out):
            continue
        out.append({'s': s, 'skew': float(np.deg2rad(rng.uniform(-20, 20))), 'w': float(rng.uniform(10.0, 14.0))})
    m._overpass_plan = out
    return out


def near(m, s, margin=0.0):
    """s 가 육교 자리(상판·진입로가 지나는 s 범위) 근처인지"""
    for o in plan(m):
        reach = o['w'] / 2 + abs(np.tan(o['skew'])) * (m.guardrail_t + ABUT_OUT + RAMP_L) + 5.0
        if abs(s - o['s']) < reach + margin:
            return True
    return False


def _ground(m, x, y):
    """map (x, y) 의 지면 높이 (도로 띠 지형과 같은 식)"""
    from .scene import TERRAIN_W, _side_ground
    s, t = m.project(x, y)
    s = float(np.clip(s, 0, m.length))
    pv = m.paved_t
    d = abs(t) - pv
    if d <= 0:
        return float(m.surface_z(s, t))
    side = 1.0 if t > 0 else -1.0
    return float(m.surface_z(s, side * pv) + _side_ground(m, s, side, min(d, TERRAIN_W - pv)))


def _sth(m, V):
    out = np.zeros((len(V), 3))
    for i, q in enumerate(V):
        s, t = m.project(q[0], q[1])
        out[i] = (s, t, q[2] - float(m.surface_z(np.clip(s, 0, m.length), t)))
    return out


def _box(mb, m, c, U, Vv, half_u, half_v, z0, z1):
    """수평 축 U·Vv (단위, xy), 중심 c (xy) 의 상자 z0~z1"""
    from .scene import _BOX_F
    P = []
    for a in (-half_u, half_u):
        for b in (-half_v, half_v):
            for z in (z0, z1):
                xy = c + a * U + b * Vv
                P.append([xy[0], xy[1], z])
    P = np.array(P)
    # _BOX_F 는 (x, y, z) 순 꼭짓점 → 위 순서 (U, V, z) 와 같음. 오른손 좌표가 되게 U×V 가 위를 향하도록
    f = np.array(_BOX_F)
    if np.cross(np.r_[U, 0], np.r_[Vv, 0])[2] < 0:
        f = f[:, ::-1]
    mb.add(P, f, _sth(m, P))


def build(m):
    """→ [Part] (없으면 빈 목록)"""
    from .scene import MeshBuilder, _place_prop
    ops = plan(m)
    if not ops:
        return []
    conc, road, slope = MeshBuilder(m), MeshBuilder(m), MeshBuilder(m)
    gt = m.guardrail_t
    ax = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]           # glTF (x, y 위, z) → 로컬 (전방, 좌측, 위)
    for o in ops:
        s0, sk, w = o['s'], o['skew'], o['w']
        x0, y0, z0, th = m.frame(s0)
        x0, y0, th = float(x0), float(y0), float(th)
        C = np.array([x0, y0])
        nrm = np.array([-np.sin(th), np.cos(th)])       # 도로 왼쪽 (t +)
        tan = np.array([np.cos(th), np.sin(th)])
        U = np.cos(sk) * nrm + np.sin(sk) * tan         # 가로 도로 축 (t + 쪽)
        Vv = np.array([-U[1], U[0]])                    # 가로 도로 폭 방향
        k = 1.0 / np.cos(sk)                            # t → 가로 축 거리
        road_top = max(float(m.surface_z(s0, t)) for t in np.linspace(-m.paved_t, m.paved_t, 9))
        zb = road_top + CLEAR                           # 상판 아래
        zt = zb + DECK_H
        A = (gt + ABUT_OUT) * k
        # 상판 + 난간
        _box(conc, m, C, U, Vv, A, w / 2, zb, zt)
        for sgn in (-1, 1):
            _box(conc, m, C + sgn * (w / 2 - 0.2) * Vv, U, Vv, A, 0.2, zt, zt + 1.0)
        # 기둥 줄: 중앙분리대 (폭이 되면) + 양쪽 가드레일 밖
        lines = [sgn * (gt + PIER_OUT) for sgn in (-1, 1)]
        if 2 * (m.params.barrier_half + m.params.inner_shoulder) - 0.4 >= PIER_W:
            lines.append(0.0)
        for t_l in lines:
            cl = C + t_l * k * U
            for b in (-(w / 2 - 2.0), w / 2 - 2.0):
                xy = cl + b * Vv
                s, t = m.project(xy[0], xy[1])
                gz = _ground(m, xy[0], xy[1])
                T = m.pose(s, t)
                base = gz - T[2, 3]                     # 노면 포즈 높이 → 지면 (조금 묻음)
                H = zb - gz + 0.3
                o_ = _place_prop(m, 'bridge-pillar', s, t, ax, (PIER_W / 0.1, PIER_W / 0.1, H / 0.5), offset=(0, 0, base - 0.3))
                for v, f, sth in o_['frame'] + o_['panel'] + o_['face'] + o_['mark'] + o_['lamp']:
                    conc.add(v, f, sth)
            _box(conc, m, cl, U, Vv, PIER_W * 0.7, w / 2 - 0.8, zb - 1.0, zb)          # 가로보
        # 교대 벽 + 성토 진입로
        for sgn in (-1, 1):
            ca = C + sgn * A * U
            gz = _ground(m, ca[0], ca[1])
            _box(conc, m, ca, U, Vv, 0.6, w / 2 + 0.5, gz - 1.0, zt)
            secs = []
            for a in np.linspace(A + 0.6, A + 0.6 + RAMP_L, 12):
                c = C + sgn * a * U
                g = _ground(m, c[0], c[1])
                f_ = (a - A - 0.6) / RAMP_L
                top = zt + (g - 0.2 - zt) * f_
                top = max(top, g + 0.05)
                bot = g - 1.0
                hw_b = w / 2 + 1.5 * (top - bot)
                secs.append([c - hw_b * Vv, c - w / 2 * Vv, c + w / 2 * Vv, c + hw_b * Vv, top, bot])
            n = len(secs)
            # 윗면 (포장)
            Pt = np.array([[*q[1], q[4]] for q in secs] + [[*q[2], q[4]] for q in secs])
            ft = [[i, i + 1, n + i + 1] for i in range(n - 1)] + [[i, n + i + 1, n + i] for i in range(n - 1)]
            road.add(Pt, ft, _sth(m, Pt))
            # 옆 사면 두 개 (+ 끝면)
            for e_out, e_in in ((0, 1), (3, 2)):
                Ps = np.array([[*q[e_out], q[5]] for q in secs] + [[*q[e_in], q[4]] for q in secs])
                fs = [[i, i + 1, n + i + 1] for i in range(n - 1)] + [[i, n + i + 1, n + i] for i in range(n - 1)]
                slope.add(Ps, fs, _sth(m, Ps))
    parts = [conc.build('overpass', 'barrier'), road.build('overpass_road', 'road'),
             slope.build('overpass_embankment', 'terrain')]
    return [q for q in parts if q is not None]
