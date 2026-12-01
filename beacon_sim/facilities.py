"""국내 고속도로 시설물 (절차 생성): 시선유도표지, 갈매기표지, 기점거리표, 비상전화.

근거 (국토교통부 도로안전시설 설치 및 관리지침 시선유도시설편, 도로표지규칙 — 확인한 범위):
  - 갈매기표지: 노란 바탕 + 검은 꺾임 하나 (2002 개정). 곡선 바깥쪽. 이 구간 바깥쪽에는 시선유도표지를 두지 않음
  - 시선유도표지: 고속도로 50 m 간격 (2002 개정). 반사체 색은 바깥(오른쪽) 백색, 중앙분리대(왼쪽) 황색 (관행)
  - 기점거리표: 진행 방향 오른쪽, 위 녹색 바탕 흰 km 숫자, 아래 흰 바탕 검은 소수 자리
가정 (원문 수치 미확인): 갈매기표지 적용 반지름 < 1000 m (고속도로 설계 최소 반지름 460~710 m 근처의 급한 곡선), 간격 = clip(0.06 R, 15, 40) m, 판 0.45 × 0.6 m, 아래 끝 1.2 m /
  기점거리표 100 m 간격 / 비상전화 1 km 간격 (맵 절반에만).
라벨: 반사체·표지판 면 = sign (라이다 재귀반사 큼), 기둥 = pole, 비상전화 함 = pole.
"""
import numpy as np

from .scene import MeshBuilder

CHEVRON_R = 1000.0
WHITE = (0.92, 0.92, 0.90)
YELLOW = (0.95, 0.78, 0.05)
BLACK = (0.04, 0.04, 0.04)
GREEN = (0.05, 0.35, 0.18)
ORANGE = (0.95, 0.45, 0.05)


def _quad_prism(mb, m, s, t, quad_yz, x0, x1, reverse):
    """노면 포즈 (s, t) 로컬: 판 평면 (y, z) 의 볼록 사각형 quad_yz 를 x0~x1 두께로"""
    from .scene import _BOX_F
    T = m.pose(s, t, reverse)
    q = np.asarray(quad_yz, float)
    # _BOX_F 순서 (x, y, z 각 lo/hi) 에 맞춰: (x, 사각형 꼭짓점 0,1,3,2 를 y·z 격자처럼)
    order = [q[0], q[3], q[1], q[2]]                      # (y lo z lo), (y lo z hi), (y hi z lo), (y hi z hi) 에 대응
    P = np.array([[x, o[0], o[1]] for x in (x0, x1) for o in order])
    w = P @ T[:3, :3].T + T[:3, 3]
    mb.add(w, _BOX_F, np.c_[np.full(8, s), np.full(8, t), P[:, 2]])


def _curve_segments(m, rmax):
    k = np.asarray(m.kappa, float)
    ss = np.asarray(m.s, float)[:len(k)]
    on = np.abs(k) > 1.0 / rmax
    segs, i = [], 0
    while i < len(on):
        if on[i]:
            j = i
            while j + 1 < len(on) and on[j + 1]:
                j += 1
            if ss[j] - ss[i] > 40.0:
                segs.append((ss[i], ss[j], float(np.sign(np.mean(k[i:j + 1]))), float(1.0 / np.max(np.abs(k[i:j + 1])))))
            i = j + 1
        else:
            i += 1
    return segs


def build(m):
    """→ (parts, km_labels) — km_labels: [(T map 4x4 판 앞면 중심, '105', '8')]"""
    p = m.params
    rng = np.random.default_rng(int(p.seed) * 2087 + 61)
    pole, refl_w, refl_y, chev_y, chev_k, km_g, km_w, phone = (MeshBuilder(m) for _ in range(8))
    L = m.length
    gt = m.guardrail_t
    from . import overpass

    def free(s, margin=5.0):
        return 5.0 < s < L - 5.0 and not m.in_tunnel(s, margin=margin) and all(abs(s - g) > 15 for g in m.gantries) \
            and not overpass.near(m, s, 0.0)
    # 갈매기표지: 곡선 바깥쪽 (그 방향 차로의 오른쪽 가장자리가 바깥인 경우: 왼쪽으로 굽음 κ>0 → t<0 쪽(+s 진행), κ<0 → t>0 쪽(-s 진행))
    chev_ranges = {-1: [], 1: []}
    for a, b, sg, R in _curve_segments(m, CHEVRON_R):
        side = -1 if sg > 0 else 1
        chev_ranges[side].append((a, b))
        step = float(np.clip(0.06 * R, 15.0, 40.0))
        for s in np.arange(a, b + 1e-6, step):
            if not free(s):
                continue
            t = side * (gt + 0.6)
            rev = side > 0                        # 판 앞면이 다가오는 차 쪽 (t<0: -s 쪽을 봄 → 로컬 전방 -x 가 앞)
            pole.box_at(s, t, (-0.04, -0.04, 0.0), (0.04, 0.04, 1.85), reverse=rev)
            # 판: 로컬 x = 앞뒤 (-x 쪽이 앞), y = 가로, z = 위. 0.45 × 0.6 m, 아래 끝 1.2 m
            _quad_prism(chev_y, m, s, t, [(-0.225, 1.2), (0.225, 1.2), (0.225, 1.8), (-0.225, 1.8)], -0.07, -0.05, rev)
            # 검은 꺾임 하나 (진행 방향 기준 굽는 쪽을 가리킴: 왼쪽으로 굽으면 '<'). 두 팔 = 볼록 사각형 두 개
            d = 1.0 if sg > 0 else -1.0           # 화살 끝 방향 (로컬 +y = 그 방향 차로의 왼쪽): 왼쪽으로 굽으면 왼쪽을 가리킴
            tip = np.array([0.12 * d, 1.5])
            for back in (np.array([-0.10 * d, 1.68]), np.array([-0.10 * d, 1.32])):
                u = tip - back
                Lr = float(np.linalg.norm(u))
                u = u / Lr
                n = np.array([-u[1], u[0]])
                c = (tip + back) / 2
                w = 0.075
                q = [c - u * Lr / 2 - n * w / 2, c + u * Lr / 2 - n * w / 2, c + u * Lr / 2 + n * w / 2, c - u * Lr / 2 + n * w / 2]
                _quad_prism(chev_k, m, s, t, [tuple(x) for x in q], -0.075, -0.07, rev)

    def in_chev(side, s):
        return any(a - 20 <= s <= b + 20 for a, b in chev_ranges[side])
    # 시선유도표지: 50 m, 바깥 가드레일(백색, 높이 0.9 m) + 중앙분리대 위(황색, 높이 0.85 m) — 방향마다
    for side in (-1, 1):
        rev = side > 0
        off = float(rng.uniform(0, 50))
        for s in np.arange(off, L, 50.0):
            if not free(s, 3.0):
                continue
            if not in_chev(side, s):
                t = side * (gt + 0.02)
                pole.box_at(s, t, (-0.02, -0.02, 0.45), (0.02, 0.02, 0.85), reverse=rev)
                refl_w.box_at(s, t, (-0.06, -0.05, 0.85), (-0.05, 0.05, 0.97), reverse=rev)
            t = side * (p.barrier_half - 0.12)
            refl_y.box_at(s, t, (-0.06, -0.05, 0.81), (-0.05, 0.05, 0.93), reverse=rev)
    # 기점거리표 (100 m, 진행 방향 오른쪽 = 바깥 가드레일 밖): 위 녹색 판(km), 아래 흰 판(소수)
    base_km = float(rng.uniform(5, 300))
    labels = []
    for side in (-1, 1):
        rev = side > 0
        for s in np.arange(100.0 - (base_km * 1000) % 100, L, 100.0):
            if not free(s, 3.0):
                continue
            t = side * (gt + 0.9)
            pole.box_at(s, t, (-0.04, -0.04, 0.0), (0.04, 0.04, 1.0), reverse=rev)
            km_g.box_at(s, t, (-0.07, -0.16, 1.0), (-0.04, 0.16, 1.3), reverse=rev)
            km_w.box_at(s, t, (-0.07, -0.16, 0.76), (-0.04, 0.16, 1.0), reverse=rev)
            km = base_km + s / 1000.0
            T = m.pose(s, t, rev)
            labels.append((T, f'{int(km)}', f'.{int(round((km % 1) * 10)) % 10}'))
    # 비상전화: 1 km, 맵 절반
    if rng.random() < 0.5:
        for side in (-1, 1):
            rev = side > 0
            for s in np.arange(float(rng.uniform(200, 900)), L, 1000.0):
                if not free(s, 10.0):
                    continue
                t = side * (gt + 0.7)
                pole.box_at(s, t, (-0.05, -0.05, 0.0), (0.05, 0.05, 1.0), reverse=rev)
                phone.box_at(s, t, (-0.2, -0.22, 1.0), (0.12, 0.22, 1.55), reverse=rev)
    parts = [pole.build('facility_pole', 'pole'), refl_w.build('delineator_w', 'sign', color=WHITE),
             refl_y.build('delineator_y', 'sign', color=YELLOW), chev_y.build('chevron', 'sign', color=YELLOW),
             chev_k.build('chevron_mark', 'sign', color=BLACK), km_g.build('kmpost_top', 'sign', color=GREEN),
             km_w.build('kmpost_bottom', 'sign', color=WHITE), phone.build('sos_phone', 'pole', color=ORANGE)]
    return [q for q in parts if q is not None], labels
