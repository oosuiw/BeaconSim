#!/usr/bin/env python3
"""차량 3D 검출(CenterPoint) 학습 데이터 생성기 (화면 없음, RGL 만) — Pandar40P + Tele-15, 다가오는 차량.

맵마다 도로·날씨·교통을 무작위로 바꾸고, 비콘을 차로·경계·갓길에 '다가오는 차를 바라보게' 놓은 뒤
연속 프레임(클립)을 저장한다. 비콘은 대부분 서 있음 (Autoware 다중 프레임 누적과 같은 입력을 만들기 위해 연속 저장).
차량 치수는 차마다 ±5 % 흔들고 (세미 트레일러 제외), 반사율은 부위·도장색별 (beacon_sim/veh_refl).

출력: <out>/w<작업자>/m<맵>_c<클립>.npz
  pand_<k>  (N,4) float32  x, y, z, intensity — base_link 좌표, KEEP 안쪽만
  tele_<k>  (M,4) float32  같은 형식 (Tele-15)
  Twb_<k>   (4,4) float64  map ← base_link (과거 프레임을 현재 좌표로 옮겨 누적)
  t_<k>     float64        시각 [s]
  obj_<k>   (K,) 구조체     id, cls(0 승용 1 트럭 2 버스 3 트레일러(연결차의 뒤칸) 4 사고차), slot,
                           x,y,z (박스 중심, base_link), l,w,h, yaw, vx,vy (base_link)
  meta      JSON 문자열
사용:
  python tools/gen_lidar_det_dataset.py --out /data/det_sim --workers 8 --gpus 0,1,2,3 --maps 100 --clips 30
원거리 보강 (기본값 0 = 끔):
  --far_bias 0.6     클립의 60 % 는 Tele 정면 150~320 m 에 차가 있을 때까지 다시 놓기 (최대 6 번)
  --struct_p 0.35    맵에 문형표지·육교가 있으면 35 % 는 그것이 정면 150~320 m 에 오게 비콘 배치 (오검출 학습)
  --tele_cap_p 0.5   맵의 50 % 는 Tele 최대 거리 250 m (드라이버·설정 상한이 있는 경우), 나머지 500 m
  --reverse_p 0.1    클립의 10 % 는 비콘이 0.3~1.5 m/s 로 뒤로 물러남 (TTC 후퇴)
  --range10 320,450  Tele 반사율 10 % 최대 거리 범위 (맵마다 무작위, 기본 sim.yaml 값)
"""
import argparse
import copy
import json
import os
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

KEEP = dict(x=(-16.0, 420.0), y=(-60.0, 60.0), z=(-15.0, 20.0))
OBJ_DTYPE = np.dtype([('id', '<i4'), ('cls', 'u1'), ('slot', '<i4'), ('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                      ('l', '<f4'), ('w', '<f4'), ('h', '<f4'), ('yaw', '<f4'), ('vx', '<f4'), ('vy', '<f4')])
CLS = {'car': 0, 'truck': 1, 'bus': 2, 'trailer': 3}


def rand_cfg(base, rng, seed, args=None):
    cfg = copy.deepcopy(base)
    m = cfg['map']
    m.update(p_tunnel=1.0, seed=int(seed), length=3000.0, lanes=int(rng.choice([2, 3, 4, 5], p=[0.35, 0.35, 0.2, 0.1])),
             design_speed=int(rng.choice([80, 100, 120], p=[0.2, 0.4, 0.4])), tunnels=int(rng.choice([0, 1, 2], p=[0.5, 0.35, 0.15])),
             gantries=int(rng.integers(0, 4)), grade_max=float(rng.uniform(0.02, 0.06)),
             wear=float(rng.uniform(0.0, 0.7)), lane_width=float(rng.uniform(3.2, 3.7)),
             inner_shoulder=float(rng.uniform(0.5, 1.5)), outer_shoulder=float(rng.uniform(1.0, 3.6)),
             outer_rail=str(rng.choice(['guardrail', 'concrete', 'mixed'], p=[0.35, 0.3, 0.35])),
             roadside_clutter=float(rng.choice([0.0, rng.uniform(0.2, 1.0)], p=[0.25, 0.75])),
             curviness=float(rng.uniform(0.0, 1.0)), hilliness=float(rng.uniform(0.0, 1.0)),
             r_min=float(rng.choice([0.0, rng.uniform(250.0, 700.0)], p=[0.6, 0.4])),
             noise_wall=float(rng.choice([0.0, rng.uniform(0.1, 0.8)], p=[0.4, 0.6])))
    w = str(rng.choice(['clear', 'rain', 'fog', 'snow'], p=[0.6, 0.2, 0.12, 0.08]))
    cfg['environment'].update(seed=int(seed), weather=w, time_of_day=str(rng.choice(['day', 'night'], p=[0.7, 0.3])),
                              intensity=float(rng.uniform(0.2, 1.0)))
    cfg['traffic'].update(enabled=True, flow=float(rng.uniform(400, 2200)), flow_opposite=float(rng.uniform(200, 1500)),
                          truck_ratio=float(rng.uniform(0.1, 0.5)))
    cfg['scenario'].update(seed=int(seed), accident_type='random', pedestrians=-1)
    cfg['tele15']['enabled'] = True
    cfg['tele15']['range_noise_std'] = float(rng.uniform(0.015, 0.03))
    cfg['pandar40p']['range_noise_std'] = float(rng.uniform(0.01, 0.04))
    cfg['pandar40p']['intensity_var'] = float(rng.uniform(0.3, 1.2))
    cfg['ars408']['enabled'] = False
    if args is not None:
        if args.range10:
            lo, hi = (float(v) for v in args.range10.split(','))
            cfg['tele15']['range_at_10pct'] = float(rng.uniform(lo, hi))
        if args.tele_cap_p > 0 and rng.random() < args.tele_cap_p:
            cfg['tele15']['max_range'] = 250.0
    return cfg


def rand_robot(base, rng):
    """센서 장착 자세 흔들림 (높이 ±3 cm, 롤·피치 ±1°) — 조립 오차·차체 기울기"""
    r = copy.deepcopy(base)
    for n in ('pandar40p', 'tele15'):
        s = r['sensors'].get(n)
        if s is None:
            continue
        s['xyz'] = [s['xyz'][0], s['xyz'][1], s['xyz'][2] + float(rng.uniform(-0.03, 0.03))]
        s['rpy'] = [s['rpy'][0] + float(np.radians(rng.uniform(-1.0, 1.0))),
                    s['rpy'][1] + float(np.radians(rng.uniform(-1.0, 1.0))), s['rpy'][2]]
    return r


def place(e, rng, s=None, reverse_p=0.0):
    """비콘을 차로·경계·갓길에, 대부분 그 차로 방향으로 다가오는 차를 바라보게 (상류 쪽), 일부는 무작위 방향"""
    m = e.model
    if s is None:
        s = float(rng.uniform(450.0, m.length - 450.0))
    side = float(rng.choice([-1, 1]))
    t = side * float(rng.uniform(m.params.barrier_half + 0.4, m.edge_t - 0.4))
    P0, P1 = np.asarray(m.point(s, t), float), np.asarray(m.point(s + 1.0, t), float)
    head = float(np.arctan2(P1[1] - P0[1], P1[0] - P0[0]))
    Ts, vel = e.traffic.poses_at(e.t)                      # 같은 쪽 차로 차량의 진행 방향 → 그 반대를 바라봄
    act = np.nonzero(e.traffic.active)[0]
    flow = None
    for i in act:
        si, ti = m.project(Ts[i][0, 3], Ts[i][1, 3])
        if np.sign(ti) == side and abs(si - s) < 600 and np.linalg.norm(vel[i][:2]) > 1.0:
            v = vel[i][:2] / np.linalg.norm(vel[i][:2])
            flow = v if flow is None else flow + v
    if flow is not None and rng.random() < 0.85:
        head = float(np.arctan2(-flow[1], -flow[0]))
    elif rng.random() < 0.5:
        head += np.pi
    e.x, e.y = float(P0[0]), float(P0[1])
    e.yaw = head + float(np.radians(rng.normal(0.0, 5.0)))
    e.mast_q = e.mast_target = e.kin.q_dep
    e.tower_auto_done = True
    e.damaged = False
    e.traffic.beacon_hits.clear()
    e.T_wb, e.s_b, e.t_b = e._ground_pose()
    v = 0.0 if rng.random() < 0.85 else float(rng.uniform(0.3, 1.5))
    if reverse_p > 0 and rng.random() < reverse_p:
        v = -float(rng.uniform(0.3, 1.5))                   # TTC 후퇴처럼 뒤로 물러나며 녹화
    e.cmd['key'] = (v, 0.0, 1e12)


def ahead(e, pts, lo=150.0, hi=320.0, half_deg=8.0, pad=3.0):
    """월드 점들 중 비콘 정면 lo~hi m, Tele 시야(±half_deg) 안에 있는 것이 있나"""
    if not len(pts):
        return False
    inv = np.linalg.inv(e.T_wb)
    P = np.asarray(pts, float) @ inv[:3, :3].T + inv[:3, 3]
    return bool(np.any((P[:, 0] > lo) & (P[:, 0] < hi) & (np.abs(P[:, 1]) < P[:, 0] * np.tan(np.radians(half_deg)) + pad)))


def structures(e):
    """문형표지·육교 위치 (월드, 도로 가운데 노면)"""
    from beacon_sim import overpass
    m = e.model
    ss = list(m.gantries) + [o['s'] for o in overpass.plan(m)]
    return [np.r_[np.asarray(m.point(g, 0.0), float)[:2], float(m.surface_z(g, 0.0))] for g in ss], ss


def objects(e, T_wb, max_range=430.0):
    """주행 차량(치수 배율 반영) + 사고 차량 → OBJ_DTYPE 배열 (base_link)"""
    from beacon_sim import vehicles
    from beacon_sim.gt import TRAILER_ID0, vehicle_objects
    from beacon_sim.traffic import NONVEH_KINDS as PROP_KINDS   # 소품·파편: 차량 정답 아님
    inv = np.linalg.inv(T_wb)
    rows = []
    sc = e.npc_scale

    def row(oid, cls, slot, T_w, size, v_box):
        T = inv @ T_w
        if np.hypot(T[0, 3], T[1, 3]) > max_range:
            return
        yaw = float(np.arctan2(T[1, 0], T[0, 0]))
        vb = T[:3, :3] @ v_box                               # 박스 좌표 속도 → base_link
        rows.append((oid, cls, slot, T[0, 3], T[1, 3], T[2, 3], size[0], size[1], size[2], yaw, vb[0], vb[1]))

    for o in vehicle_objects(e.traffic, e.t, None, in_map=True):
        slot = o['id'] - TRAILER_ID0 if o['id'] >= TRAILER_ID0 else o['id']
        sp = e.traffic.specs[slot]
        T, size = o['T'].copy(), np.array(o['size'], float)
        if sc is not None and not (sp.model and vehicles.trailer(sp.model)):
            s = sc[slot]
            size = size * s                                   # 박스 중심 = 바닥 중심 + 높이/2 → 높이 배율만큼 위로
            T[:3, 3] = T[:3, 3] + T[:3, 2] * (size[2] - o['size'][2]) / 2
        row(o['id'], CLS[o['kind']], slot, T, size, o['vel'])
    for k, (sp, T0) in enumerate(e.accident):
        if sp.kind == 'pedestrian' or sp.kind in PROP_KINDS:        # 사고 현장 소품은 차량 정답이 아님
            continue
        T = T0.copy()
        T[:3, 3] = T[:3, 3] + T[:3, 2] * sp.height / 2
        row(900000 + k, 4, -1, T, (sp.length, sp.width, sp.height), np.zeros(3))
    return np.array(rows, OBJ_DTYPE)


def keep(P):
    return ((P[:, 0] > KEEP['x'][0]) & (P[:, 0] < KEEP['x'][1]) & (P[:, 1] > KEEP['y'][0]) & (P[:, 1] < KEEP['y'][1])
            & (P[:, 2] > KEEP['z'][0]) & (P[:, 2] < KEEP['z'][1]))


def to_base(f, T_wb):
    p = f['points']
    xyz = np.c_[p['x'], p['y'], p['z']].astype(np.float64)
    T = np.linalg.inv(T_wb) @ f['T_ws']
    xyz = xyz @ T[:3, :3].T + T[:3, 3]
    P = np.c_[xyz, np.asarray(p['intensity'], np.float64)].astype(np.float32)
    return P[keep(P)]


def worker(wid, gpu, args):
    os.environ['CUDA_VISIBLE_DEVICES'] = str(gpu)
    import yaml
    from beacon_sim.engine import SimEngine
    base = yaml.safe_load(open(os.path.join(ROOT, 'config/sim.yaml')))
    rob = yaml.safe_load(open(args.robot))
    out = os.path.join(args.out, f'w{wid:02d}')
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(args.seed * 1000 + wid)
    n_done, t0 = 0, time.time()
    for mi in range(args.maps):
        seed = args.seed * 100000 + wid * 1000 + mi
        cfg = rand_cfg(base, rng, seed, args)
        robot = rand_robot(rob, rng)
        if os.path.exists(os.path.join(out, f'm{seed}_c{args.clips - 1:03d}.npz')):
            continue                                            # 이어하기
        try:
            e = SimEngine(cfg, robot, log=lambda *a: None)
        except Exception as ex:      # noqa: BLE001
            print(f'[w{wid}] 맵 {seed} 생성 실패: {ex}', flush=True)
            continue
        N = len(e.traffic.specs)
        from beacon_sim import vehicles
        e.npc_scale = rng.uniform(0.95, 1.05, (N, 3))
        for i, sp in enumerate(e.traffic.specs):            # 세미 트레일러는 연결부 때문에 흔들지 않음
            if sp.model and vehicles.trailer(sp.model):
                e.npc_scale[i] = 1.0
        e.next_fire['pandar40p'] = e.next_fire['tele15'] = 1e9
        for _ in range(int(args.warmup / e.DT)):               # 교통 예열 (라이다 없이)
            e.step()
        ci, tries = 0, 0
        while ci < args.clips and tries < args.clips * 3:
            tries += 1
            want_far = args.far_bias > 0 and rng.random() < args.far_bias
            st_pts, st_s = structures(e) if args.struct_p > 0 else ([], [])
            want_st = bool(st_s) and rng.random() < args.struct_p
            for attempt in range(6 if (want_far or want_st) else 1):
                s_hint = None
                if want_st:
                    g = float(rng.choice(st_s))
                    s_hint = float(np.clip(g + rng.choice([-1, 1]) * rng.uniform(150.0, 320.0), 300.0, e.model.length - 300.0))
                place(e, rng, s_hint, args.reverse_p)
                for _ in range(int(rng.uniform(0.5, 4.0) / e.DT)):
                    e.step()
                ok = True
                if want_st and not ahead(e, st_pts):
                    ok = False
                if want_far and ok:
                    O = objects(e, e.T_wb)
                    W = [(e.T_wb @ np.r_[o['x'], o['y'], o['z'], 1.0])[:3] for o in O]      # base_link → 월드
                    ok = ahead(e, W)
                if ok:
                    break
            e.next_fire['pandar40p'] = e.t
            e.next_fire['tele15'] = e.t + 0.03
            clip, k, pend = {}, 0, {}
            while k < args.frames and not e.damaged:
                fired, _ = e.step()
                for n in ('pandar40p', 'tele15'):
                    if n in fired:
                        pend[n] = fired[n]
                if 'pandar40p' in pend and 'tele15' in pend:      # 같은 0.1 s 주기의 두 라이다 → 한 프레임
                    fp = pend.pop('pandar40p')
                    ft = pend.pop('tele15')
                    T_wb = fp['T_wb']
                    clip[f'pand_{k}'] = to_base(fp, T_wb)
                    clip[f'tele_{k}'] = to_base(ft, T_wb)
                    clip[f'Twb_{k}'] = T_wb
                    clip[f't_{k}'] = np.float64(fp['t'])
                    clip[f'obj_{k}'] = objects(e, T_wb)
                    k += 1
            e.next_fire['pandar40p'] = e.next_fire['tele15'] = 1e9
            if e.damaged or k < args.frames:
                continue
            meta = dict(map_seed=seed, lanes=cfg['map']['lanes'], weather=e.env.weather, tod=cfg['environment']['time_of_day'],
                        tele_max=cfg['tele15']['max_range'], tele_r10=cfg['tele15']['range_at_10pct'],
                        struct_ahead=bool(st_pts) and ahead(e, st_pts), far_wanted=bool(want_far),
                        s=e.s_b, t=e.t_b, in_tunnel=bool(e.model.in_tunnel(e.s_b)), v=e.cmd['key'][0], frames=args.frames)
            np.savez(os.path.join(out, f'm{seed}_c{ci:03d}.npz'), meta=json.dumps(meta), **clip)
            n_done += args.frames
            ci += 1
        e.close()
        el = time.time() - t0
        print(f'[w{wid}] 맵 {mi + 1}/{args.maps} 완료, 누적 {n_done} 프레임, {n_done / max(el, 1e-9):.2f} 프레임/s', flush=True)


def main():
    import multiprocessing as mp
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--robot', default=os.path.join(ROOT, 'config/robot.yaml'))
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--gpus', default='0')
    ap.add_argument('--maps', type=int, default=10, help='작업자당 맵 수')
    ap.add_argument('--clips', type=int, default=30, help='맵당 클립 수')
    ap.add_argument('--frames', type=int, default=4, help='클립당 연속 프레임 수 (10 Hz)')
    ap.add_argument('--warmup', type=float, default=60.0)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--far_bias', type=float, default=0.0)
    ap.add_argument('--struct_p', type=float, default=0.0)
    ap.add_argument('--tele_cap_p', type=float, default=0.0)
    ap.add_argument('--reverse_p', type=float, default=0.0)
    ap.add_argument('--range10', default='')
    a = ap.parse_args()
    gpus = a.gpus.split(',')
    if a.workers == 1:
        worker(0, gpus[0], a)
        return
    ctx = mp.get_context('spawn')
    ps = [ctx.Process(target=worker, args=(w, gpus[w % len(gpus)], a)) for w in range(a.workers)]
    for p in ps:
        p.start()
    for p in ps:
        p.join()


if __name__ == '__main__':
    main()
