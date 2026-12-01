#!/usr/bin/env python3
"""카메라 차선 학습 데이터 수집 반복 실행: 맵마다 시뮬레이터를 띄우고 collect_lane_drive.py 로 주행·저장 후 종료.

트래픽 없는 빈 도로. 맵·시간대·날씨·노면·차로 수·내 차로를 맵 시드로 무작위.
이어서 실행하면 이미 끝난 맵(done.txt)은 건너뜀. 용량 상한을 넘으면 멈춤.
사용: python3 tools/run_lane_collect.py <out> [--start 1000] [--maps 300] [--n 30] [--max_gb 6]
"""
import argparse
import os
import shutil
import signal
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def pick(seed):
    r = np.random.default_rng(seed * 101 + 7)
    tod = str(r.choice(['day', 'dusk', 'night'], p=[0.5, 0.2, 0.3]))
    weather = str(r.choice(['clear', 'rain', 'fog', 'snow'], p=[0.55, 0.2, 0.1, 0.15]))
    s = {
        'map.seed': seed, 'scn.seed': seed, 'env.seed': seed,
        'map.lanes': int(r.integers(1, 7)),
        'map.lane_width': round(float(r.uniform(3.0, 3.9)) if r.random() > 0.15 else float(r.uniform(2.7, 3.0)), 2),
        'map.design_speed': int(r.choice([80, 100, 120])),
        'map.curviness': round(float(r.uniform(0, 1)), 2),
        'map.hilliness': round(float(r.uniform(0, 1)), 2),
        'map.r_min': float(r.choice([0, 0, 150, 250, 350])),
        'map.tunnels': int(r.choice([0, 1, 2], p=[0.3, 0.5, 0.2])),
        'map.wear': round(float(r.uniform(0, 0.4)), 2),
        'map.paint_var': round(float(r.uniform(0.0, 0.7)), 2),     # 카메라: 거의 지워진 선 비율을 낮게 (라이다용 0.2~1.5 는 대부분 안 보임)
        'map.inner_line': 'white' if r.random() < 0.25 else 'yellow',
        'map.pavement': str(r.choice(['asphalt', 'concrete', 'mixed'], p=[0.5, 0.15, 0.35])),
        'map.cracks': round(float(r.uniform(0, 1)), 2),
        'map.seams': round(float(r.uniform(0, 0.8)), 2),
        'map.patches': round(float(r.uniform(0, 1)), 2),
        'map.roughness': round(float(r.uniform(0.2, 1.0)), 2),
        'map.studs': round(float(r.uniform(0, 0.6)), 2),
        'map.noise_wall': round(float(r.uniform(0, 0.6)), 2),
        'env.time_of_day': tod, 'env.weather': weather,
        'env.intensity': round(float(r.uniform(0.2, 0.9)), 2),
        'traffic.enabled': 'false',
        'scn.accident_s': round(float(r.uniform(300, 2700)), 0),
        'scn.start_gap': round(float(r.uniform(20, 60)), 0),
    }
    speed = round(float(r.uniform(1.0, 2.5)), 2)
    return s, f'{tod}_{weather}', speed


# 국내 고속도로 곡선 반경 분포 (설계속도 80~120 km/h 본선 최소 250~710 m, 실제 본선은 대부분 그 이상) + 여유로 150~250 m
CURVE_BINS = [(150, 250, 0.20), (250, 460, 0.35), (460, 710, 0.25), (710, 1500, 0.20)]


def pick_curve(seed):
    """곡선 집중: 시험 코스(직선 → 완화곡선 → 반경 R 원곡선 → 완화곡선 → 직선)를 좌·우 어느 쪽으로 도는지 무작위로,
    곡선 직전 직선에서 출발. 환경(시간·날씨·노면·도색)은 pick() 과 같게 무작위, 경사·터널 없음."""
    from beacon_sim.roadgen import test_arc_len, test_clothoid_len
    s, cond, speed = pick(seed)
    r = np.random.default_rng(seed * 313 + 11)
    lo, hi, _ = CURVE_BINS[r.choice(len(CURVE_BINS), p=[b[2] for b in CURVE_BINS])]
    R = float(np.exp(r.uniform(np.log(lo), np.log(hi))))
    Lc, La = test_clothoid_len(R), test_arc_len(R)
    side = str(r.choice(['up', 'down']))
    lead = float(r.uniform(10, 40))                       # 완화곡선 시작까지 남은 직선 [m]
    # down: 비콘이 -s 로 달림 → 곡선 끝 너머에서 출발 / up: +s 로 달림 → 곡선 앞에서 출발. 비콘 = 사고 위치 ∓ 약 22 m
    s_start = 300 + 2 * Lc + La + lead if side == 'down' else 300 - lead
    lanes = int(r.integers(2, 5))
    s.update({'map.test_radius': round(R, 1), 'map.tunnels': 0, 'map.hilliness': 0.0, 'map.curviness': 0.0,
              'map.lanes': lanes, 'map.length': 2500.0, 'scn.side': side, 'scn.lane': int(r.integers(0, lanes)),
              'scn.start_gap': 20.0, 'scn.accident_s': round(s_start + (22.3 if side == 'down' else -22.3), 1),
              'map.pavement': str(r.choice(['asphalt', 'concrete', 'mixed'], p=[0.45, 0.35, 0.20]))})
    return s, f'{cond}_R{int(R)}', speed


def busy():
    """사용자가 시뮬레이터 앱을 띄워 두었으면 ROS 토픽이 겹치므로 기다림"""
    out = subprocess.run(['pgrep', '-af', 'BeaconSim.*AppImage|beacon_sim.server'], capture_output=True, text=True).stdout
    return [l for l in out.splitlines() if 'run_lane_collect' not in l and 'pgrep' not in l]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('--start', type=int, default=1000)
    ap.add_argument('--maps', type=int, default=300)
    ap.add_argument('--n', type=int, default=30)
    ap.add_argument('--max_gb', type=float, default=6.0)
    ap.add_argument('--curve', action='store_true', help='곡선 집중 수집 (국내 고속도로 반경 분포, 좌·우 곡선)')
    ap.add_argument('--every', type=float, default=1.0, help='저장 간격 [s, 시뮬레이터 시각]')
    ap.add_argument('--collector_args', default='', help='collect_lane_drive.py 에 그대로 넘길 인자 (예: "--learner /learner/state --beta 0.3")')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    done_p = os.path.join(a.out, 'done.txt')
    done = set(open(done_p).read().split()) if os.path.exists(done_p) else set()
    log = os.path.join(a.out, 'sim_last.log')
    t_start = time.time()
    for i in range(a.maps):
        seed = a.start + i
        if str(seed) in done:
            continue
        used = sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(a.out) for f in fs) / 1e9
        if used > a.max_gb:
            print(f'용량 상한 {a.max_gb} GB 도달 ({used:.2f} GB) → 멈춤', flush=True)
            break
        while busy():
            print('시뮬레이터 앱이 실행 중 → 60 초 뒤 다시 확인', flush=True)
            time.sleep(60)
        sets, cond, speed = pick_curve(seed) if a.curve else pick(seed)
        cmd = [os.path.join(ROOT, 'run_godot.sh'), '--mode', 'dev', '--size', '800x450',
               '--shot', os.path.join(a.out, '.shot.png'), '--shot-delay', '400']
        for k, v in sets.items():
            cmd += ['--set', f'{k}={v}']
        with open(log, 'w') as lf:
            p = subprocess.Popen(cmd, cwd=ROOT, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            r = subprocess.run([sys.executable, os.path.join(ROOT, 'tools', 'collect_lane_drive.py'), a.out,
                                '--name', f'{cond}_{seed}', '--cond', cond, '--n', str(a.n), '--speed', str(speed),
                                '--seed', str(seed), '--timeout', '400' if a.curve else '240',
                                '--every', str(a.every)] + a.collector_args.split(),
                               capture_output=True, text=True, timeout=480 if a.curve else 300)
            msg = (r.stdout.strip().splitlines() or [r.stderr.strip()[-300:]])[-1]
        except subprocess.TimeoutExpired:
            msg = '시간 초과'
        finally:
            try:
                os.killpg(p.pid, signal.SIGTERM)
                p.wait(timeout=15)
            except Exception:
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except Exception:
                    pass
            time.sleep(3)
        with open(done_p, 'a') as f:
            f.write(f'{seed}\n')
        el = (time.time() - t_start) / 60
        print(f'[{i + 1}/{a.maps}] seed {seed} {cond} v={speed} : {msg}  ({el:.0f} 분)', flush=True)
    shutil.rmtree(os.path.join(a.out, '.shot.png'), ignore_errors=True)
    print('수집 끝', flush=True)


if __name__ == '__main__':
    main()
