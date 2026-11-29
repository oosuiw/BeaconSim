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

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def pick(seed):
    r = np.random.default_rng(seed * 101 + 7)
    tod = str(r.choice(['day', 'dusk', 'night'], p=[0.5, 0.2, 0.3]))
    weather = str(r.choice(['clear', 'rain', 'fog', 'snow'], p=[0.55, 0.2, 0.1, 0.15]))
    s = {
        'map.seed': seed, 'scn.seed': seed, 'env.seed': seed,
        'map.lanes': int(r.integers(1, 7)),
        'map.lane_width': round(float(r.uniform(3.0, 3.7)) if r.random() > 0.15 else float(r.uniform(2.7, 3.0)), 2),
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
        sets, cond, speed = pick(seed)
        cmd = [os.path.join(ROOT, 'run_godot.sh'), '--mode', 'dev', '--size', '800x450',
               '--shot', os.path.join(a.out, '.shot.png'), '--shot-delay', '400']
        for k, v in sets.items():
            cmd += ['--set', f'{k}={v}']
        with open(log, 'w') as lf:
            p = subprocess.Popen(cmd, cwd=ROOT, stdout=lf, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            r = subprocess.run([sys.executable, os.path.join(ROOT, 'tools', 'collect_lane_drive.py'), a.out,
                                '--name', f'{cond}_{seed}', '--cond', cond, '--n', str(a.n), '--speed', str(speed),
                                '--seed', str(seed), '--timeout', '240'],
                               capture_output=True, text=True, timeout=300)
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
