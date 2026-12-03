"""BeaconSim 백엔드 + Godot 프런트엔드 (B안).

  python -m beacon_sim.server            → 백엔드 실행 + Godot 클라이언트 창
백엔드(이 프로세스): 도로·시나리오·교통·RGL 센서·GNSS·ROS·평가. 화면과 UI 는 Godot 이 맡는다.

프로토콜 (TCP, 127.0.0.1): 프레임 = <u32 json 길이><u32 바이너리 길이><json><바이너리>
  json['arrays'] = {이름: [오프셋, 바이트수, dtype, shape]} → 바이너리 안의 numpy 배열 (리틀 엔디언)
  백엔드 → Godot: hello, world(장면 다시 만들기), state(60 Hz), pc(센서 점군), log, cam_req
  Godot → 백엔드: cmd(pause/rtf/restart/regen_map/drive/quit), cam_done
좌표: 모두 Godot 좌표(x=X, y=Z, z=-Y, 맵 시작점 원점)로 바꿔서 보낸다.
"""
import argparse
import collections
import copy
import json
import os
import select
import shutil
import signal
import socket
import struct
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import fields

import cv2
import numpy as np

from . import __version__, scene, ui_schema
from .common import (CACHE_DIR, ROOT, T_CAMLINK_OPTICAL, apply_to_sim_config, has_robot_model, load_yaml,
                     sensor_mounts)
from .engine import EngineThread, SimEngine
from .environment import EnvParams
from .camera_isp import CameraISP, CamIspParams
from .gnss import GnssParams
from .evaluate import subscribe_eval
from .modes import SETTINGS_VER, CondMixin, default_test
from .session import PRESETS, RegressRun, TestSession, save_regression
from .godot_link import C, CameraModel, godot_env, robot_links_g, export_scene, godot_bin, project_dir, to_g, xform_g
from .roadgen import RoadParams, generate
from .ros_link import RosLink
from .traffic import B_CRASH, ScenarioParams, TrafficParams
from .viz import GNSS_COLOR, LABEL_COLORS, intensity_colors, lanelet_overlay, radar_fan

CONFIG_DIR = os.path.join(os.path.expanduser('~'), '.config', 'beaconsim')
SETTINGS = os.path.join(CONFIG_DIR, 'app.json')                 # ImGui 앱과 공유 (생성 파라미터·저장 위치)
GODOT_UI = os.path.join(CONFIG_DIR, 'godot_ui.json')            # Godot 앱 전용 (화면 표시·방향키)


# ---------------------------------------------------------------- 프레이밍
def pack(msg, arrays=None):
    bin_ = bytearray()
    if arrays:
        desc = {}
        for k, a in arrays.items():
            a = np.ascontiguousarray(a)
            while len(bin_) % 4:
                bin_.append(0)
            desc[k] = [len(bin_), a.nbytes, a.dtype.str, list(a.shape)]
            bin_ += a.tobytes()
        msg = dict(msg, arrays=desc)
    js = json.dumps(msg, separators=(',', ':'), default=float).encode()
    return struct.pack('<II', len(js), len(bin_)) + js + bytes(bin_)


def xforms_g(Ts, origin):
    """(N,4,4) map 변환 → (N,12) Godot 변환 (행 우선 3x4)."""
    R = np.einsum('ij,njk,kl->nil', C, Ts[:, :3, :3], C.T)
    o = (Ts[:, :3, 3] - origin) @ C.T
    return np.concatenate([R, o[:, :, None]], 2).reshape(len(Ts), 12).astype('f4')


def _pick(cls, d):
    names = {f.name for f in fields(cls)}
    return cls(**{k: v for k, v in d.items() if k in names})


class Backend(CondMixin):
    """UI 와 무관한 시뮬레이션 제어 (설정, 모드·시험·회귀, 맵·시나리오 생성, 엔진 스레드, ROS)."""

    def __init__(self, ros=True, log=None):
        self.log_lines = collections.deque(maxlen=400)
        self.log_lock = threading.Lock()
        self.base_cfg = load_yaml('config/sim.yaml')
        self.robot_cfg = load_yaml('config/robot.yaml') if has_robot_model() else None
        c = self.base_cfg
        self.params = _pick(RoadParams, c.get('map', {}))
        self.sparams = _pick(ScenarioParams, c.get('scenario', {}))
        self.tparams = _pick(TrafficParams, c.get('traffic', {}))
        self.eparams = _pick(EnvParams, c.get('environment', {}))
        self.gparams = _pick(GnssParams, c.get('gnss', {}))
        self.rand_map, self.rand_scn = True, True
        self.export_dir = os.path.join(os.path.expanduser('~'), 'BeaconSim_maps')
        self.export_pcd = True
        self.key_speed, self.key_yaw = 1.5, 0.6
        self.view = dict(ui_schema.VIEW_DEFAULT)
        self.export_future = None
        # 모드: None = 시작 화면, 'dev' | 'test' | 'regress' (ImGui 앱과 같은 의미)
        self.mode, self.prev_mode = None, None
        self.mode_sel = 'dev'
        self.test = default_test()
        self.spawn = dict(ui_schema.SPAWN_DEFAULT)
        self.gnss_override = {}
        self.applied = None                  # 실행 중 조건 (변경 감지용)
        self.session = None                  # 시험 세션
        self.test_result, self.result_new = None, False
        self.regress, self.regress_sel, self.regress_ros = None, {}, False
        self.robot_future = None
        self.last_drive = 0.0
        self.was_paused = False
        self.changed = True                  # 모드 화면 상태를 다시 보내야 함
        self.hold, self.hold_t = False, 0.0  # 새 장면을 화면이 불러오는 중이면 엔진 대기
        self.iparams = _pick(CamIspParams, self.base_cfg['camera'].get('isp', {}))
        self.isp = CameraISP(self.iparams)
        self.toasts = []
        self.undo_snap = None
        self.build_stage = (0, 5)
        self.view.setdefault('favorites', [])
        self._load_settings()
        if self.params.seed < 0:
            self.params.seed = 1
        self.rtf, self.paused = 1.0, False
        self.model = self.parts = self.engine = self.eth = None
        self.pool = ThreadPoolExecutor(max_workers=2)
        self.terrain_pool = ThreadPoolExecutor(max_workers=1)
        self.build_future = None
        self.world_seq = 0
        self.map_seq = 0
        self.scene_dir = os.path.join(CACHE_DIR, 'godot_scene', str(os.getpid()))
        self._clean_scene_cache(startup=True)
        self.cam = CameraModel(self.base_cfg['camera'])
        self.ros = RosLink(self.log) if ros else None
        if self.ros is not None:
            RosLink.check_buffers(self.log)
        if self.robot_cfg is not None:
            _, T_bc = sensor_mounts(self.robot_cfg)['camera']
            self.T_b_opt = T_bc @ T_CAMLINK_OPTICAL
        else:
            self.log('로봇 모델이 없습니다. 비콘 CAD(STL)를 선택하세요.')

    # ---- 설정 (ImGui 앱과 같은 파일)
    def _load_settings(self):
        try:
            with open(SETTINGS) as f:
                d = json.load(f)
        except Exception:     # noqa: BLE001
            d = {}
        from .modes import migrate_settings
        migrate_settings(d)
        ysec = {'params': 'map', 'scenario': 'scenario', 'traffic': 'traffic', 'env': 'environment', 'gnss': 'gnss'}
        for key, cls, attr in [('params', RoadParams, 'params'), ('scenario', ScenarioParams, 'sparams'),
                               ('traffic', TrafficParams, 'tparams'), ('env', EnvParams, 'eparams'),
                               ('gnss', GnssParams, 'gparams'), ('isp', CamIspParams, 'iparams')]:
            if key in d:                     # 저장된 설정에 없는 (새로 생긴) 키는 sim.yaml 값
                base = self.base_cfg['camera'].get('isp', {}) if key == 'isp' else self.base_cfg.get(ysec[key], {})
                setattr(self, attr, _pick(cls, {**base, **d[key]}))
        self.isp.p = self.iparams
        self.rand_map, self.rand_scn = d.get('rand_map', True), d.get('rand_scn', True)
        self.export_dir = d.get('export_dir', self.export_dir)
        if d.get('mode') in ('dev', 'test', 'regress'):
            self.mode_sel = d['mode']
        if isinstance(d.get('test'), dict):
            self.test = dict(default_test(), **d['test'])
        if isinstance(d.get('spawn'), dict):
            self.spawn.update({k: v for k, v in d['spawn'].items() if k in self.spawn})
        try:
            with open(GODOT_UI) as f:
                g = json.load(f)
        except Exception:     # noqa: BLE001
            return
        self.key_speed = float(g.get('key_speed', self.key_speed))
        self.key_yaw = float(g.get('key_yaw', self.key_yaw))
        self.export_pcd = bool(g.get('export_pcd', self.export_pcd))
        for k, v in g.get('view', {}).items():
            if k in self.view:
                self.view[k] = v

    def save_settings(self):
        if getattr(self, 'no_save', False):      # 테스트 캡처·자체 시험: 사용자 설정 파일을 건드리지 않음
            return
        try:
            with open(SETTINGS) as f:
                d = json.load(f)
        except Exception:     # noqa: BLE001
            d = {}
        d.update(params=self.params.to_dict(), scenario=self.sparams.to_dict(), traffic=self.tparams.to_dict(),
                 env=self.eparams.to_dict(), gnss=self.gparams.to_dict(), isp=self.iparams.to_dict(), rand_map=self.rand_map, rand_scn=self.rand_scn, export_dir=self.export_dir,
                 mode=self.mode_sel, test=self.test, spawn=self.spawn, settings_ver=SETTINGS_VER)
        os.makedirs(os.path.dirname(SETTINGS), exist_ok=True)
        with open(SETTINGS, 'w') as f:
            json.dump(d, f, indent=1)
        with open(GODOT_UI, 'w') as f:
            json.dump({'key_speed': self.key_speed, 'key_yaw': self.key_yaw, 'export_pcd': self.export_pcd,
                       'view': self.view}, f, indent=1)

    # ---- 저장 (Autoware 맵 세트) / sim.yaml 적용
    # ---- 사용자 경험: 토스트 · 되돌리기 스냅샷 · 항목 기본값
    def toast(self, text, kind='info', undo=False):
        """화면 위 짧은 알림 (kind: info | ok | warn | error | scc | celebrate). undo=True 면 되돌리기 스낵바"""
        with self.log_lock:
            self.toasts.append({'type': 'toast', 'text': str(text), 'kind': kind, 'undo': bool(undo)})

    def snapshot(self):
        return copy.deepcopy({'params': self.params, 'sparams': self.sparams, 'tparams': self.tparams,
                              'eparams': self.eparams, 'gparams': self.gparams, 'iparams': self.iparams,
                              'test': self.test, 'rand_map': self.rand_map, 'rand_scn': self.rand_scn,
                              'gnss_override': self.gnss_override})

    def remember(self, what):
        """되돌릴 수 있게 지금 설정을 보관 (스낵바 '되돌리기')"""
        self.undo_snap = (what, self.snapshot())

    def undo(self):
        if self.undo_snap is None:
            return
        what, snap = self.undo_snap
        self.undo_snap = None
        for k, v in snap.items():
            setattr(self, k, v)
        self.isp.p = self.iparams
        self.toast(f'되돌림: {what}', 'ok')

    def default_value(self, key):
        """설정 항목 기본값: sim.yaml (없으면 코드 기본값)"""
        grp, _, name = key.partition('.')
        sec = {'map': ('map', RoadParams), 'scn': ('scenario', ScenarioParams), 'traffic': ('traffic', TrafficParams),
               'env': ('environment', EnvParams), 'gnss': ('gnss', GnssParams), 'cam': (None, CamIspParams)}.get(grp)
        if sec is None:
            return None
        ysec, cls = sec
        base = self.base_cfg['camera'].get('isp', {}) if grp == 'cam' else self.base_cfg.get(ysec, {})
        if name in base:
            return base[name]
        return getattr(cls(), name, None)

    def export_busy(self):
        return self.export_future is not None and not self.export_future.done()

    def export_async(self):
        if self.export_busy() or self.model is None or self.engine is None:
            return
        p = self.model.params
        out = os.path.join(self.export_dir, f'hwy_s{p.seed}_{int(p.length)}m_{p.lanes}L_{p.design_speed}kph')
        self.save_settings()
        self.log(f'저장 시작 → {out}')
        self.export_future = self.pool.submit(self._export_job, out, self.model, self.parts, self.engine)

    def _export_job(self, out, model, parts, eng):
        import yaml
        from .export import export_all
        try:
            meta = export_all(model, out, self.log, self.export_pcd, parts)
            with open(os.path.join(out, 'scenario.yaml'), 'w') as f:
                yaml.safe_dump({'map': model.params.to_dict(), 'scenario': eng.scn.sp.to_dict(),
                                'traffic': self.tparams.to_dict(), 'environment': self.eparams.to_dict(),
                                'resolved_environment': eng.env.to_dict(), 'scenario_summary': eng.scn.summary()},
                               f, allow_unicode=True, sort_keys=False)
            self.log('scenario.yaml 저장 (맵·시나리오·교통·환경)')
            self.toast(f'저장 완료 → {out}', 'ok')
            return meta
        except Exception as e:      # noqa: BLE001
            self.log(f'저장 실패: {e}')
            self.toast(f'저장 실패: {e}', 'error')
            raise

    def apply_sim_yaml(self):
        try:
            keys = ['seed', 'length', 'lanes', 'design_speed', 'tunnels', 'gantries', 'wear', 'wear_faded',
                    'wear_broken', 'wear_sparse', 'tunnel_len_min', 'tunnel_len_max', 'dash_len', 'dash_gap',
                    'region_lat', 'region_lon']
            d = self.params.to_dict()
            scn = self.engine.scn.sp.to_dict() if self.engine is not None else self.sparams.to_dict()
            path = apply_to_sim_config({'map': {k: d[k] for k in keys}, 'scenario': scn,
                                        'traffic': self.tparams.to_dict(), 'environment': self.eparams.to_dict()})
            self.log(f'적용: {path}')
        except Exception as e:      # noqa: BLE001
            self.log(f'적용 실패: {e}')

    def log(self, msg):
        with self.log_lock:
            self.log_lines.append(time.strftime('%H:%M:%S ') + str(msg))

    # ---- 생성
    def _make_cfg(self):
        cfg = copy.deepcopy(self.base_cfg)
        cfg.update(map=self.params.to_dict(), scenario=self.sparams.to_dict(), traffic=self.tparams.to_dict(),
                   environment=self.eparams.to_dict())
        cfg['gnss'].update(self.gparams.to_dict())
        if self.gnss_override:
            cfg['gnss'].update(self.gnss_override)
            cfg['gnss_override'] = dict(self.gnss_override)
        cfg['faults'] = copy.deepcopy(self.test.get('faults') or []) if self.mode == 'test' else []
        if str(cfg['scenario'].get('accident_where', '')).startswith('tunnel'):
            cfg['map']['p_tunnel'] = 1.0     # 터널 사고: 터널이 꼭 있어야 함
        return cfg

    def _clean_scene_cache(self, startup=False):
        """장면 캐시 정리: 시작할 때는 끝난 프로세스가 남긴 폴더, 그 뒤로는 지금 장면이 아닌 것 (각 약 40 MB)."""
        import shutil
        root = os.path.dirname(self.scene_dir)
        if not os.path.isdir(root):
            return
        if startup:
            for d in os.listdir(root):
                pid = d.split('_')[0]
                alive = pid.isdigit() and os.path.exists(f'/proc/{pid}')
                if not alive or (pid == str(os.getpid()) and d != str(os.getpid())):
                    shutil.rmtree(os.path.join(root, d), ignore_errors=True)
            return
        if not os.path.isdir(self.scene_dir):
            return
        keep = {f'w{self.world_seq}', f'static_{self.map_seq}.glb', f'static_{self.map_seq}.glb.t3d'}
        for d in os.listdir(self.scene_dir):
            if d not in keep:
                p = os.path.join(self.scene_dir, d)
                shutil.rmtree(p, ignore_errors=True) if os.path.isdir(p) else os.remove(p)

    MAP_CACHE_KEEP = 4                        # 디스크에 남길 정적 장면 수 (맵 하나에 약 150 MB)

    def _static_cache(self, map_cfg):
        """맵 조건 + 코드·로봇 모델 → 디스크 캐시 경로 (같은 맵이면 다음 실행에서도 glb·지형을 다시 쓰지 않음)."""
        import hashlib
        if not hasattr(self, '_src_hash'):
            h = hashlib.sha1(__version__.encode())
            src = os.path.dirname(os.path.abspath(__file__))
            for f in sorted(os.listdir(src)):
                if f.endswith('.py'):
                    with open(os.path.join(src, f), 'rb') as fh:
                        h.update(fh.read())
            try:
                from .common import robot_mesh_dir
                st = os.stat(os.path.join(robot_mesh_dir(), 'robot_parts.npz'))
                h.update(f'{st.st_size}:{st.st_mtime_ns}'.encode())
            except OSError:
                pass
            self._src_hash = h.hexdigest()
        key = hashlib.sha1((self._src_hash + json.dumps(map_cfg, sort_keys=True, default=str)).encode()).hexdigest()
        root = os.path.join(CACHE_DIR, 'maps')
        os.makedirs(root, exist_ok=True)
        try:                                  # 오래된 것부터 정리 (지금 것 빼고 MAP_CACHE_KEEP - 1 개 남김)
            oks = sorted((f for f in os.listdir(root) if f.endswith('.glb.ok') and not f.startswith(key)),
                         key=lambda f: os.path.getmtime(os.path.join(root, f)), reverse=True)
            for f in oks[self.MAP_CACHE_KEEP - 1:]:
                base = os.path.join(root, f[:-3])
                os.remove(base + '.ok')
                shutil.rmtree(base + '.t3d', ignore_errors=True)
                if os.path.exists(base):
                    os.remove(base)
            for f in os.listdir(root):        # 쓰다 만 것 (다 썼음 표시 없이 10분 넘음)
                p = os.path.join(root, f)
                if f.endswith('.glb') and not os.path.exists(p + '.ok') and time.time() - os.path.getmtime(p) > 600:
                    os.remove(p)
                    shutil.rmtree(p + '.t3d', ignore_errors=True)
        except OSError:
            pass
        return os.path.join(root, key + '.glb'), key

    def _build_job(self, cfg, map_too, model, parts, map_seq, world_seq):
        static, sid = self._static_cache(cfg['map'])
        hit = os.path.exists(static + '.ok')
        if not hit:                           # 덜 쓴 파일(중간에 꺼짐)은 버리고 새로
            for p in (static, static + '.t3d'):
                shutil.rmtree(p, ignore_errors=True) if os.path.isdir(p) else (os.path.exists(p) and os.remove(p))
        if map_too:                           # 단계 표시: 도로 → 노면·구조물 → 센서·교통 → 장면 내보내기 → 화면
            self.build_stage = (0, 5)
            model = generate(RoadParams(**cfg['map']))
        tfut = None
        if not hit and str(getattr(model.params, 'terrain3d', 'on')) != 'off':
            # 지형 높이맵(약 3 s, 대부분 numpy·KD-tree 라 GIL 을 놓음)을 정적 메시·엔진 생성과 겹쳐서
            from . import terrain3d
            origin0 = np.array(model.point(0.0, 0.0), float)
            tfut = self.terrain_pool.submit(terrain3d.build, model, origin0, static + '.t3d')
        if map_too:
            self.build_stage = (1, 5)
            parts = scene.build_static(model)
        self.build_stage = (2, 5)
        eng = SimEngine(cfg, self.robot_cfg, model=model, parts=parts, log=self.log)
        self.build_stage = (3, 5)
        # 정적 장면(맵·비콘)은 맵마다 한 번만 쓰고, 같은 맵으로 재시작하면 Godot 도 그대로 재사용한다
        out = os.path.join(self.scene_dir, f'w{world_seq}')
        _, js, origin = export_scene(eng, out, cfg['camera'], self.cam.Wr, self.cam.Hr, self.cam.K[1, 1],
                                     static_path=static, static_id=sid, terrain_future=tfut)
        open(static + '.ok', 'w').close()     # 다 썼음 표시 + 최근 사용 시각 (오래된 맵부터 지움)
        self.log(f'정적 장면 {"캐시 사용" if hit else "새로 만듦"} ({sid[:8]})')
        lane = lanelet_overlay(model) if map_too or self.model is None else None
        return model, parts, eng, cfg, js, origin, lane

    def _perf(self, what):
        if os.environ.get('BEACONSIM_PERF'):
            print(f'PERF   {what} +{time.perf_counter() - getattr(self, "t_rebuild", time.perf_counter()):.2f} s', flush=True)

    def rebuild(self, map_too=False):
        if self.build_future is not None and not self.build_future.done():
            return
        self.t_rebuild = time.perf_counter()
        rng = np.random.default_rng()
        if map_too and self.rand_map:
            self.params.seed = int(rng.integers(0, 2 ** 31 - 1))
        if self.rand_scn:
            self.sparams.seed = int(rng.integers(0, 2 ** 31 - 1))
        self.save_settings()
        if self.session is not None and not self.session.done:
            self.finish_test('재시작', show=False)
        self._perf('설정 저장·시험 종료')
        if self.eth is not None:
            self.eth.stop()
            self.eth = None
        self._perf('엔진 정지')
        self.applied = self._cond()
        self.changed = True
        cfg = self._make_cfg()
        self.log(('맵·' if map_too else '') + f'시나리오 생성 중... (맵 시드 {self.params.seed}, 시나리오 시드 {self.sparams.seed})')
        mt = map_too or self.model is None
        self._pending_map_seq = self.map_seq + (1 if mt else 0)
        self.build_future = self.pool.submit(self._build_job, cfg, mt, self.model, self.parts,
                                             self._pending_map_seq, self.world_seq + 1)

    def poll_build(self):
        """생성 완료 → 엔진 시작, (js, origin, lane, 맵 정보) 반환."""
        f = self.build_future
        if f is None or not f.done():
            return None
        self.build_future = None
        try:
            model, parts, eng, cfg, js, origin, lane = f.result()
        except Exception as ex:   # noqa: BLE001
            import traceback
            traceback.print_exc()
            self.log(f'생성 실패: {ex}')
            self.toast(f'생성 실패: {ex}', 'error')
            return None
        if self.engine is not None and self.engine is not eng:
            self.engine.close()
        self.model, self.parts, self.engine, self.origin = model, parts, eng, origin
        self.world_seq += 1
        self.map_seq = self._pending_map_seq
        self.t_built = time.perf_counter() - getattr(self, 't_rebuild', time.perf_counter())
        ros_step = self.ros.attach(eng, cfg) if self.ros is not None else None
        self.session = None
        if self.mode == 'test':
            self.session = TestSession(eng, self.test, log=self.log)
            if self.ros is not None and self.ros.ok and self.test.get('topics'):
                self.session.subs = subscribe_eval(self.ros.node, self.session.met, eng, self.test['topics'])
            d = self.session.duration
            self.log(f'시험 시작: {self.test.get("name")} ({"제한 없음" if not d else f"{d:.0f} s"}, '
                     f'기준 {len(self.test.get("criteria") or {})}개)')
        steps = [f for f in (ros_step, self.session.on_step if self.session else None) if f is not None]
        on_step = (lambda e, f, ev: [st(e, f, ev) for st in steps]) if steps else None
        self.changed = True
        self.eth = EngineThread(eng, self.rtf, on_step)
        self.hold, self.hold_t = True, time.time()      # 화면이 장면을 불러올 때까지 대기
        self.eth.paused = True
        if self.session is not None and self.session.duration:
            self.eth.stop_at = self.session.duration     # 시험 시간에 엔진이 정확히 멈춤
        self.eth.start()
        sm, ms = eng.scn.summary(), model.summary()
        self.log(f'맵 시드 {ms["seed"]} ({ms["length_m"]:.0f} m, {ms["lanes"]}차로, 터널 {len(ms["tunnels"])}, '
                 f'차선 불량 {ms["lane_wear_pct"]}%) | '
                 f'시나리오 시드 {eng.scn.sp.seed}: {sm["side"]} {sm["lane"]}차로, 사고 s={sm["accident_s"]:.0f} m | '
                 f'환경 {eng.env.label()} | 교통 {"켜짐" if eng.traffic.tp.enabled else "꺼짐(검증 모드)"}')
        if 'tele15' in eng.sensors:
            self.log(f'Tele-15 스캔 패턴: {eng.sensors["tele15"].pattern}')
        return js, origin, lane

    def set_pause(self, p):
        self.paused = bool(p)
        if self.eth is not None:
            self.eth.paused = self.paused or self.hold

    def release_hold(self):
        """화면(Godot)이 새 장면을 다 불러옴 → 엔진 출발 (시험은 화면에 보이는 순간 t=0 부터)."""
        self._clean_scene_cache()
        if self.hold:
            if os.environ.get('BEACONSIM_PERF'):
                print(f'PERF 재시작 → 엔진 출발 {time.perf_counter() - getattr(self, "t_rebuild", 0):.2f} s '
                      f'(생성 {getattr(self, "t_built", 0):.2f} s)', flush=True)
            self.hold = False
            if self.eth is not None:
                self.eth.paused = self.paused

    def set_rtf(self, r):
        self.rtf = float(r)
        if self.eth is not None:
            self.eth.set_rtf(self.rtf)
        if self.session is not None and not self.session.done:
            self.session.rtf_changed(self.rtf)

    # ---- 모드 (시작 화면 → 개발/시험, 회귀)
    def start_mode(self, mode):
        if self.robot_cfg is None:
            return
        if self.session is not None and not self.session.done:
            self.finish_test('모드 변경', show=False)
        prev = self.mode or self.prev_mode
        self.mode = self.mode_sel = mode
        self.prev_mode = None
        self.changed = True
        self.save_settings()
        if mode == 'regress':
            return
        if prev != mode or self.applied is None or bool(self._changes()) or self.engine is None:
            self.paused = False
            map_too = self.model is None or self.applied is None or self.applied['map'] != self._cond()['map']
            self.rebuild(map_too=map_too)
        else:
            self.set_pause(self.was_paused)

    def go_home(self):
        if self.mode is None:
            return
        self.prev_mode, self.was_paused = self.mode, self.paused
        self.mode = None
        self.changed = True
        if self.eth is not None:
            self.eth.paused = True

    def go_back(self):
        if self.prev_mode is None:
            return
        self.mode, self.prev_mode = self.prev_mode, None
        self.changed = True
        self.set_pause(self.was_paused)

    def restart(self, map_too=False):
        """R/G/적용/다시 시험: 맵 조건이 바뀌었으면 맵도 다시. 시험 중이면 결과를 저장하고 새 시험."""
        if self.mode not in ('dev', 'test'):
            return
        if self.applied is not None and self.applied['map'] != self._cond()['map']:
            map_too = True
        self.paused = False
        self.rebuild(map_too=map_too)

    def finish_test(self, reason, show=True):
        s = self.session
        if s is None or s.done:
            return
        res = s.finish(reason)
        if self.ros is not None and self.ros.ok:
            for sub in s.subs:
                try:
                    self.ros.node.destroy_subscription(sub)
                except Exception:   # noqa: BLE001
                    pass
        s.subs = []
        self.test_result = res
        self.result_new = show
        self.changed = True

    def regress_start(self):
        from .session import list_scenarios
        sel = [f for f in list_scenarios() if self.regress_sel.get(f, True)]
        if not sel or (self.regress is not None and self.regress.running):
            return
        if self.eth is not None:                      # 화면 엔진 정지 (GPU·토픽 충돌 방지)
            self.set_pause(True)
        self.regress = RegressRun(sel, ros=self.regress_ros and self.ros is not None and self.ros.ok, log=self.log)
        self.log(f'회귀 테스트 시작: {len(sel)}개 → {self.regress.out}')
        self.changed = True

    def build_robot(self, path):
        if self.robot_future is not None and not self.robot_future.done():
            return
        from .common import writable_root
        from .robot_build import build
        self.log(f'로봇 모델 생성 중: {path}')
        self.robot_future = self.pool.submit(build, path, writable_root(), True, self.log)
        self.changed = True

    def tick(self, snap_t):
        """메인 루프마다: 로봇 모델 생성 완료, 시험 시간 종료, 수동 개입(방향키) 구간 기록."""
        f = self.robot_future
        if f is not None and f.done():
            self.robot_future = None
            try:
                f.result()
                self.robot_cfg = load_yaml('config/robot.yaml')
                _, T_bc = sensor_mounts(self.robot_cfg)['camera']
                self.T_b_opt = T_bc @ T_CAMLINK_OPTICAL
                self.log('로봇 모델 준비 완료 → 모드를 고르고 시작하세요')
            except Exception as ex:     # noqa: BLE001
                self.log(f'로봇 모델 생성 실패: {ex}')
            self.changed = True
        f = self.export_future
        if f is not None and f.done():
            self.export_future = None
            try:
                v = f.result()['validation']
                self.log('맵 검증 ' + ('통과' if v['ok'] else '실패') + f' (경로 하행 {v.get("route_down")}, 상행 {v.get("route_up")})')
            except Exception as ex:     # noqa: BLE001
                self.log(f'저장 실패: {ex}')
        if self.hold and time.time() - self.hold_t > 60.0:   # 화면 응답이 없어도 1분 뒤엔 출발
            self.release_hold()
        s = self.session
        if s is None or s.done:
            return
        if s.duration and snap_t is not None and snap_t >= s.duration - 1e-6:
            self.finish_test('시험 시간 종료')
            self.set_pause(True)
            return
        s.keyboard(time.time() - self.last_drive < 0.25 and not self.paused)

    def close(self):
        if self.session is not None and not self.session.done:
            self.finish_test('앱 종료', show=False)
        if self.regress is not None:
            self.regress.stop()
        if self.eth is not None:
            self.eth.stop()
        if self.engine is not None:
            self.engine.close()
        if self.ros is not None:
            self.ros.shutdown()
        self.pool.shutdown(wait=False)


def ui_fonts():
    """Pretendard (PUA 영역 제거본 — Font Awesome 아이콘과 충돌 방지). 만들 수 없으면 원본."""
    fonts = {w: os.path.join(ROOT, 'assets', 'fonts', f'Pretendard-{w}.otf') for w in ('Medium', 'SemiBold', 'Bold')}
    try:
        from .ui_style import _ui_font
        fonts = {w: _ui_font(w) or p for w, p in fonts.items()}
    except Exception:     # noqa: BLE001
        pass
    return fonts


class Server:
    """Godot 클라이언트와의 연결: 상태·센서 송신, 명령 수신."""

    STATE_HZ = 60.0

    def __init__(self, be: Backend, window=(1700, 1000), extra=(), start_mode=None):
        self.be = be
        self.start_mode = start_mode
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('127.0.0.1', 0))
        self.sock.listen(1)
        self.port = self.sock.getsockname()[1]
        self.conn = None
        self.rx = bytearray()
        self.running = True
        self.sent_log = 0
        self.last_pc_t = {}
        self.cam_seq, self.cam_next_t, self.cam_pending = 0, 0.0, None
        self.settings_dirty = 0.0
        self.txq = collections.deque()
        self.ui_key = None
        self.mode_t = 0.0
        self.godot_fps = 0.0
        self.cam_stats = {'req': 0, 'done': 0, 'drop': 0, 'rt': [], 'pub': []}
        self.spawn_info_t, self.spawn_key = 0.0, None
        import concurrent.futures
        self.cam_pool = concurrent.futures.ThreadPoolExecutor(1, thread_name_prefix='cam_isp')
        self.cam_future = None
        self.cam_dump = None            # ROS 없이 카메라 영상을 파일로 (서버 수집·속도 측정): 폴더
        self.cam_dump_n = 0
        self.export_was_busy = False
        shm = '/dev/shm' if os.path.isdir('/dev/shm') else CACHE_DIR
        self.cam_path = os.path.join(shm, f'beaconsim_view_{os.getpid()}.rgb')
        self.label_path = os.path.join(shm, f'beaconsim_label_{os.getpid()}.r8')
        from .scene import CLASS
        keep = self.be.base_cfg['camera'].get('gt_classes') or []
        self.label_keep = np.array([CLASS[c] for c in keep], np.uint8) if keep else None
        # 폰트는 실행 인자로 넘겨 창이 처음 그려질 때부터 쓰게 한다 (Godot 은 시스템 폰트를 쓰지 않으므로 없으면 한글이 □)
        self.fonts = ui_fonts()
        self.icons = os.path.join(ROOT, 'assets', 'fonts', 'Font_Awesome_6_Free-Solid-900.otf')
        from .godot_link import ensure_imported
        ensure_imported(project_dir())                # Sky3D 애드온 가져오기 캐시 (처음 한 번)
        cmd = [godot_bin(), '--path', project_dir(), '--resolution', f'{window[0]}x{window[1]}', '--',
               '--client', f'--port={self.port}', f'--font-medium={self.fonts["Medium"]}',
               f'--font-bold={self.fonts["Bold"]}', f'--font-icons={self.icons}', *extra]
        self.proc = subprocess.Popen(cmd, env=godot_env())

    # ---- 송수신
    DROPPABLE = ('state', 'pc', 'radar')

    def send(self, msg, arrays=None):
        """Godot 이 바빠서(장면 불러오기 등) 못 읽어도 백엔드가 막히지 않게: 보낼 데이터가 밀려 있으면
        상태·점군은 버리고(다음 것이 곧 온다), 그 밖의 메시지는 큐에 쌓아 순서대로 보낸다."""
        if self.conn is None:
            return
        if self.txq and msg.get('type') in self.DROPPABLE:
            return
        self.txq.append(memoryview(pack(msg, arrays)))
        self._flush()

    def _flush_all(self):
        while self.txq:
            self.conn.sendall(self.txq.popleft())

    def _flush(self):
        while self.txq:
            try:
                n = self.conn.send(self.txq[0])
            except BlockingIOError:
                return
            except (BrokenPipeError, ConnectionResetError, OSError):
                self.running = False
                self.txq.clear()
                return
            if n < len(self.txq[0]):
                self.txq[0] = self.txq[0][n:]
                return
            self.txq.popleft()

    def _recv(self):
        while True:
            r, _, _ = select.select([self.conn], [], [], 0)
            if not r:
                break
            try:
                data = self.conn.recv(1 << 20)
            except BlockingIOError:
                break
            except (ConnectionResetError, OSError):
                data = b''
            if not data:
                self.running = False
                return
            self.rx += data
        while len(self.rx) >= 8:
            jl, bl = struct.unpack_from('<II', self.rx)
            if len(self.rx) < 8 + jl + bl:
                break
            msg = json.loads(self.rx[8:8 + jl].decode())
            del self.rx[:8 + jl + bl]
            self.handle(msg)

    def handle(self, m):
        be, t = self.be, m.get('type')
        if t == 'quit':
            self.running = False
        elif t == 'pause':
            be.set_pause(m['value'])
        elif t == 'rtf':
            be.set_rtf(m['value'])
        elif t == 'restart':
            be.restart(map_too=bool(m.get('map', False)))
        elif t == 'drive' and be.engine is not None and be.mode in ('dev', 'test'):
            be.engine.set_cmd('key', float(m['v']) * be.key_speed, float(m['w']) * be.key_yaw)
            be.last_drive = time.time()
        elif t == 'set':
            ui_schema.set_value(be, m['k'], m['v'])
            self.settings_dirty = time.time()
            be.changed = True
            self.send_values()
        elif t == 'action':
            self.action(m.get('name'), m.get('arg'))
            be.changed = True
            self.send_values()
        elif t == 'cam_done':
            self._on_cam_done(m)
        elif t == 'world_ready' and os.environ.get('BEACONSIM_PERF'):
            print(f'PERF   world_ready 받음 {time.time():.3f} (seq {m.get("seq")} / {be.world_seq})', flush=True)
        if t == 'world_ready' and int(m.get('seq', -1)) == be.world_seq:
            be.release_hold()
        elif t == 'perf':
            self.godot_fps = float(m.get('fps', 0))
            if os.environ.get('BEACONSIM_PERF'):
                cs, self.cam_stats = self.cam_stats, {'req': 0, 'done': 0, 'drop': 0, 'rt': [], 'pub': []}
                print('PERF', f'fps {self.godot_fps:.0f} rtf {be.eth.measured_rtf if be.eth else 0:.2f}',
                      {k: round(v, 1) for k, v in be.engine.take_stats().items()} if be.engine else {},
                      f"cam req {cs['req']} done {cs['done']} timeout {cs['drop']} "
                      f"rt {1000 * np.mean(cs['rt'] or [0]):.0f}ms pub {1000 * np.mean(cs['pub'] or [0]):.0f}ms", flush=True)

    def action(self, a, arg=None):
        """사이드바·시작 화면·결과 창 버튼."""
        be = self.be
        if a == 'restart':
            be.restart()
        elif a == 'regen_map':
            be.restart(map_too=True)
        elif a == 'export':
            be.export_async()
        elif a == 'undo':
            be.undo()
        elif a == 'reset_key' and arg:
            dv = be.default_value(str(arg))
            if dv is not None:
                be.remember('기본값으로')
                ui_schema.set_value(be, str(arg), dv)
                be.toast(f'기본값으로 되돌림 ({dv})', 'info', undo=True)
        elif a == 'fav_toggle' and arg:
            fav = be.view.setdefault('favorites', [])
            if arg in fav:
                fav.remove(arg)
                be.toast('즐겨찾기에서 뺌', 'info')
            else:
                fav.append(arg)
                be.toast('즐겨찾기에 추가 — 사이드바 위에서 바로 이동', 'ok')
        elif a == 'quick' and arg is not None:
            name, ov = ui_schema.QUICK[int(arg)]
            be.remember(f'프리셋 {name}')
            be._apply_overrides(ov)
            be.toast(f'{name} 조건 — 적용(재시작) 하면 반영', 'info', undo=True)
        elif a == 'onboarding':
            be.view['onboarded'] = False
        elif a == 'onboarded':
            be.view['onboarded'] = True
        elif a == 'apply_sim_yaml':
            be.apply_sim_yaml()
        elif a in ('light_warning', 'light_search') and be.engine is not None and be.mode in ('dev', 'test'):
            which = a.split('_')[1]
            be.engine.set_light(which, not be.engine.light_on(which))     # 켜짐 ↔ 꺼짐 (설정을 바꾸면 풀림)
        elif a == 'spawn' and be.engine is not None and be.mode == 'dev':
            got = be.engine.traffic.spawn(**ui_schema.spawn_args(be.spawn))
            if not got:
                be.log('스폰 실패: 차로가 없거나 이 차종이 이미 2대 나와 있음')
                be.toast('스폰 실패: 차로가 없거나 이 차종이 이미 2대 나와 있음', 'error')
            else:
                be.toast(f'스폰 {len(got)}대 — 결과는 교통 탭 카드·이벤트에', 'info')
            self.spawn_info_t = 0.0
        elif a == 'spawn_clear' and be.engine is not None:
            be.engine.traffic.clear_manual()
            self.spawn_info_t = 0.0
        elif a == 'mast' and be.engine is not None and be.mode in ('dev', 'test'):
            be.engine.set_mast(be.engine.mast_target <= 0, 'key')          # 펴기 ↔ 접기
        elif a == 'select_mode' and arg in ('dev', 'test', 'regress'):
            if be.mode_sel != arg and arg in ('dev', 'test'):
                be.tparams.enabled = arg == 'test'         # 개발 = 교통 끔, 시험 = 교통 켬 (기본)
            be.mode_sel = arg
        elif a == 'start':
            be.start_mode(be.mode_sel)
        elif a == 'home':
            be.go_home()
        elif a == 'back':
            be.go_back()
        elif a == 'preset' and arg is not None:
            be.remember('프리셋')
            be._apply_preset(int(arg))
            be.toast(f'프리셋: {PRESETS[int(arg)][0]}', 'info', undo=True)
        elif a == 'load_yaml' and arg:
            try:
                be.remember('시나리오 불러오기')
                be.load_scenario_yaml(arg)
                be.toast(f'시나리오 불러옴: {os.path.basename(arg)}', 'ok', undo=True)
            except Exception as e:      # noqa: BLE001
                be.log(f'불러오기 실패: {e}')
                be.toast(f'불러오기 실패: {e}', 'error')
        elif a == 'defaults':
            be.remember('기본값 복원')
            be.toast('모든 조건을 기본값으로', 'info', undo=True)
            be._apply_overrides({}, reset=True)
            be.test = default_test()
            be.gnss_override = {}
            be.tparams.enabled = be.mode_sel == 'test'
        elif a == 'revert' and be.applied is not None:
            be._revert()
        elif a == 'finish_test':
            be.finish_test('사용자 종료')
            be.set_pause(True)
        elif a == 'fault_add':
            be.test.setdefault('faults', []).append({'sensor': 'gnss', 't0': 30.0, 't1': 40.0})
        elif a == 'fault_del' and arg is not None:
            f = be.test.get('faults') or []
            if 0 <= int(arg) < len(f):
                f.pop(int(arg))
        elif a == 'save_regression' and be.test_result is not None:
            try:
                p = save_regression(be.test_result['scenario'])
                be.log(f'회귀 시나리오 저장: {p}')
                if be.test_result['metrics'].get('interventions'):
                    be.log('주의: 수동 개입(키보드)은 회귀 실행에서 재현되지 않습니다 (/cmd_vel 상위 제어기 필요)')
            except Exception as e:      # noqa: BLE001
                be.log(f'저장 실패: {e}')
        elif a == 'open' and arg:
            self._open_path(arg)
        elif a == 'open_scenarios':
            from .session import scenario_dirs
            d = scenario_dirs()
            if d:
                self._open_path(d[-1])
        elif a == 'regress_toggle' and arg:
            be.regress_sel[arg] = not be.regress_sel.get(arg, True)
        elif a in ('regress_all', 'regress_none'):
            from .session import list_scenarios
            for f in list_scenarios():
                be.regress_sel[f] = a == 'regress_all'
        elif a == 'regress_run':
            be.regress_start()
        elif a == 'regress_stop' and be.regress is not None:
            be.regress.stop()
        elif a == 'build_robot' and arg:
            be.build_robot(arg)
        be.save_settings()

    def _open_path(self, p):
        try:
            subprocess.Popen(['xdg-open', p], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:          # noqa: BLE001
            self.be.log(f'열기 실패: {e} ({p})')

    def send_ui_if_changed(self):
        """탭 정의가 달라졌으면 다시 보냄 (모드, 시작 화면 모드 선택, 차로 수, 고장 주입 개수)."""
        be = self.be
        key = (be.mode, be.mode_sel, be.params.lanes, len(be.test.get('faults') or []))
        if key != self.ui_key:
            self.ui_key = key
            self.send({'type': 'ui', 'tabs': ui_schema.tabs(be, be.mode),
                       'start_tabs': ui_schema.tabs(be, be.mode_sel, start=True)})

    def send_mode(self, force=False):
        be = self.be
        if force or be.changed or time.time() - self.mode_t > 0.5:
            be.changed = False
            self.mode_t = time.time()
            self.send(ui_schema.mode_state(be))

    # ---- 월드 / 상태
    def send_world(self, js, origin, lane):
        be = self.be
        m, scn = be.model, be.engine.scn
        P = np.c_[m.x, m.y, m.z]
        lo, hi = to_g(P.min(0), origin), to_g(P.max(0), origin)
        acc = to_g(m.point(scn.accident_s, scn.lane_t), origin)
        tun = [to_g(m.point(a - 60, 0.0), origin).tolist() for a, _ in m.tunnels]
        arrays = {}
        if lane is not None:
            arrays['lane_pts'] = (to_g(lane[0], origin)).astype('f4')
            arrays['lane_cols'] = lane[1].astype('f4')
        specs = be.engine.traffic.specs
        if 'ars408' in be.engine.kin.sensors:                  # 레이더 감지 범위 면 (레이더 좌표, 위치는 상태마다)
            tri, col, edge = radar_fan(be.base_cfg['ars408'])
            z = np.zeros(3)
            arrays.update(fan_tri=to_g(tri, z).astype('f4'), fan_col=col, fan_edge=to_g(edge, z).astype('f4'))
            radar_T = xform_g(be.engine.mounts['ars408'][1], z)   # 첫 값 (이후 state 의 radar_T)
        else:
            radar_T = None
        self.send({'type': 'world', 'radar_T': radar_T, 'seq': be.world_seq, 'scene': js, 'bounds': [np.minimum(lo, hi).tolist(),
                   np.maximum(lo, hi).tolist()], 'accident': acc.tolist(), 'tunnels': tun,
                   'veh_dims': [[sp.length, sp.width, sp.height] for sp in specs],
                   'env_label': be.engine.env.label(),
                   'env': {'time_of_day': be.engine.env.time_of_day, 'weather': be.engine.env.weather}, 'map': m.summary(), 'scenario': scn.summary()}, arrays)

    def send_state(self):
        be = self.be
        e = be.engine
        snap = e.snapshot()
        o = be.origin
        act = np.nonzero(snap['active'])[0]
        tr = e.traffic
        flags = (snap['crashed'][act].astype(np.uint8) |
                 ((snap['scc_target'][act] == -2).astype(np.uint8) << 1) |
                 ((snap['noticed'][act] & (snap['beh'][act] != B_CRASH)).astype(np.uint8) << 2) |
                 (snap['scc'][act].astype(np.uint8) << 3) |
                 ((tr.side[act] == e.scn.side).astype(np.uint8) << 4))
        g = snap['sensors'].get('gnss')
        gj = None
        if g is not None:
            gj = {'t': g['t'], 'status': int(g['status']), 'name': g['status_name'], 'hacc': float(g['hacc']),
                  'valid': bool(g['valid']), 'xyz': to_g(g['xyz'], o).tolist(), 'truth': to_g(g['truth'], o).tolist(),
                  'color': list(GNSS_COLOR[g['status']])}
        T_wb = snap['T_wb']
        q = snap['mast_q']
        kin = e.kin
        T_b_opt = kin.mount('camera', q)[1] @ T_CAMLINK_OPTICAL          # 센서타워를 따라감
        mast = {'has': kin.has_mast, 'frac': round(float(snap['mast_frac']), 3),
                'target': 1 if snap['mast_target'] > 0 else 0} if kin.has_mast else None
        msg = {'type': 'state', 'world': be.world_seq, 't': snap['t'], 'paused': be.paused, 'rtf': be.rtf,
               'rtf_meas': be.eth.measured_rtf if be.eth else 0.0, 'v': snap['v'], 'cmd_src': snap['cmd_src'],
               'damaged': bool(snap['damaged']), 'contact': snap['contact'],
               'acc_dist': abs(snap['s_b'] - e.scn.accident_s), 'counts': snap['counts'],
               'n_active': int(len(act)), 'scc_follow': int((snap['scc_target'] == -2).sum()),
               'in_tunnel': bool(e.model.in_tunnel(snap['s_b'], margin=30)),
               'robot': xform_g(T_wb, o), 'cam': xform_g(T_wb @ T_b_opt, o, cam=True), 'gnss': gj,
               'links': robot_links_g(kin, q), 'mast': mast, 'odom_err': e.odom_error(), 'lights': snap['lights'],
               'light_on': {k: e.light_on(k) for k in ('warning', 'search')},
               'radar_T': xform_g(kin.mount('ars408', q)[1], np.zeros(3)) if 'ars408' in kin.sensors else None,
               'ros': bool(be.ros is not None and be.ros.ok),
               'isp': dict(be.isp.state(), on=bool(be.iparams.enabled and be.isp.gain is not None))}
        self.send(msg, {'veh_idx': act.astype('<i4'), 'veh_T': xforms_g(snap['traffic_T'][act], o),
                        'veh_flags': flags.astype(np.uint8),
                        'veh_kmh': (np.linalg.norm(snap['traffic_vel'][act], axis=1) * 3.6).astype('f4'),
                        'veh_lamp': snap['lamp'][act].astype(np.uint8),                 # 브레이크·깜빡이·상향등 비트
                        'veh_art': snap['trailer_art'][act].astype('f4')})              # 트레일러 꺾임각 [rad]
        for ev in snap['events']:
            if ev[1] == 'mast':
                be.log(f'[{ev[0]:.1f}s] {ev[3]}')
            elif ev[1] in ('crash', 'scc_lock', 'beacon_contact', 'beacon_damaged', 'spawn', 'manual', 'prop_hit'):
                be.log(f'[{ev[0]:.1f}s] 차량 #{ev[2] if ev[2] >= 0 else "-"} {ev[3]}')
                kind = {'crash': 'error', 'beacon_damaged': 'error', 'beacon_contact': 'warn', 'scc_lock': 'scc', 'prop_hit': 'warn',
                        'manual': 'ok'}.get(ev[1])
                if kind:
                    be.toast(ev[3], kind)
        self._send_sensors(snap)
        self._camera(snap)

    def _send_sensors(self, snap):
        o, S = self.be.origin, snap['sensors']
        for key in ('pandar40p', 'tele15'):
            s = S.get(key)
            if s is None or self.last_pc_t.get(key) == s['t']:
                continue
            self.last_pc_t[key] = s['t']
            p = s['points']
            xyz = np.c_[p['x'], p['y'], p['z']] @ s['T_ws'][:3, :3].T + s['T_ws'][:3, 3]
            if key == 'pandar40p':
                col = intensity_colors(p['intensity'])
                lab = np.clip(s['gt']['label'], 0, len(LABEL_COLORS) - 1)
                col2 = np.c_[LABEL_COLORS[lab], np.ones(len(lab), np.float32)]
                self.send({'type': 'pc', 'name': 'pandar'}, {'xyz': to_g(xyz, o).astype('f4'),
                                                             'col': col.astype('f4'), 'col2': col2.astype('f4')})
            else:
                t = np.clip(p['intensity'] / 60.0, 0, 1)[:, None]
                col = np.c_[np.full_like(t, 1.0), 0.45 + 0.5 * t, 0.1 + 0.3 * t, np.ones_like(t)]
                self.send({'type': 'pc', 'name': 'tele'}, {'xyz': to_g(xyz, o).astype('f4'), 'col': col.astype('f4')})
        r = S.get('ars408')
        if r is not None and self.last_pc_t.get('ars408') != r['t']:
            self.last_pc_t['ars408'] = r['t']
            self.send({'type': 'radar'}, self._radar_arrays(r))

    def _radar_arrays(self, r):
        """클러스터 점 + 감지 객체 앞면 판 (두께 0.6 m × 차폭 × 차고) → Godot 상자 변환."""
        be = self.be
        m, o = be.model, be.origin
        c, T = r['clusters'], r['T_ws']
        xyz = np.c_[c['x'], c['y'], np.zeros(len(c))] @ T[:3, :3].T + T[:3, 3] if len(c) else np.zeros((0, 3))
        ex, ey = T[:3, 0].copy(), T[:3, 1].copy()
        ex[2] = ey[2] = 0.0
        ex /= max(np.linalg.norm(ex), 1e-9)
        ey /= max(np.linalg.norm(ey), 1e-9)
        boxes = []
        for tk in r['tracks']:
            sp = tk['spec']
            cen = T[:3, :3] @ np.array([tk['x'], tk['y'], 0.0]) + T[:3, 3]
            s_, t_ = m.project(cen[0], cen[1])
            z0 = float(m.surface_z(s_, np.clip(t_, -m.paved_t, m.paved_t)))
            Tb = np.eye(4)
            Tb[:3, 0], Tb[:3, 1], Tb[:3, 2] = ex * 0.6, ey * sp.width, [0, 0, sp.height]
            Tb[:3, 3] = [cen[0], cen[1], z0 + sp.height / 2]
            boxes.append(Tb)
        bx = xforms_g(np.array(boxes), o) if boxes else np.zeros((0, 12), 'f4')
        return {'xyz': to_g(xyz, o).astype('f4'), 'boxes': bx}

    # ---- ROS 카메라: Godot 이 같은 월드에서 그린 영상을 받아 렌즈 왜곡 후 발행
    def _camera(self, snap):
        ros = self.be.ros
        if (ros is None or not ros.ok) and not self.cam_dump:
            return
        if self.cam_pending is not None and time.time() - self.cam_pending[1] > (30.0 if self.cam_dump else 2.0):
            self.cam_pending = None
            self.cam_stats['drop'] += 1
        if self.cam_pending is None and snap['t'] >= self.cam_next_t:
            self.cam_seq += 1
            self.cam_pending = (self.cam_seq, time.time(), snap['t'])
            per = 1.0 / self.be.base_cfg['camera']['rate_hz']
            # 정해진 격자(0.1 s 간격)에 맞춘다: '지금 + 주기'로 잡으면 왕복 시간만큼 매번 밀려 9 Hz 미만이 된다
            self.cam_next_t = max(self.cam_next_t + per, snap['t'] - per / 2)
            gt = self.be.base_cfg['camera'].get('gt_enabled', True)
            self.send({'type': 'cam_req', 'seq': self.cam_seq, 'path': self.cam_path,
                       'label_path': self.label_path if gt else ''})
            self.cam_stats['req'] += 1

    def _on_cam_done(self, m):
        if self.cam_pending is None or m.get('seq') != self.cam_pending[0]:
            return
        t = self.cam_pending[2]
        self.cam_stats['rt'].append(time.time() - self.cam_pending[1])
        self.cam_stats['done'] += 1
        t_pub = time.time()
        self.cam_pending = None
        w, h = int(m['w']), int(m['h'])
        raw = np.fromfile(self.cam_path, np.uint8)
        if raw.size != w * h * 3 or (h, w) != (self.be.cam.Hr, self.be.cam.Wr):
            return
        lab = None
        if m.get('labels'):                       # 정답 라벨: R = 번호 x 20 → 번호, 영상과 같은 왜곡 (최근접)
            lr = np.fromfile(self.label_path, np.uint8)
            if lr.size == w * h:
                lab = np.rint(lr.reshape(h, w) / 20.0).astype(np.uint8)
                if self.label_keep is not None:            # 차선만 남김 (나머지·가려진 곳은 0)
                    lab[~np.isin(lab, self.label_keep)] = 0
        if self.cam_future is not None and not self.cam_future.done():
            self.cam_stats['drop'] += 1                    # 앞 프레임 후처리가 아직 → 이번 프레임은 버림
            return
        # 렌즈 왜곡 → 카메라 영상 처리(ISP) → 발행: 작업 스레드 (cv2 는 GIL 을 풀어 메인 루프가 막히지 않음)
        self.cam_future = self.cam_pool.submit(self._cam_publish, raw.reshape(h, w, 3), lab, t, t_pub)

    def _cam_publish(self, raw, lab, t, t_pub):
        try:
            img = self.be.isp.process(self.be.cam.distort(raw))
            if self.cam_dump:                              # ROS 대신 파일: 발행할 영상과 같은 것 (RGB → PNG 는 BGR 로)
                k = self.cam_dump_n
                self.cam_dump_n += 1
                cv2.imwrite(os.path.join(self.cam_dump, f'img_{k:06d}.png'), img[..., ::-1])
                if lab is not None:
                    cv2.imwrite(os.path.join(self.cam_dump, f'lab_{k:06d}.png'), self.be.cam.distort_nearest(lab))
                with open(os.path.join(self.cam_dump, 'frames.csv'), 'a') as f:
                    f.write(f'{k},{t:.3f},{time.time():.3f}\n')
                self.cam_stats['pub'].append(time.time() - t_pub)
                return
            frame = self.be.base_cfg['camera']['optical_frame']
            self.be.ros.publish_camera(img, t, self.be.cam, frame)
            if lab is not None:
                self.be.ros.publish_label(self.be.cam.distort_nearest(lab), t, frame)
            self.cam_stats['pub'].append(time.time() - t_pub)
        except Exception as e:      # noqa: BLE001
            self.be.log(f'카메라 후처리 오류: {e}')

    def send_values(self):
        self.send({'type': 'values', 'values': ui_schema.values(self.be)})

    def send_logs(self):
        with self.be.log_lock:
            lines = list(self.be.log_lines)
            toasts, self.be.toasts = self.be.toasts, []
        for t in toasts:
            self.send(t)
        new = lines[self.sent_log:] if self.sent_log <= len(lines) else lines
        if new:
            self.send({'type': 'log', 'lines': new})
        self.sent_log = len(lines)

    # ---- 메인 루프
    def run(self):
        self.sock.settimeout(60)
        try:
            self.conn, _ = self.sock.accept()
        except socket.timeout:
            raise RuntimeError('Godot 클라이언트가 연결하지 않음')
        self.conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.conn.setblocking(False)
        fonts = self.fonts
        # 카메라 패널용 렌즈 왜곡 맵 (출력 화소 → 렌더 영상 UV, float32 RG) — Godot 셰이더가 쓴다
        cam = self.be.cam
        dmap = os.path.join(CACHE_DIR, f'camera_distort_{cam.W}x{cam.H}.f32')
        os.makedirs(CACHE_DIR, exist_ok=True)
        uv = np.stack([(cam.map_x + 0.5) / cam.Wr, (cam.map_y + 0.5) / cam.Hr], -1).astype('<f4')
        uv.tofile(dmap)
        self.send({'type': 'hello', 'version': __version__, 'fonts': fonts, 'distort_map': dmap,
                   'label_colors': LABEL_COLORS.tolist(),
                   'ros_domain': getattr(self.be.ros, 'domain', None) if self.be.ros is not None else None,
                   'icons': os.path.join(ROOT, 'assets', 'fonts', 'Font_Awesome_6_Free-Solid-900.otf'),
                   'camera': {'width': self.be.cam.W, 'height': self.be.cam.H, 'hfov': self.be.cam.hfov,
                              'wr': self.be.cam.Wr, 'hr': self.be.cam.Hr,
                              'vfov': float(np.degrees(2 * np.arctan(self.be.cam.Hr / 2.0 / self.be.cam.K[1, 1]))),
                              'rate_hz': self.be.base_cfg['camera']['rate_hz']}})
        self.send_ui_if_changed()
        self.send_values()
        if self.start_mode in ('dev', 'test', 'regress') and self.be.robot_cfg is not None:
            self.be.mode_sel = self.start_mode
            self.be.start_mode(self.start_mode)
        self.send_mode(force=True)
        period = 1.0 / self.STATE_HZ
        nxt = time.perf_counter()
        while self.running and self.proc.poll() is None:
            self._flush()
            self._recv()
            w = self.be.poll_build()
            if w is not None:
                self.last_pc_t = {}
                self.cam_next_t, self.cam_pending = 0.0, None      # 새 엔진은 t=0 부터: 카메라 요청 시각도 처음부터
                self.be._perf('생성 끝')
                self.send_world(*w)
                self.be.toast(f'맵·시나리오 준비 ({time.perf_counter() - getattr(self.be, "t_rebuild", time.perf_counter()):.1f} s)', 'ok')
                self.be.isp.reseed(int(self.be.engine.scn.sp.seed))    # 실행마다 카메라 성격(노출 목표·화이트밸런스 등)
                env_ = self.be.engine.env
                self.be.isp.set_weather(env_.weather, env_.intensity)  # 비·눈이면 렌즈 물방울
                self.be._perf(f'world 전송 (대기열 {len(self.txq)}) {time.time():.3f}')
                self.send({'type': 'info', 'info': ui_schema.info(self.be)})
                self.send_values()                              # 랜덤 시드가 바뀌었을 수 있음
            if self.settings_dirty and time.time() - self.settings_dirty > 0.5:
                self.settings_dirty = 0.0
                self.be.save_settings()
            busy = self.be.export_busy()
            if busy != self.export_was_busy:
                self.export_was_busy = busy
                self.send_values()
            if self.be.engine is not None and self.be.build_future is None:
                self.send_state()
                tr = self.be.engine.traffic
                if getattr(self, 'spawn_at', None) is not None and self.be.engine.t >= self.spawn_at:
                    self.spawn_at = None
                    self.action('spawn')
                key = (len(tr.manual), len(tr.manual_results), tr.manual_results[-1]['t'] if tr.manual_results else 0)
                now = time.time()
                if (tr.manual or key != self.spawn_key) and now - self.spawn_info_t > 0.5:
                    self.spawn_info_t, self.spawn_key = now, key
                    self.send({'type': 'info', 'info': {'spawn': ui_schema.spawn_info(tr)}})
            self.be.tick(self.be.engine.t if self.be.engine is not None and self.be.build_future is None else None)
            self.send_ui_if_changed()
            self.send_mode()
            self.send_logs()
            nxt += period
            time.sleep(max(0.0, nxt - time.perf_counter()))
            if time.perf_counter() - nxt > 0.5:
                nxt = time.perf_counter()

    def close(self):
        self.running = False
        if self.settings_dirty:
            self.be.save_settings()
        try:
            if self.conn is not None:
                self.conn.settimeout(1.0)
                self._flush_all()
                self.conn.sendall(pack({'type': 'bye'}))
        except OSError:
            pass
        try:
            self.proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        for s in (self.conn, self.sock):
            try:
                s.close()
            except Exception:  # noqa: BLE001
                pass
        try:
            os.remove(self.cam_path)
            os.remove(self.label_path)
        except OSError:
            pass


def main():
    ap = argparse.ArgumentParser(description='BeaconSim (Godot 프런트엔드)')
    ap.add_argument('--no-ros', action='store_true')
    ap.add_argument('--mode', choices=['dev', 'test', 'regress'], default=None, help='시작 화면 없이 바로 이 모드로')
    ap.add_argument('--scenario', default=None, help='시나리오 YAML 불러오기 (조건·시험 설정)')
    ap.add_argument('--robot-stl', default=None, help='로봇 모델이 없으면 이 비콘 CAD(STL)로 생성')
    ap.add_argument('--size', default='1700x1000')
    ap.add_argument('--set', action='append', default=[], help='예: env.weather=rain')
    ap.add_argument('--shot', default=None, help='테스트용: 장면 로드 후 --shot-delay 초 뒤 화면 저장하고 종료')
    ap.add_argument('--shot-delay', type=float, default=8.0)
    ap.add_argument('--shot-tab', type=int, default=None, help='테스트용: 캡처 전에 고를 사이드바 탭 번호 (0~5)')
    ap.add_argument('--shot-help', action='store_true', help='테스트용: 도움말 창을 연 상태로 캡처')
    ap.add_argument('--shot-orbit', default=None, help='테스트용: 캡처 시점 "거리,피치°,방향°" (비콘 기준)')
    ap.add_argument('--shot-clean', default=None, help='캡처 때 숨기기: all (UI·표시) | ui (UI 만)')
    ap.add_argument('--shot-show', default=None, help='캡처 때 켤 표시 "pandar,tele,radar"')
    ap.add_argument('--shot-burst', default=None, help='여러 장 캡처 "장수,간격초" (파일명 _000 …)')
    ap.add_argument('--spawn-at', type=float, default=None, help='테스트용: 심 시각 이 초에 수동 스폰 버튼을 한 번 누름 (개발 모드)')
    ap.add_argument('--cam-dump', default=None, help='ROS 없이 카메라 영상·라벨을 이 폴더에 PNG 로 저장')
    ap.add_argument('--camera-only', action='store_true', help='Godot 메인 화면·UI 를 그리지 않음 (서버 수집용)')
    ap.add_argument('--selftest', default=None, help='테스트용: UI 자체 시험 (입력 주입) 후 결과 화면을 이 폴더에 저장하고 종료')
    a = ap.parse_args()
    be = Backend(ros=not a.no_ros)
    be.no_save = bool(a.shot or a.selftest)
    if be.robot_cfg is None and a.robot_stl:
        be.build_robot(a.robot_stl)
    for kv in a.set:
        k, v = kv.split('=', 1)
        grp, name = k.split('.')
        obj = {'map': be.params, 'scn': be.sparams, 'traffic': be.tparams, 'env': be.eparams, 'gnss': be.gparams,
               'cam': be.iparams}[grp]
        cur = getattr(obj, name)
        setattr(obj, name, (v.lower() in ('1', 'true', 'yes')) if isinstance(cur, bool) else type(cur)(v))
        if grp == 'scn' and name == 'seed':
            be.rand_scn = False
    w, h = (int(x) for x in a.size.lower().split('x'))
    extra = [f'--shot={os.path.abspath(a.shot)}', f'--shot-delay={a.shot_delay}'] if a.shot else []
    if a.shot and a.shot_orbit:
        extra.append(f'--shot-orbit={a.shot_orbit}')
    if a.shot and a.shot_clean:
        extra.append(f'--shot-clean={a.shot_clean}')
    if a.shot and a.shot_show:
        extra.append(f'--shot-show={a.shot_show}')
    if a.shot and a.shot_burst:
        extra.append(f'--shot-burst={a.shot_burst}')
    if a.shot and a.shot_tab is not None:
        extra.append(f'--shot-tab={a.shot_tab}')
    if a.shot and a.shot_help:
        extra.append('--shot-help')
    if a.selftest:
        extra.append(f'--selftest={os.path.abspath(a.selftest)}')
    if a.camera_only:
        extra.append('--camera-only')
    if a.scenario:
        be.load_scenario_yaml(a.scenario)
    srv = Server(be, (w, h), extra, start_mode=a.mode)
    srv.spawn_at = a.spawn_at
    if a.cam_dump:
        os.makedirs(a.cam_dump, exist_ok=True)
        srv.cam_dump = os.path.abspath(a.cam_dump)

    def stop(*_):
        srv.running = False
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        srv.run()
    finally:
        srv.close()
        be.close()


if __name__ == '__main__':
    main()
