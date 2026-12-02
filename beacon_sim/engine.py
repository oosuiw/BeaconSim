"""시뮬레이션 엔진 (ROS 비의존). GUI 앱과 헤드리스 ROS 노드가 함께 쓴다.

- 도로/시나리오/교통/환경 생성, RGL 씬(정적 + 교통 슬롯 + 사고 차량 + 로봇 메시)
- 비콘 기구학: 명령(/cmd_vel 또는 키보드) → 스키드 스티어, 노면 추종
- 센서: Pandar40P, Tele-15, ARS408 (RGL), ZED-F9P (GNSS 모델)
- step(dt) 고정 스텝. 최신 결과는 snapshot()으로 (스레드 안전) 가져간다.
"""
import threading
import time

import numpy as np

from . import rgl, scene, vehicles
from .common import load_robot_parts
from .drive import DriveModel, ImuModel, WheelOdom
from .robot_model import RobotKin, load_robot_links
from .environment import EnvParams, notice_scale, resolve as resolve_env
from .gnss import GnssF9P, GnssParams
from .roadgen import RoadParams, generate
from .sensors import ARS408, Pandar40P, Tele15, entity_id
from .traffic import DEBRIS_KINDS, PROP_KINDS, Scenario, ScenarioParams, TrafficParams, TrafficSim, resolve_seed

_RGL_LOCK = threading.Lock()



class SimEngine:
    DT = 0.01

    def __init__(self, cfg, robot_cfg, model=None, parts=None, log=print):
        self.cfg, self.robot_cfg, self.log = cfg, robot_cfg, log
        cfg['map']['seed'] = resolve_seed(cfg['map'].get('seed', 1))
        cfg['scenario']['seed'] = resolve_seed(cfg['scenario'].get('seed', 1))
        self.model = model if model is not None else generate(RoadParams(**cfg['map']))
        self.parts = parts if parts is not None else scene.build_static(self.model)
        self.scn = Scenario(self.model, ScenarioParams(**cfg['scenario']))
        tp = TrafficParams(**cfg['traffic'])
        tp.max_vehicles = max(tp.max_vehicles, 50 * self.model.params.lanes)    # 차로가 많으면 슬롯도 (6차로 → 300)
        self.traffic = TrafficSim(self.model, self.scn, tp, cfg['scenario']['seed'])
        self.env_params = EnvParams(**cfg.get('environment', {}))
        self.env = resolve_env(self.env_params, cfg['scenario']['seed'])
        self.gnss = GnssF9P(self.model, GnssParams(**cfg.get('gnss', {})), cfg['scenario']['seed'])
        self.robot_links, links_meta, _ = load_robot_links()
        self.kin = RobotKin(robot_cfg, links_meta)
        # 접이식 센서타워: 접힌 채로 시작해서 펴면서 작업 시작 (센서타워 없는 예전 모델은 항상 펴짐)
        self.mast_q = 0.0 if self.kin.has_mast else self.kin.q_dep
        self.mast_target = self.mast_q
        self.mast_cmd_src = '-'
        self.tower_auto_done = not self.kin.has_mast
        sc = cfg['sim']
        self.max_v, self.max_w, self.cmd_timeout = sc['max_linear'], sc['max_angular'], sc['cmd_vel_timeout']

        T0 = self.scn.beacon_pose(self.scn.beacon_s0)
        self.x, self.y = float(T0[0, 3]), float(T0[1, 3])
        self.yaw = float(np.arctan2(T0[1, 0], T0[0, 0]))
        self.v = self.w = 0.0
        self.t = 0.0
        self.tick = 0
        # 주행 하드웨어: 좌우 모터·엔코더 → 휠 오도메트리, IMU
        seed = int(cfg['scenario']['seed'])
        self.drive = DriveModel(cfg.get('drive', {}), robot_cfg.get('wheel_radius', 0.0975),
                                robot_cfg.get('track', 0.44), seed)
        self.odom = WheelOdom(self.drive)                    # odom 프레임 = 시작 자세 (원점)
        self.imu = ImuModel(cfg.get('imu', {}), seed)
        self.imu_every = max(1, int(round(1.0 / self.imu.p.rate_hz / self.DT)))
        self.odom_every = max(1, int(round(1.0 / self.drive.p.odom_rate_hz / self.DT)))
        self.x0, self.y0, self.yaw0 = None, None, None
        self.light_cmd = {'warning': None, 'search': None}
        self.cmd = {'ros': (0.0, 0.0, -1e9), 'key': (0.0, 0.0, -1e9)}
        self.cmd_src = '-'
        self.lock = threading.Lock()
        self.latest = {}
        self.new_events = []
        self.n_events = 0
        self.stats = {}

        with _RGL_LOCK:
            rgl.configure_logging(rgl.LOG_WARN)
            self._build_rgl()
            self.sensors = {}
            for name, cls in [('pandar40p', Pandar40P), ('tele15', Tele15), ('ars408', ARS408)]:
                if cfg[name]['enabled']:
                    self.sensors[name] = cls(cfg[name])
                    self.sensors[name].env = self.env
                    if name in ('pandar40p', 'tele15') and cfg.get('vehicle_materials', True):
                        self.sensors[name].retro_hook = self._vehicle_retro
        phase = {'pandar40p': 0.0, 'tele15': 0.03, 'ars408': 0.06}
        self.next_fire = {k: phase[k] for k in self.sensors}
        self.period = {k: 1.0 / cfg[k]['rate_hz'] for k in self.sensors}
        self.gnss_next = 0.0
        self.T_wb, self.s_b, self.t_b = self._ground_pose()
        # 운전자 인지: 환경·경광등 배율, 가시거리, 시야 가림(RGL 레이)
        self.traffic.notice_scale = notice_scale(self.env, self.light_on('warning'))
        self.traffic.visibility = self.env.visibility * 0.8
        self.traffic.los_fn = self._line_of_sight
        self._los_graph = None
        # 비콘 외형 (CAD 본체 bbox) — 충돌 판정
        v = np.concatenate([pv for pv, _ in load_robot_parts().values()])
        self.half_len = float(max(abs(v[:, 0].min()), v[:, 0].max()))
        self.half_wid = float(max(abs(v[:, 1].min()), v[:, 1].max()))
        self.damaged = False
        self.contact = None                     # 현재 접촉 중인 물체 이름
        self.events = []                        # 엔진 이벤트 (traffic 이벤트와 같은 형식)
        self.faults = cfg.get('faults', []) or []      # [{'sensor': 'pandar40p', 't0': 20, 't1': 30}]

    # ------------------------------------------------------------ RGL 씬
    def _build_rgl(self):
        self._ents, self._meshes = [], []
        for k, p in enumerate(self.parts):
            mesh = rgl.Mesh(p.v, p.f)
            self._meshes.append(mesh)
            self._ents.append(rgl.Entity(mesh, entity_id=entity_id(p.cls, k), laser_retro=p.retro))
        # 도로변 실사 소품 (Poly Haven, roadside.py): 같은 glTF 메시로 레이캐스트. 철망 판은 빼고 기둥만
        from . import roadside
        k = len(self.parts)
        for name, Ts in roadside.instances_by_name(self.model).items():
            cls, _sc, lidar = roadside.SPEC[name]
            if not lidar:
                continue
            mesh = rgl.Mesh(*roadside.mesh(name))
            self._meshes.append(mesh)
            for T in Ts:
                # 번호는 9000~9999 (객체 번호가 아님: 사고 차량·NPC 번호와 겹치지 않게, ID_SCALE 을 넘지 않게)
                e = rgl.Entity(mesh, entity_id=entity_id(cls, 9000 + k % 1000), laser_retro=scene.RETRO[cls])
                e.set_transform(T)
                self._ents.append(e)
                k += 1
        meshes = {}
        self.npc_entities = []
        self.trailer_entities = {}               # 슬롯 → (RGL 물체, 킹핀 x) — 세미 트레일러의 트레일러 (꺾임)
        for i, sp in enumerate(self.traffic.specs):
            tr = vehicles.trailer(sp.model) if sp.model else None
            if sp.key not in meshes:
                vf = vehicles.mesh(sp.model, sp.variant, with_trailer=False) if tr else \
                    scene.vehicle_mesh(sp.kind, sp.length, sp.width, sp.height, sp.model, sp.variant)
                meshes[sp.key] = rgl.Mesh(*vf)
                self._meshes.append(meshes[sp.key])
            if tr is not None:
                tk = ('trailer', sp.model)
                if tk not in meshes:
                    vs, fs, n = [], [], 0
                    for v, f, _t in tr['parts']:
                        vs.append(v)
                        fs.append(f + n)
                        n += len(v)
                    meshes[tk] = rgl.Mesh(np.concatenate(vs), np.concatenate(fs).astype(np.int32))
                    self._meshes.append(meshes[tk])
                self.trailer_entities[i] = (rgl.Entity(meshes[tk], entity_id=entity_id('trailer', i),
                                                       laser_retro=scene.RETRO['trailer']), tr['hitch_x'])
            self.npc_entities.append(rgl.Entity(meshes[sp.key], entity_id=entity_id('vehicle', i),
                                                laser_retro=scene.RETRO['vehicle']))
        self.npc_kind = {i: sp.kind for i, sp in enumerate(self.traffic.specs)}
        self.rng_refl = np.random.default_rng(7)
        self.npc_scale = None                    # (N,3) 차량 치수 배율 (학습 데이터 생성기만 씀)
        self._npc_T, self._art = None, None
        self.npc_label = np.array([scene.CLASS['truck' if sp.kind == 'truck' else 'bus' if sp.kind == 'bus' else 'vehicle']
                                   for sp in self.traffic.specs] or [scene.CLASS['vehicle']], np.uint32)
        self.accident = self.scn.accident_poses()
        for k, (sp, T) in enumerate(self.accident):
            mesh = rgl.Mesh(*scene.vehicle_mesh(sp.kind, sp.length, sp.width, sp.height, sp.model, sp.variant))
            self._meshes.append(mesh)
            cls = 'pedestrian' if sp.kind == 'pedestrian' else 'barrier' if sp.kind in PROP_KINDS else 'accident'  # 같은 목록 (번호 공유), 소품 = 도로 시설, 파편 = 사고
            e = rgl.Entity(mesh, entity_id=entity_id(cls, k), laser_retro=scene.RETRO[cls])
            e.set_transform(T)
            self._ents.append(e)
        ign = {n: self.cfg[n]['sensor_id'] for n in ('pandar40p', 'tele15', 'ars408')}
        self.robot_entities = []
        self.robot_entity_links = []
        for k, (name, link, v, f, _) in enumerate(self.robot_links):
            if name == 'pandar40p':
                # Pandar 하우징은 레이 원점을 감싸는 원통: '자기 무시' 엔티티가 움직이면 RGL v0.21 커널이
                # illegal memory access로 죽는 경우가 있어 제외 (다른 센서 시야를 가리지 않으므로 영향 없음)
                continue
            mesh = rgl.Mesh(v, f)
            self._meshes.append(mesh)
            self.robot_entities.append(rgl.Entity(mesh, entity_id=entity_id('robot', k),
                                                  laser_retro=scene.RETRO['robot'], ignored_by_sensor=ign.get(name)))
            self.robot_entity_links.append(link)

    def close(self):
        """RGL 객체 해제 (맵 재생성 시)."""
        with _RGL_LOCK:
            for s in self.sensors.values():
                s.graph.destroy()
            if self._los_graph is not None:
                self._los_graph.destroy()
            for e in self._ents + self.npc_entities + self.robot_entities + [t[0] for t in self.trailer_entities.values()]:
                e.destroy()
            for m in self._meshes:
                m.destroy()
        self.sensors = {}

    # ------------------------------------------------------------ 비콘
    def set_cmd(self, source, v, w):
        """source: 'ros' | 'key'. ROS 명령이 최근에 있으면 우선."""
        self.cmd[source] = (float(v), float(w), self.t)

    # ------------------------------------------------------------ 접이식 센서타워
    @property
    def mounts(self):
        """센서 → (frame_id, T_base_sensor) — 지금 센서타워 각도 기준"""
        return self.kin.mounts(self.mast_q)

    def set_mast(self, deploy, source='key'):
        """센서타워 펴기(True)/접기(False). source: 'ros' | 'key' | 'auto'"""
        if not self.kin.has_mast or self.damaged:
            return
        target = self.kin.q_dep if deploy else 0.0
        self.tower_auto_done = True
        if abs(target - self.mast_target) > 1e-9:
            self.mast_target = target
            self.mast_cmd_src = source
            self.events.append((self.t, 'mast', -1, f'센서타워 {"펴기" if deploy else "접기"} 시작 ({source})'))

    def odom_error(self):
        """휠 오도메트리 오차: (위치 [m], 방향 [rad]) — 시작 자세 기준 정답과 비교"""
        if self.x0 is None:
            return 0.0, 0.0
        c, s = np.cos(-self.yaw0), np.sin(-self.yaw0)
        dx, dy = self.x - self.x0, self.y - self.y0
        tx, ty = c * dx - s * dy, s * dx + c * dy
        dyaw = (self.odom.yaw - (self.yaw - self.yaw0) + np.pi) % (2 * np.pi) - np.pi
        return float(np.hypot(self.odom.x - tx, self.odom.y - ty)), float(dyaw)

    def lights(self):
        """비콘 조명 상태 {'red', 'blue', 'search'}: 시나리오 설정 + ROS 명령(있으면 우선) + 시각에 따른 점멸"""
        sp = self.scn.sp
        warn = self.light_on('warning')
        red = blue = False
        if warn and not self.damaged:
            hz = max(float(getattr(sp, 'flash_hz', 3.0)), 0.05)
            ph = (self.t * hz) % 1.0
            if sp.warning_pattern == 'steady':
                red = blue = True
            elif sp.warning_pattern == 'sync':
                red = blue = ph < 0.5
            else:
                red, blue = ph < 0.5, ph >= 0.5
        return {'red': bool(red), 'blue': bool(blue), 'search': bool(self.light_on('search') and not self.damaged)}

    def light_on(self, which):
        """조명이 켜져 있어야 하는지 (점멸 위상 무관): 'warning' | 'search'. 명령(ROS·버튼) > 시나리오 설정"""
        sp = self.scn.sp
        if self.light_cmd[which] is not None:
            return bool(self.light_cmd[which])
        if which == 'warning':
            return bool(sp.beacon_light)
        mode = sp.searchlight
        if mode in ('on', 'off'):
            return mode == 'on'
        env = self.env                          # 자동: 어둡거나(황혼·밤·터널) 짙은 안개
        return bool(env.time_of_day != 'day' or self.model.in_tunnel(self.s_b, margin=20)
                    or (env.weather == 'fog' and env.intensity > 0.4))

    def set_light(self, which, on):
        """조명 명령 (ROS·재생 바 버튼): which 'warning' | 'search', on True/False (None = 시나리오 설정대로)"""
        self.light_cmd[which] = on
        self._light_changed()

    def set_light_params(self, **kw):
        """실행 중 조명 설정 변경 (사이드바): beacon_light, warning_pattern, flash_hz, searchlight.
        바꾼 조명의 버튼·ROS 명령은 풀어서 새 설정이 바로 보이게 한다."""
        for k, v in kw.items():
            setattr(self.scn.sp, k, v)
            if k in ('beacon_light', 'warning_pattern', 'flash_hz'):
                self.light_cmd['warning'] = None
            elif k == 'searchlight':
                self.light_cmd['search'] = None
        self._light_changed()

    def _light_changed(self):
        # 경광등 켜짐은 운전자 인지 거리에 영향 (밤에 끄면 늦게 봄)
        self.traffic.notice_scale = notice_scale(self.env, self.light_on('warning'))

    @property
    def mast_frac(self):
        return 1.0 if not self.kin.has_mast else self.mast_q / max(self.kin.q_dep, 1e-9)

    def _step_mast(self, dt):
        if not self.tower_auto_done and self.scn.sp.tower_auto and self.t >= self.scn.sp.tower_deploy_at:
            self.set_mast(True, 'auto')
        if self.mast_q == self.mast_target:
            return
        d = self.mast_target - self.mast_q
        step = self.kin.rate * dt
        self.mast_q = self.mast_target if abs(d) <= step * (1 + 1e-6) else self.mast_q + np.sign(d) * step
        if self.mast_q == self.mast_target:
            self.events.append((self.t, 'mast', -1, '센서타워 ' + ('펴짐 — 작업 자세' if self.mast_q > 0 else '접힘')))

    # ------------------------------------------------------------ 충돌 / 파손 / 고장 / 시야
    def _faulted(self, name):
        return any(f.get('sensor') == name and f.get('t0', 0) <= self.t < f.get('t1', 1e9) for f in self.faults)

    def _footprint(self, x, y, yaw):
        c, s = np.cos(yaw), np.sin(yaw)
        hl, hw = self.half_len, self.half_wid
        return np.array([[x + c * dx - s * dy, y + s * dx + c * dy] for dx, dy in
                         [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)]])

    @staticmethod
    def _obb_overlap(A, B):
        """2D 볼록 사각형 SAT 겹침 판정."""
        for P in (A, B):
            for k in range(4):
                e = P[(k + 1) % 4] - P[k]
                n = np.array([-e[1], e[0]])
                pa, pb = A @ n, B @ n
                if pa.max() < pb.min() or pb.max() < pa.min():
                    return False
        return True

    def _veh_rect(self, sp, T):
        ex, ey = T[:2, 0] / max(np.linalg.norm(T[:2, 0]), 1e-9), T[:2, 1] / max(np.linalg.norm(T[:2, 1]), 1e-9)
        c = T[:2, 3]
        hl, hw = sp.length / 2, sp.width / 2
        return np.array([c + ex * dx + ey * dy for dx, dy in [(hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw)]])

    def _collides(self, x, y, yaw):
        """비콘 외형이 노변 구조물/차량과 겹치면 그 이름, 아니면 None."""
        m = self.model
        R = self._footprint(x, y, yaw)
        ts = np.array([m.project(px, py)[1] for px, py in R])
        s_c, _ = m.project(x, y)
        bh = m.params.barrier_half
        if (np.sign(ts) != np.sign(ts[0])).any() or np.abs(ts).min() < bh:
            return '터널 벽' if m.in_tunnel(s_c) else '중앙분리대'
        outer = m.edge_t + 0.3 if m.in_tunnel(s_c) else m.guardrail_t - 0.05
        if np.abs(ts).max() > outer:
            return '터널 벽' if m.in_tunnel(s_c) else '가드레일'
        for sp, T in self.accident:
            if np.linalg.norm(T[:2, 3] - [x, y]) < 8 and self._obb_overlap(R, self._veh_rect(sp, T)):
                return '보행자' if sp.kind == 'pedestrian' else '라바콘·공사 장비' if sp.kind in PROP_KINDS else '사고 파편' if sp.kind in DEBRIS_KINDS else '사고 차량'
        Ts, _ = self.traffic.poses_at(self.t)
        near = np.nonzero(self.traffic.active & (np.linalg.norm(Ts[:, :2, 3] - [x, y], axis=1) < 12))[0]
        for i in near:
            if self._obb_overlap(R, self._veh_rect(self.traffic.specs[i], Ts[i])):
                return '차량'
        return None

    def _on_beacon_hit(self, t, i, v_hit):
        """차량이 비콘을 추돌 → 비콘이 차량 진행 방향으로 밀려나고 파손(이후 명령 무시)."""
        self.damaged = True
        T = self.traffic.poses_at(self.t)[0][i]
        d = float(min(0.45 * v_hit, 25.0))
        dirv = T[:2, 0] / max(np.linalg.norm(T[:2, 0]), 1e-9)
        x, y = self.x + dirv[0] * d, self.y + dirv[1] * d
        s_, t_ = self.model.project(x, y)
        lim = self.model.edge_t - 0.2
        t_ = float(np.clip(abs(t_), self.model.params.barrier_half + 0.5, lim)) * np.sign(t_ or 1)
        p = self.model.point(s_, t_)
        self.x, self.y = float(p[0]), float(p[1])
        self.yaw += float(np.random.default_rng(int(t * 1000)).uniform(-1.6, 1.6))
        self.v = self.w = 0.0
        self.T_wb, self.s_b, self.t_b = self._ground_pose()
        self.events.append((self.t, 'beacon_damaged', int(i),
                            f'비콘 파손: 차량 {v_hit * 3.6:.0f} km/h 추돌, {d:.0f} m 밀려남 (이후 명령 무시)'))

    def _line_of_sight(self, eyes, target):
        """RGL 레이로 눈 → 비콘 사이 가림 판정. 비콘 자체 히트(목표 0.8 m 이내)는 보이는 것으로."""
        d = target[None, :] - eyes
        dist = np.linalg.norm(d, axis=1)
        az = np.arctan2(d[:, 1], d[:, 0])
        el = np.arcsin(np.clip(d[:, 2] / np.maximum(dist, 1e-6), -1, 1))
        rays = rgl.ray_poses_from_angles(az, el)
        rays[:, :3, 3] = eyes
        ranges = np.c_[np.full(len(dist), 0.05), np.maximum(dist - 0.8, 0.1)]
        with _RGL_LOCK:
            if self._los_graph is None:
                self._los_graph = rgl.RaycastGraph(rays, ranges, [rgl.RAY_IDX_U32, rgl.DISTANCE_F32], 1004)
            else:
                self._los_graph.set_rays(rays, ranges)
            o = self._los_graph.run(np.eye(4))
        vis = np.ones(len(eyes), bool)
        vis[o[rgl.RAY_IDX_U32]] = False
        return vis

    def _ground_pose(self):
        s, t = self.model.project(self.x, self.y)
        Ts = self.model.pose(s, t)
        fz = Ts[:3, 2]
        h = np.array([np.cos(self.yaw), np.sin(self.yaw), 0.0])
        fx = h - fz * (h @ fz)
        fx /= np.linalg.norm(fx)
        T = np.eye(4)
        T[:3, 0], T[:3, 1], T[:3, 2] = fx, np.cross(fz, fx), fz
        T[:3, 3] = [self.x, self.y, Ts[2, 3]]
        return T, s, t

    def _sensor_velocity(self, T_bs):
        r = T_bs[:3, 3]
        v_b = np.array([self.v, 0, 0]) + np.cross([0, 0, self.w], r)
        R = T_bs[:3, :3].T
        return R @ v_b, R @ np.array([0, 0, self.w])

    # ------------------------------------------------------------ 스텝
    def step(self):
        dt = self.DT
        self.t += dt
        self.tick += 1
        rv, rw, rt = self.cmd['ros']
        kv, kw, kt = self.cmd['key']
        if self.t - rt <= self.cmd_timeout:
            v, w, self.cmd_src = rv, rw, '/cmd_vel'
        elif self.t - kt <= self.cmd_timeout:
            v, w, self.cmd_src = kv, kw, '키보드'
        else:
            v, w, self.cmd_src = 0.0, 0.0, '-'
        if self.damaged:
            v, w, self.cmd_src = 0.0, 0.0, '파손'
        elif (self.cmd_src == '/cmd_vel' and self.drive.p.wait_tower_up and self.kin.has_mast
              and self.mast_q < self.kin.q_dep - 1e-6):
            v, w, self.cmd_src = 0.0, 0.0, '/cmd_vel (타워 펴짐 대기)'     # 실기 AUTO: 타워가 다 펴진 뒤 주행
        v = float(np.clip(v, -self.max_v, self.max_v))
        w = float(np.clip(w, -self.max_w, self.max_w))
        with self.lock:
            self.v, self.w = self.drive.step(dt, v, w)          # 모터 응답·스키드 스티어·미끄럼
            ny = self.yaw + self.w * dt
            nx = self.x + self.v * np.cos(ny) * dt
            ny_ = self.y + self.v * np.sin(ny) * dt
            hit = self._collides(nx, ny_, ny) if (self.v or self.w) else None
            if hit is None:
                self.x, self.y, self.yaw = nx, ny_, ny
                self.contact = None
            else:                                # 막힘: 이동하지 않음
                if hit != self.contact:
                    self.events.append((self.t, 'beacon_contact', -1, f'비콘이 {hit}에 닿아 정지'))
                self.contact = hit
                self.v = self.w = 0.0
            self.T_wb, self.s_b, self.t_b = self._ground_pose()
            if not self.damaged:
                self._step_mast(dt)
            if self.tick % int(round(TrafficSim.DT / dt)) == 0:
                self.traffic.step(self.s_b, self.t_b)
                if self.traffic.beacon_hits and not self.damaged:
                    self._on_beacon_hit(*self.traffic.beacon_hits[0])
        fired = {}
        due = [k for k in self.sensors if self.t >= self.next_fire[k] - 1e-9]
        for k in [k for k in due if self._faulted(k)]:          # 고장 주입: 출력 없음
            self.next_fire[k] += self.period[k]
            due.remove(k)
        if due:
            with _RGL_LOCK:
                rgl.set_scene_time(int(self.t * 1e9) + 1_000_000_000)
                link_T = {}
                for e, link in zip(self.robot_entities, self.robot_entity_links):
                    if link not in link_T:
                        link_T[link] = self.T_wb @ self.kin.link_T(link, self.mast_q)
                    e.set_transform(link_T[link])
                with self.lock:
                    Ts, _ = self.traffic.poses_at(self.t)
                # 움직인 차량만 RGL 에 보낸다 (비활성 차량은 지하에 그대로 → 매번 200대 호출하던 것 제거)
                self._npc_T = Ts
                Mf = Ts[:, :3, :4].copy()
                if self.npc_scale is not None:                 # 학습 데이터 생성: 차량마다 치수 흔들기 (로컬 x·y·z 배율)
                    Mf[:, :3, :3] = Mf[:, :3, :3] * self.npc_scale[:, None, :]
                M = np.ascontiguousarray(Mf, dtype=np.float32)
                last = getattr(self, '_npc_last', None)
                changed = range(len(M)) if last is None or last.shape != M.shape else \
                    np.nonzero((M != last).any(axis=(1, 2)))[0]
                for i in changed:
                    self.npc_entities[i].set_mat(M[i])
                self._npc_last = M
                if self.trailer_entities:            # 트레일러: 트랙터 포즈 · 킹핀 이동 · 꺾임 회전
                    art = self.traffic.trailer_angle()
                    self._art = art
                    for i, (ent, hx) in self.trailer_entities.items():
                        T2 = (Ts[i] @ vehicles.hitch_T(hx, art[i]))[:3, :4].copy()
                        if self.npc_scale is not None:
                            T2[:3, :3] = T2[:3, :3] * self.npc_scale[i][None, :]
                        ent.set_mat(np.ascontiguousarray(T2, dtype=np.float32))
                for name in due:
                    self.next_fire[name] += self.period[name]
                    t0 = time.perf_counter()
                    fired[name] = self._fire(name)
                    self.stats.setdefault(name, []).append(time.perf_counter() - t0)
        if self.gnss.gp.enabled and self.t >= self.gnss_next - 1e-9:
            self.gnss_next += 1.0 / self.gnss.gp.rate_hz
            if not self._faulted('gnss'):
                T_ant = self.T_wb.copy()                    # 안테나 위치: 센서타워 위 GNSS (robot.yaml) 또는 base_link + antenna_xyz
                if 'gnss' in self.kin.sensors:
                    T_ant[:3, 3] = (self.T_wb @ self.kin.mount('gnss', self.mast_q)[1])[:3, 3]
                else:
                    T_ant[:3, 3] = self.T_wb[:3, :3] @ np.asarray(self.gnss.gp.antenna_xyz, float) + self.T_wb[:3, 3]
                fired['gnss'] = self.gnss.step(self.t, T_ant, self.s_b)
        # IMU (100 Hz), 휠 오도메트리 (엔코더 50 Hz)
        if self.imu.p.enabled and self.tick % self.imu_every == 0:
            r = self.imu.step(self.imu_every * dt, self.T_wb)
            if r is not None:
                fired['imu'] = {'t': self.t, 'gyro': r[0], 'acc': r[1], 'frame': self.imu.p.frame_id}
        if self.tick % self.odom_every == 0:
            if self.x0 is None:
                self.x0, self.y0, self.yaw0 = self.x, self.y, self.yaw
            o = self.odom.update(self.odom_every * dt)
            d = self.drive
            fired['wheel'] = {'t': self.t, 'x': o.x, 'y': o.y, 'yaw': o.yaw, 'v': o.v, 'w': o.w,
                              'wheel_pos': d.wheel_pos.copy(), 'wheel_vel': d.wheel_v / d.r,
                              'counts': d.encoder_int32(), 'rpm': d.motor_rpm(), 'odom_err': self.odom_error()}
        ev = self.traffic.events[self.n_events:] + self.events
        self.n_events = len(self.traffic.events)
        self.events = []
        with self.lock:
            self.latest.update(fired)
            self.new_events += ev
        return fired, ev

    def _vehicle_retro(self, xyz_s, eid, retro, T_ws):
        """차량에 맞은 점의 반사율을 부위·도장색별로 (veh_refl). xyz_s: 센서 좌표. → (반사율, 버릴 점)"""
        from . import veh_refl
        from .sensors import ID_SCALE
        retro = np.array(retro, np.float64)
        drop = np.zeros(len(retro), bool)
        cls, inst = eid // ID_SCALE, eid % ID_SCALE
        C = scene.CLASS
        hit = np.isin(cls, [C['vehicle'], C['trailer'], C['accident']])
        if not hit.any() or self._npc_T is None:
            return retro, drop
        pw = xyz_s[hit] @ T_ws[:3, :3].T + T_ws[:3, 3]
        ch, ih = cls[hit], inst[hit]
        r_h, d_h = retro[hit], drop[hit]
        for c, i in set(zip(ch.tolist(), ih.tolist())):
            if c == C['accident']:
                if i >= len(self.accident):
                    continue
                sp, T = self.accident[i]
                key, sc = ('car', sp.model, sp.variant), np.ones(3)
            else:
                if i >= len(self.traffic.specs):
                    continue
                sp = self.traffic.specs[i]
                T = self._npc_T[i]
                sc = self.npc_scale[i] if self.npc_scale is not None else np.ones(3)
                if c == C['trailer']:
                    if i not in self.trailer_entities or self._art is None:
                        continue
                    T = T @ vehicles.hitch_T(self.trailer_entities[i][1], self._art[i])
                    key = ('trailer', sp.model, 0)
                else:
                    key = ('car', sp.model, sp.variant)
            if not sp.model or sp.kind == 'pedestrian':
                continue
            m = (ch == c) & (ih == i)
            loc = (pw[m] - T[:3, 3]) @ T[:3, :3] / sc
            cargo = vehicles.MODELS[sp.model].cargo_color if sp.model in vehicles.MODELS else None
            r, d = veh_refl.apply(loc, key, sp.color, cargo, r_h[m], self.rng_refl)
            r_h[m], d_h[m] = r, d
        retro[hit], drop[hit] = r_h, d_h
        return retro, drop

    def _fire(self, name):
        frame, T_bs = self.kin.mount(name, self.mast_q)
        T_ws = self.T_wb @ T_bs
        lv, av = self._sensor_velocity(T_bs)
        out = {'t': self.t, 'frame': frame, 'T_ws': T_ws, 'T_wb': self.T_wb.copy()}
        s = self.sensors[name]
        if name == 'pandar40p':
            out['points'], out['gt'] = s.run(T_ws)        # 속도 필드 미사용 → 센서 속도 전달 안 함 (RGL 오류 회피)
            g = out['gt']                                   # 주행 차량 라벨을 차종으로: 승용 8, 트럭 14, 버스 15
            vm = g['label'] == scene.CLASS['vehicle']
            if vm.any():
                g['label'][vm] = self.npc_label[np.minimum(g['instance'][vm], len(self.npc_label) - 1)]
        elif name == 'tele15':
            out['points'] = s.run(T_ws, int(self.t * 1e9) + 1_000_000_000)
        elif name == 'ars408':
            c = s.run(T_ws, lv, av, self.npc_kind)
            out['clusters'] = c
            out['scan'] = s.scan
            out['tracks'] = self._radar_tracks(c, T_ws, lv)
        return out

    def _radar_tracks(self, c, T_ws, sensor_lv):
        """클러스터가 잡힌 차량/사고 차량 → 객체 목록 (센서 좌표, 상대속도는 정답)."""
        R_sw = T_ws[:3, :3].T
        _, vel = self.traffic.poses_at(self.t)
        tracks = []
        for cls_name in ('vehicle', 'accident', 'pedestrian'):
            veh = c[c['label'] == scene.CLASS[cls_name]]
            for inst in np.unique(veh['instance']):
                cl = veh[veh['instance'] == inst]
                p = cl[np.argmin(cl['distance'])]
                if cls_name == 'vehicle':
                    sp, v_w, oid = self.traffic.specs[int(inst)], vel[int(inst)], int(inst)
                else:
                    if int(inst) >= len(self.accident):         # 도로 낙하물 (roadside, 번호 9000~): 객체 목록 아님
                        continue
                    sp, v_w, oid = self.accident[int(inst)][0], np.zeros(3), 1000 + int(inst)
                v_rel = R_sw @ v_w - sensor_lv
                tracks.append({'id': oid, 'x': float(p['x']), 'y': float(p['y']), 'vx': float(v_rel[0]),
                               'vy': float(v_rel[1]), 'dist': float(p['distance']), 'spec': sp})
        return tracks

    # ------------------------------------------------------------ 조회
    def snapshot(self):
        """GUI용 상태 묶음 (복사본)."""
        tr = self.traffic
        with self.lock:
            latest = dict(self.latest)
            ev, self.new_events = self.new_events, []
            Ts, vel = tr.poses_at(self.t)
            snap = {
            't': self.t, 'T_wb': self.T_wb.copy(), 'v': self.v, 'w': self.w, 'cmd_src': self.cmd_src,
            'damaged': self.damaged, 'contact': self.contact,
            'mast_q': self.mast_q, 'mast_target': self.mast_target, 'mast_frac': self.mast_frac,
            'lights': self.lights(),
            's_b': self.s_b, 't_b': self.t_b,
            'traffic_T': Ts, 'traffic_vel': vel, 'active': tr.active.copy(), 'crashed': tr.crashed.copy(),
            'noticed': tr.noticed.copy(), 'scc': tr.scc.copy(), 'scc_target': tr.scc_target.copy(),
            'scc_lock': tr.scc_lock.copy(), 'beh': tr.beh.copy(), 'counts': dict(tr.counts),
            'lamp': tr.lamp_bits(self.t), 'trailer_art': tr.trailer_angle(),
            'sensors': latest, 'events': ev,
            }
        return snap

    def take_stats(self):
        s = {k: 1e3 * float(np.mean(v)) for k, v in self.stats.items() if v}
        self.stats = {}
        return s


class EngineThread(threading.Thread):
    """실시간(×rtf) 페이싱으로 엔진을 돌리는 스레드. on_step(engine, fired, events) 콜백(ROS 발행 등)."""

    def __init__(self, engine, rtf=1.0, on_step=None):
        super().__init__(daemon=True)
        self.engine, self.rtf, self.on_step = engine, rtf, on_step
        self.running = True
        self.paused = False
        self.wall_t0 = None
        self.sim_t0 = 0.0
        self.measured_rtf = 0.0
        self.stop_at = None           # 이 시뮬레이션 시각이 되면 스스로 일시정지 (시험 시간)

    def run(self):
        e = self.engine
        self.wall_t0, self.sim_t0 = time.perf_counter(), e.t
        last_meas = (self.wall_t0, e.t)
        while self.running:
            if self.paused:
                time.sleep(0.02)
                self.wall_t0, self.sim_t0 = time.perf_counter(), e.t
                continue
            target = self.wall_t0 + (e.t + e.DT - self.sim_t0) / max(self.rtf, 1e-3)
            now = time.perf_counter()
            if target > now:
                time.sleep(min(target - now, 0.01))
                continue
            if now - target > 0.5:                     # 너무 밀리면 기준 재설정 (실시간 불가)
                self.wall_t0, self.sim_t0 = now, e.t
            if self.stop_at is not None and e.t >= self.stop_at - 1e-9:
                self.paused = True
                continue
            fired, ev = e.step()
            if self.on_step is not None:
                try:
                    self.on_step(e, fired, ev)
                except Exception as ex:    # noqa: BLE001  종료 중 ROS 발행 실패 등 → 스레드는 계속/정상 종료
                    if not self.running:
                        break
                    if not getattr(self, '_warned', False):
                        self._warned = True
                        print(f'[EngineThread] on_step 오류: {ex}', flush=True)
            if now - last_meas[0] > 1.0:
                self.measured_rtf = (e.t - last_meas[1]) / (now - last_meas[0])
                last_meas = (now, e.t)

    def set_rtf(self, rtf):
        self.wall_t0, self.sim_t0 = time.perf_counter(), self.engine.t
        self.rtf = rtf

    def stop(self):
        self.running = False
        self.join(timeout=5.0)     # 스텝 하나(라이다 여러 대)가 길 수 있다 — 살아 있는 채 RGL 해제·종료하지 않게
