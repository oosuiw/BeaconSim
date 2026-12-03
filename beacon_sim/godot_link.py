"""Godot 렌더러 연동 (카메라 시제품).

파이썬 엔진(도로·교통·시나리오)은 그대로 두고, 카메라 영상만 Godot 4 (Forward+)로 그린다.
  1) export_scene(): 정적 장면(맵·비콘) → static.glb (맵마다 한 번), 차량 원형 → vehicles.glb, 광원·카메라·환경 → scene.json
  2) GodotLink: Godot 프로세스 실행, 프레임마다 상태(카메라·비콘·차량 포즈)를 UDP JSON 으로 보내고
     캡처 요청 시 Godot 이 PNG 를 쓰면 응답을 받는다.
좌표: map(X 동, Y 북, Z 위) → glTF/Godot(x=X, y=Z, z=-Y), 원점은 맵 시작점으로 옮겨 float 정밀도 확보.
"""
import json
import os
import socket
import struct
import subprocess
import time

import numpy as np

from . import scene
from .common import ROOT, T_CAMLINK_OPTICAL, sensor_mounts

C = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)     # map → godot 기저
D_CAM = np.diag([1.0, -1.0, -1.0])                           # Godot 카메라 로컬 → 광학 프레임
GODOT_DIR = os.path.join(ROOT, 'godot')
SMOOTH = {'road', 'terrain', 'lane_white', 'lane_yellow'}      # 위를 향하는 면: 방향 통일 + 부드러운 법선


def godot_bin():
    from .common import USER_DIR
    for p in (os.environ.get('BEACONSIM_GODOT', ''), os.path.join(ROOT, 'third_party', 'godot'),
              os.path.join(USER_DIR, 'godot')):
        if os.path.isfile(p) and os.access(p, os.X_OK):
            return p
        if os.path.isdir(p):
            for f in sorted(os.listdir(p), reverse=True):
                if f.startswith('Godot_v4') and f.endswith('x86_64'):
                    return os.path.join(p, f)
    raise FileNotFoundError('Godot 4 실행 파일 없음: third_party/godot/ 또는 ~/.config/beaconsim/godot/ 에 '
                            'Godot_v4.x_linux.x86_64 를 두거나 BEACONSIM_GODOT 환경변수로 지정')


# ---------------------------------------------------------------- 좌표 변환
def to_g(p, origin):
    return (np.asarray(p, float) - origin) @ C.T


def xform_g(T, origin, cam=False):
    """map 4x4 → Godot Transform3D (행 우선 3x4 → 12개 실수)."""
    R = C @ T[:3, :3] @ (D_CAM if cam else np.eye(3)) @ (np.eye(3) if cam else C.T)
    o = C @ (T[:3, 3] - origin)
    return [round(float(x), 5) for x in np.c_[R, o].ravel()]


# ---------------------------------------------------------------- glb 쓰기 (외부 라이브러리 없이)
def _normals(v, f, smooth):
    if not smooth:                              # 면마다 정점 복제 → 평면 셰이딩
        tri = v[f]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
        return tri.reshape(-1, 3), np.repeat(n, 3, 0), np.arange(len(f) * 3, dtype=np.uint32).reshape(-1, 3)
    f = f.copy()
    fn = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    down = fn[:, 1] < 0                          # Godot y = 위. 아래를 향한 면은 감는 방향 뒤집기
    f[down] = f[down][:, ::-1]
    fn[down] *= -1
    n = np.zeros_like(v)
    for k in range(3):
        np.add.at(n, f[:, k], fn)
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    return v, n, f.astype(np.uint32)


class Glb:
    def __init__(self):
        self.bin = bytearray()
        self.views, self.acc, self.meshes, self.nodes, self.mats = [], [], [], [], []
        self.mat_idx = {}

    def _view(self, arr, target):
        while len(self.bin) % 4:
            self.bin.append(0)
        off = len(self.bin)
        b = arr.tobytes()
        self.bin += b
        self.views.append({'buffer': 0, 'byteOffset': off, 'byteLength': len(b), 'target': target})
        return len(self.views) - 1

    def material(self, name, color):
        if name not in self.mat_idx:
            self.mat_idx[name] = len(self.mats)
            self.mats.append({'name': name, 'pbrMetallicRoughness': {
                'baseColorFactor': [float(c) ** 2.2 for c in color[:3]] + [1.0],    # glTF 는 선형 색공간
                'metallicFactor': 0.0, 'roughnessFactor': 0.8}, 'doubleSided': True})
        return self.mat_idx[name]

    def mesh(self, name, v, f, mat_name, color, smooth=False):
        """v: Godot 좌표 정점. → mesh index"""
        v, n, idx = _normals(np.asarray(v, np.float32), np.asarray(f, np.int64), smooth)
        v, n = v.astype(np.float32), n.astype(np.float32)
        a0 = len(self.acc)
        self.acc.append({'bufferView': self._view(v, 34962), 'componentType': 5126, 'count': len(v), 'type': 'VEC3',
                         'min': v.min(0).tolist(), 'max': v.max(0).tolist()})
        self.acc.append({'bufferView': self._view(n, 34962), 'componentType': 5126, 'count': len(n), 'type': 'VEC3'})
        self.acc.append({'bufferView': self._view(idx.ravel().astype(np.uint32), 34963), 'componentType': 5125,
                         'count': int(idx.size), 'type': 'SCALAR'})
        self.meshes.append({'name': name, 'primitives': [{'attributes': {'POSITION': a0, 'NORMAL': a0 + 1},
                                                           'indices': a0 + 2, 'material': self.material(mat_name, color)}]})
        return len(self.meshes) - 1

    def node(self, name, mesh=None, children=None, translation=None):
        """translation: map(ROS) 좌표 [x, y, z] → Godot 로 바꿔 넣음"""
        nd = {'name': name}
        if translation is not None:
            nd['translation'] = [float(x) for x in C @ np.asarray(translation, float)]
        if mesh is not None:
            nd['mesh'] = mesh
        if children:
            nd['children'] = children
        self.nodes.append(nd)
        return len(self.nodes) - 1

    def write(self, path, roots):
        while len(self.bin) % 4:
            self.bin.append(0)
        doc = {'asset': {'version': '2.0', 'generator': 'BeaconSim'}, 'scene': 0, 'scenes': [{'nodes': roots}],
               'nodes': self.nodes, 'meshes': self.meshes, 'materials': self.mats, 'accessors': self.acc,
               'bufferViews': self.views, 'buffers': [{'byteLength': len(self.bin)}]}
        js = json.dumps(doc, separators=(',', ':')).encode()
        js += b' ' * ((4 - len(js) % 4) % 4)
        with open(path, 'wb') as fh:
            fh.write(struct.pack('<III', 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(self.bin)))
            fh.write(struct.pack('<II', len(js), 0x4E4F534A) + js)
            fh.write(struct.pack('<II', len(self.bin), 0x004E4942) + bytes(self.bin))


def _vkey(spec):
    return f'{spec.kind}_{spec.model}_{spec.variant}_{spec.length:.2f}_{spec.width:.2f}_{spec.height:.2f}'


def _tail_z(sp):
    """후미등 높이 (야간 뒤 노면 붉은 반사광 위치)"""
    if not sp.model:
        return 0.7
    from . import vehicles
    L = vehicles.trailer(sp.model)
    if L is not None:
        return 0.9
    t = vehicles.build(sp.model, sp.variant)[1]['tail']
    return 0.5 * (t[0] + t[1])


def _gi_mode(eng):
    want = str(getattr(getattr(eng, 'env_params', None), 'gi', 'random'))
    if want in ('off', 'ssil', 'sdfgi'):
        return want
    seed = int(eng.env.seed) if eng.env.seed >= 0 else 0
    return 'sdfgi' if np.random.default_rng(seed * 53 + 11).random() < 0.4 else 'ssil'


def export_scene(eng, out_dir, cam_cfg, Wr, Hr, fy, static_path=None, static_id=None, terrain_future=None):
    """엔진의 현재 맵·시나리오 → 정적 장면 glb (맵·비콘) + out_dir/vehicles.glb (차량 원형) + out_dir/scene.json.
    static_path 를 주면 그 파일이 이미 있을 때 다시 쓰지 않는다 (같은 맵으로 재시작 → Godot 도 정적 장면을 재사용).
    terrain_future: 지형 높이맵(terrain3d.build)을 미리 다른 스레드에서 돌리고 있으면 그 결과를 씀.
    반환: (정적 glb, json 경로, origin)."""
    os.makedirs(out_dir, exist_ok=True)
    m = eng.model
    origin = np.array(m.point(0.0, 0.0), float)
    if static_path is None:
        static_path = os.path.join(out_dir, 'static.glb')
        static_id = static_id or f'{out_dir}:{os.getpid()}'
        write_static = True
    else:
        write_static = not os.path.exists(static_path)
    if write_static:
        import shutil
        if terrain_future is None:
            shutil.rmtree(static_path + '.t3d', ignore_errors=True)      # 지형 높이맵 캐시도 새로
        g = Glb()
        roots = []
        # 정적 장면: (클래스, 색)별 합치기 — 도색 밝기 편차·보수 패치처럼 같은 클래스라도 색이 다른 파트를 살림.
        #   노드 이름 static_<클래스>[__<번호>] (Godot 쪽은 '__' 앞을 클래스로 읽음)
        by_cls = {}
        for p in eng.parts:
            key = (p.cls, tuple(round(float(c), 3) for c in (p.color or (0.5, 0.5, 0.5))), p.name in ('terrain_cover', 'overpass_embankment'))
            by_cls.setdefault(key, []).append(p)
        seen = {}
        for (cls, _, is_cover), ps in by_cls.items():
            vs, fs, n0 = [], [], 0
            for p in ps:
                vs.append(to_g(p.v, origin))
                fs.append(p.f + n0)
                n0 += len(p.v)
            k = seen.get(cls, 0)
            seen[cls] = k + 1
            nm = cls if k == 0 else f'{cls}__{k}'
            if is_cover:                               # 터널 덮개 산·육교 성토 사면 (Terrain3D 를 써도 보임): static_terrain__cover
                nm = f'{cls}__cover'
            mi = g.mesh(nm, np.concatenate(vs), np.concatenate(fs), nm, ps[0].color, smooth=cls in SMOOTH)
            roots.append(g.node(f'static_{nm}', mi))
        # 비콘 부품: 링크별 노드 (robot / link_mast / link_crank ...), 상태 메시지의 링크 변환으로 접히고 펴진다
        from .robot_model import load_robot_links
        parts, _, meta = load_robot_links()
        rk, by_link = [], {}
        for name, link, v, f, col in parts:
            if name == 'camera' and not meta:          # 예전 모델: 카메라 하우징이 자기 시야를 가림
                continue
            node = g.node(f'robot_{name}', g.mesh(f'robot_{name}', np.asarray(v) @ C.T, f, f'robot_{name}', col))
            if link == 'base':
                rk.append(node)
            else:
                by_link.setdefault(link, []).append(node)
        for link, nodes in by_link.items():
            rk.append(g.node(f'link_{link}', None, nodes))
        roots.append(g.node('robot', None, rk))
        tmp = static_path + '.tmp'
        g.write(tmp, roots)
        os.replace(tmp, static_path)
    g = Glb()
    roots = []
    # 차량 원형 (차체 + 부품 + 등화), 로컬 좌표 → Godot 기저. 세미 트레일러는 자식 'trailer' 노드(킹핀 위치)가 꺾인다
    from . import vehicles
    protos, proto_idx = [], {}
    specs = list(eng.traffic.specs) + [sp for sp, _ in eng.accident]

    def part_nodes(pi, parts, model, pre=''):
        body, kids = None, []
        for v, f, tag in parts:
            if tag == 'body' and body is None and not pre:
                body = g.mesh(f'veh_{pi}', v @ C.T, f, 'vehicle', (0.6, 0.6, 0.6))
                continue
            col = vehicles.MODELS[model].cargo_color if tag == 'cargo' else (0.1, 0.1, 0.1)
            kids.append(g.node(f'part_{tag}', g.mesh(f'veh_{pi}_{pre}{tag}', v @ C.T, f,
                                                     f'veh_{tag}_{model}' if tag == 'cargo' else f'veh_{tag}', col)))
        return body, kids

    def lamp_nodes(pi, lamps, pre=''):
        return [g.node(f'lamp_{kind}_{j}', g.mesh(f'lamp_{pi}_{pre}{j}', lv @ C.T, lf, f'lamp_{kind}', col))
                for j, (lv, lf, col, kind) in enumerate(lamps)]

    for sp in specs:
        k = _vkey(sp)
        if k in proto_idx:
            continue
        pi = proto_idx[k] = len(protos)
        head_z, hitch = 0.7, None
        if sp.model:                            # 차종별 부품: 차체(도색) + 유리·타이어·휠·검은 플라스틱·적재함·적재물
            parts, _ = vehicles.build(sp.model, sp.variant)
            body, kids = part_nodes(pi, parts, sp.model)
            kids += lamp_nodes(pi, vehicles.lamps(sp.model, sp.variant, kinds=True))
            head_z = vehicles.head_z(sp.model)
            tr = vehicles.trailer(sp.model)
            if tr is not None:                  # 트레일러: 킹핀 위치 노드 아래 (Godot 에서 y 축 회전 = 꺾임)
                _, tk = part_nodes(pi, tr['parts'], sp.model, 'tr_')
                tk += lamp_nodes(pi, tr['lamps'], 'tr_')
                hitch = float(tr['hitch_x'])
                kids.append(g.node('trailer', None, tk, translation=[hitch, 0.0, 0.0]))
        elif sp.kind == 'pedestrian' and __import__('beacon_sim.humans', fromlist=['x']).available():
            from . import humans                # 사람: 재질별 부품 (색은 모델 그대로, 일반 남성 셔츠만 사람마다)
            body, kids = None, []
            for j, (v, f, col, mn) in enumerate(humans.parts(sp.variant, sp.height)):
                kids.append(g.node(f'ppart_{mn}_{j}', g.mesh(f'ped_{pi}_{j}', v @ C.T, f, f'ped_{mn}_{j}', col)))
        else:
            v, f = scene.vehicle_mesh(sp.kind, sp.length, sp.width, sp.height)
            body = g.mesh(f'veh_{pi}', v @ C.T, f, 'vehicle', (0.6, 0.6, 0.6))
            kids = lamp_nodes(pi, [(lv, lf, col, 'head' if col[2] > 0.5 else 'tail')
                                   for lv, lf, col in scene.vehicle_lamps(sp.kind, sp.length, sp.width, sp.height)])
        roots.append(g.node(f'proto_{pi}', body, kids))
        protos.append({'key': k, 'kind': sp.kind, 'model': sp.model, 'length': sp.length, 'width': sp.width,
                       'height': sp.height, 'head_z': round(float(head_z), 3), 'hitch': hitch,
                       'tail_z': round(float(_tail_z(sp)), 3),
                       'cargo_color': list(vehicles.MODELS[sp.model].cargo_color) if sp.model else None})
    vglb = os.path.join(out_dir, 'vehicles.glb')
    g.write(vglb, roots)
    # 광원: 가로등(야간), 터널등(항상)
    sl_P, sl_s = scene.street_lights(m, with_s=True)
    street = [to_g(p, origin).round(3).tolist() for p in sl_P]
    street_on = scene.street_lights_on(m, sl_s, eng.env, int(eng.scn.sp.seed)).tolist()
    tunnel = []
    for a, b in m.tunnels:
        for s in np.arange(a + 6.0, b - 3.0, 12.0):
            for t in (-m.edge_t * 0.55, m.edge_t * 0.55):
                tunnel.append(to_g(m.point(s, t, scene.TUNNEL_WALL_H + 1.5), origin).round(3).tolist())
    env = eng.env
    info = {
        'static_glb': os.path.abspath(static_path), 'static_id': static_id or os.path.abspath(static_path),
        'vehicles_glb': os.path.abspath(vglb),
        'origin': origin.tolist(),
        'camera': {'width': Wr, 'height': Hr, 'vfov_deg': float(np.degrees(2 * np.arctan(Hr / 2.0 / fy))),
                   'near': cam_cfg['near'], 'far': cam_cfg['far']},
        'protos': protos,
        'slots': [proto_idx[_vkey(sp)] for sp in eng.traffic.specs],
        'slot_colors': [list(map(float, sp.color)) for sp in eng.traffic.specs],
        'slot_style': [[int(sp.rim), float(sp.tint)] for sp in eng.traffic.specs],          # 휠 색 번호, 선팅 밝기
        'rims': [list(c) for c in vehicles.RIMS],
        'accident': [{'proto': proto_idx[_vkey(sp)], 'color': list(map(float, sp.color)), 'T': xform_g(T, origin),
                      'style': [int(sp.rim), float(sp.tint)],
                      'ped': sp.kind == 'pedestrian'} for sp, T in eng.accident],
        'street_lights': street, 'street_on': street_on, 'tunnel_lights': tunnel,
        'beacon_lights': beacon_lights_g(eng),
        'env': {'time_of_day': env.time_of_day, 'weather': env.weather, 'intensity': env.intensity,
                'visibility': env.visibility, 'fog_dist': env.fog_dist, 'wet': env.wet,
                'street_lights': env.street_lights, 'lamps': env.lamps, 'moon': env.moon, 'sky_glow': env.sky_glow,
                'ambient': env.ambient, 'sun_elev': env.sun_elev, 'sun_color': list(env.sun_color),
                'sky_energy': env.sky_energy, 'lamp_color': list(env.lamp_color), 'lamp_type': env.lamp_type,
                'gi': _gi_mode(eng)},
    }
    info['road_tex'] = road_texture(m)
    info['struct_tex'] = structure_textures(m)
    from . import roadside
    rs = []
    for name, Ts in roadside.instances_by_name(m).items():
        k = roadside.SPEC[name][1]
        xs = []
        for T in Ts:
            T2 = T.copy()
            T2[:3, :3] = T2[:3, :3] * k
            xs.append(xform_g(T2, origin))
        rs.append({'name': name, 'gltf': os.path.abspath(roadside.path(name)), 'xf': xs, 'cls': roadside.SPEC[name][0]})
    info['roadside'] = rs
    from . import decals
    dl = []
    for d in decals.map_decals(m) + decals.accident_decals(m, eng.scn) + decals.puddle_decals(m, eng.env, eng.env.seed):
        T = d['T']
        if 'skid' in os.path.basename(d['tex']):          # 텍스처 세로(v) = 길이 → 데칼 로컬 z 를 길이 방향으로 (90° 돌림)
            T = T.copy()
            T[:3, :2] = np.c_[T[:3, 1], -T[:3, 0]]
            size = [d['wid'], d['len']]
        else:
            size = [d['len'], d['wid']]
        dl.append({'tex': d['tex'], 'normal': d['normal'], 'orm': d.get('orm'), 'xf': xform_g(T, origin), 'size': size,
                   'alpha': d['alpha']})
    info['decals'] = dl
    pw = float(getattr(m.params, 'paint_wear', -1.0))
    info['paint_wear'] = float(np.random.default_rng(int(m.params.seed) * 29 + 3).uniform(0.0, 0.8)) if pw < 0 else pw
    info['km_posts'] = []
    if str(getattr(m.params, 'facilities', 'on')) != 'off':
        from . import facilities
        for T, km, dec in facilities.build(m)[1]:
            info['km_posts'].append({'xf': xform_g(T, origin), 'km': km, 'dec': dec})
    info['terrain3d'] = None
    if str(getattr(m.params, 'terrain3d', 'on')) != 'off' and os.path.isdir(os.path.join(GODOT_DIR, 'addons', 'terrain_3d')):
        from . import terrain3d
        try:
            info['terrain3d'] = terrain_future.result() if terrain_future is not None else \
                terrain3d.build(m, origin, static_path + '.t3d')
        except Exception as ex:  # noqa: BLE001
            print('Terrain3D 높이맵 실패:', ex)
    ep = getattr(eng, 'env_params', None)
    h = sky_hdri(eng.env, ep)
    info['sky_mode'] = 'sky3d' if h and h.get('id') == 'sky3d' else ''
    info['sky_hdri'] = None if info['sky_mode'] else h
    js = os.path.join(out_dir, 'scene.json')
    with open(js, 'w') as fh:
        json.dump(info, fh)
    return static_path, js, origin


ROAD_TEX_DIR = os.path.join(ROOT, 'assets', 'textures', 'road')


def road_texture(m):
    """맵 → 아스팔트 실사 텍스처 정보 (Poly Haven CC0): {'dir', 'size_m', 'mean'(선형 평균 색), 'rough_mean'} 또는 None(노이즈)"""
    want = str(getattr(m.params, 'road_texture', 'random'))
    if want == 'noise' or not os.path.isdir(ROAD_TEX_DIR):
        return None
    ids = sorted(d for d in os.listdir(ROAD_TEX_DIR) if os.path.isfile(os.path.join(ROAD_TEX_DIR, d, 'meta.json')))
    if not ids:
        return None
    tid = want if want in ids else ids[int(m.params.seed) % len(ids)]
    meta = json.load(open(os.path.join(ROAD_TEX_DIR, tid, 'meta.json')))
    return {'id': tid, 'dir': os.path.abspath(os.path.join(ROAD_TEX_DIR, tid)), 'size_m': float(meta['size_m']),
            'mean': meta['albedo_mean_linear'], 'rough_mean': float(meta['rough_mean'])}


STRUCT_TEX_DIR = os.path.join(ROOT, 'assets', 'textures', 'structure')


def structure_textures(m):
    """맵 → 클래스별 실사 텍스처 (Poly Haven CC0): {'barrier'|'tunnel'|'guardrail': {'dir', 'size_m', 'mean'}} (없으면 빈 dict = 노이즈)"""
    if str(getattr(m.params, 'structure_texture', 'random')) == 'noise' or not os.path.isdir(STRUCT_TEX_DIR):
        return {}
    by = {}
    for d in sorted(os.listdir(STRUCT_TEX_DIR)):
        mp = os.path.join(STRUCT_TEX_DIR, d, 'meta.json')
        if os.path.isfile(mp):
            meta = json.load(open(mp))
            by.setdefault(meta['class'], []).append((d, meta))
    out = {}
    for cls, lst in by.items():
        d, meta = lst[int(m.params.seed) % len(lst)]
        out[cls] = {'id': d, 'dir': os.path.abspath(os.path.join(STRUCT_TEX_DIR, d)), 'size_m': float(meta['size_m']),
                    'mean': meta['albedo_mean_linear']}
    return out


SKY_DIR = os.path.join(ROOT, 'assets', 'sky', 'hdri')


def sky_hdri(env, ep=None):
    """환경 → 하늘 HDRI 정보 (Poly Haven CC0 퓨어스카이): {'path', 'sun_az_deg', 'mean_lum_up', 'id'} 또는 None(절차 하늘).
    분류: 낮 맑음(맑음 절반은 구름 조금) / 흐림(비·눈·안개) / 해질녘 / 밤 맑음·흐림. 같은 환경 시드면 같은 하늘."""
    want = str(getattr(ep, 'sky_hdri', 'random')) if ep is not None else 'random'
    mp = os.path.join(SKY_DIR, 'meta.json')
    if want == 'sky3d':
        return {'id': 'sky3d'}
    if want == 'procedural' or not os.path.isfile(mp):
        return None
    meta = json.load(open(mp))
    if want in meta:
        pick = want
    else:
        rng = np.random.default_rng(int(env.seed) * 31 + 7 if env.seed >= 0 else None)
        wx, tod = env.weather, env.time_of_day
        # 낮(맑음·비·눈·안개)은 30 % 를 Sky3D 실시간 하늘로 (해질녘·밤은 Sky3D 색이 어색해 HDRI 만). 기존 HDRI 선택과 따로 뽑음
        if tod == 'day' and np.random.default_rng(int(env.seed) * 31 + 8 if env.seed >= 0 else None).random() < 0.3:
            return {'id': 'sky3d'}
        if tod == 'night':
            cats = ['night_clear'] if wx == 'clear' else ['night_overcast']
        elif tod == 'dusk':
            cats = ['dusk'] if wx == 'clear' else ['day_overcast']
        else:
            cats = ['day_clear', 'day_partly'] if wx == 'clear' else ['day_overcast']
        cand = sorted(k for k, v in meta.items() if v['category'] in cats)
        if not cand:
            return None
        pick = cand[int(rng.integers(len(cand)))]
    v = meta[pick]
    return {'id': pick, 'path': os.path.abspath(os.path.join(SKY_DIR, v['file'])), 'sun_az_deg': v['sun_az_deg'],
            'mean_lum_up': v['mean_lum_up'], 'category': v['category']}


def available():
    try:
        godot_bin()
        return True
    except FileNotFoundError:
        return False


def project_dir(camera=False):
    """Godot 은 프로젝트 폴더에 .godot/ 캐시를 쓰므로, 읽기 전용(AppImage)이면 캐시 폴더로 복사해서 쓴다.
    camera=True: 기존 앱용 숨은 카메라 렌더러 → 투명 창 허용(override.cfg)을 넣은 별도 사본.
    (본 프로젝트에서 투명 창을 허용하면 Godot 앱 창이 최대화할 때 투명해진다)"""
    if not camera and os.access(GODOT_DIR, os.W_OK):
        return GODOT_DIR
    import shutil
    from .common import CACHE_DIR
    dst = os.path.join(CACHE_DIR, 'godot_camera_project' if camera else 'godot_project')
    os.makedirs(dst, exist_ok=True)
    for f in os.listdir(GODOT_DIR):
        if f.endswith(('.godot', '.tscn', '.gd')):
            shutil.copy2(os.path.join(GODOT_DIR, f), os.path.join(dst, f))
    if os.path.isdir(os.path.join(GODOT_DIR, 'addons')):     # 애드온 (Sky3D) 도 복사
        shutil.copytree(os.path.join(GODOT_DIR, 'addons'), os.path.join(dst, 'addons'), dirs_exist_ok=True)
    ov = os.path.join(dst, 'override.cfg')
    if camera:
        with open(ov, 'w') as fh:
            fh.write('[display]\nwindow/per_pixel_transparency/allowed=true\n')
    elif os.path.exists(ov):
        os.remove(ov)
    return dst


def ensure_imported(proj):
    """애드온(Sky3D) 이 쓰는 res:// 텍스처·클래스는 Godot 가져오기 캐시(.godot/) 가 있어야 읽힘 → 없으면 헤드리스로 한 번 만듦"""
    if not os.path.isdir(os.path.join(proj, 'addons')):
        return True
    mark = os.path.join(proj, '.godot', 'global_script_class_cache.cfg')
    ext = os.path.join(proj, '.godot', 'extension_list.cfg')
    need_ext = os.path.isdir(os.path.join(proj, 'addons', 'terrain_3d'))
    if os.path.isfile(mark) and 'Sky3D' in open(mark, errors='ignore').read() and \
            (not need_ext or (os.path.isfile(ext) and 'terrain_3d' in open(ext).read())):
        return True
    try:
        subprocess.run([godot_bin(), '--headless', '--path', proj, '--import'], env=godot_env(), timeout=600,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:  # noqa: BLE001
        return False
    return os.path.isfile(mark)


def godot_env():
    """Godot 프로세스 환경: 시스템 폰트가 없는 fontconfig 설정.
    Godot 4 는 한글·한자 단어를 배치할 때마다 시스템 폰트를 fontconfig 로 찾는데(FcFontMatch), 폰트가 수천 개인 PC 에서는
    단어 하나에 10 ms 가 넘게 걸려 UI 를 만드는 데 수 초가 걸린다. 앱은 자체 폰트(Pretendard, Font Awesome)만 쓴다."""
    from .common import CACHE_DIR
    d = os.path.join(CACHE_DIR, 'godot_fontconfig')
    conf = os.path.join(d, 'fonts.conf')
    if not os.path.exists(conf):
        os.makedirs(os.path.join(d, 'cache'), exist_ok=True)
        with open(conf, 'w') as f:
            f.write('<?xml version="1.0"?>\n<!DOCTYPE fontconfig SYSTEM "fonts.dtd">\n'
                    f'<fontconfig>\n  <cachedir>{os.path.join(d, "cache")}</cachedir>\n</fontconfig>\n')
    env = dict(os.environ, FONTCONFIG_FILE=conf)
    env.pop('FONTCONFIG_PATH', None)
    return env


def _free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(('127.0.0.1', 0))
    p = s.getsockname()[1]
    s.close()
    return p


class GodotLink:
    """Godot 렌더러 프로세스 + UDP 상태 송신 / 캡처 응답 수신.

    hidden=True: GUI 연동용 (창 최소화). request()/poll() 은 기다리지 않는 스트리밍 캡처 (공유 메모리 원시 RGB).
    """

    def __init__(self, scene_json, origin, T_b_opt, port=None, window=(1280, 820), hidden=False, log=print, kin=None):
        self.origin, self.T_b_opt, self.log, self.kin = origin, T_b_opt, log, kin
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(('127.0.0.1', 0))
        port = port or _free_port()
        self.addr = ('127.0.0.1', port)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.seq = 0
        self.pending = None
        shm = '/dev/shm' if os.path.isdir('/dev/shm') else os.path.dirname(scene_json)
        self.raw_path = os.path.join(shm, f'beaconsim_cam_{os.getpid()}_{port}.rgb')
        ensure_imported(project_dir(camera=hidden))
        cmd = [godot_bin(), '--path', project_dir(camera=hidden), '--resolution', f'{window[0]}x{window[1]}', '--',
               f'--scene={scene_json}', f'--port={port}', f'--reply={self.rx.getsockname()[1]}']
        if hidden:
            cmd.append('--hidden')
        self.proc = subprocess.Popen(cmd, env=godot_env(), stdout=subprocess.DEVNULL if hidden else subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True)
        self._wait('ready', 60)

    def _wait(self, what, timeout):
        self.rx.settimeout(timeout)
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.proc.poll() is not None:
                out = self.proc.stdout.read()[-3000:] if self.proc.stdout else ''
                raise RuntimeError('Godot 종료됨:\n' + out)
            try:
                msg = json.loads(self.rx.recv(65536).decode())
            except socket.timeout:
                break
            if msg.get('type') == what:
                return msg
        raise TimeoutError(f'Godot 응답 없음 ({what})')

    def _state(self, eng_t, T_wb, traffic_T, active, mast_q=None, lamp=None, art=None):
        self.seq += 1
        act = np.nonzero(active)[0]
        veh = [[int(i)] + xform_g(traffic_T[i], self.origin) for i in act]
        T_b_opt, links = self.T_b_opt, {}
        if self.kin is not None and mast_q is not None:      # 접이식 센서타워: 카메라·부품이 각도를 따라감
            T_b_opt = self.kin.mount('camera', mast_q)[1] @ T_CAMLINK_OPTICAL
            links = robot_links_g(self.kin, mast_q)
        return {'type': 'state', 'seq': self.seq, 't': round(float(eng_t), 3),
                'cam': xform_g(T_wb @ T_b_opt, self.origin, cam=True),
                'robot': xform_g(T_wb, self.origin), 'links': links, 'veh': veh,
                'lamp': [int(x) for x in lamp[act]] if lamp is not None else [],
                'art': [round(float(x), 4) for x in art[act]] if art is not None else []}

    def _send(self, msg):
        data = json.dumps(msg, separators=(',', ':')).encode()
        if len(data) > 65000:
            raise ValueError('상태 패킷이 UDP 한도 초과')
        self.tx.sendto(data, self.addr)

    def send_state(self, eng, T_wb, traffic_T, active, capture=None):
        """비교 도구용: capture 경로가 있으면 PNG 저장까지 기다린다."""
        tr = getattr(eng, 'traffic', None)
        msg = self._state(eng.t, T_wb, traffic_T, active, getattr(eng, 'mast_q', None),
                          tr.lamp_bits(eng.t) if tr is not None else None, tr.trailer_angle() if tr is not None else None)
        if capture:
            msg['capture'] = capture
        self._send(msg)
        if capture:
            return self._wait('captured', 30)

    # ---- 스트리밍 (GUI·ROS 카메라)
    def request(self, t, T_wb, traffic_T, active, settle=2, mast_q=None, lamp=None, art=None):
        """캡처 요청 (응답을 기다리지 않음). 이전 요청이 아직이면 False."""
        if self.pending is not None and time.time() - self.pending[1] < 2.0:
            return False
        msg = self._state(t, T_wb, traffic_T, active, mast_q, lamp, art)
        msg.update(capture=self.raw_path, raw=True, settle=settle)
        self._send(msg)
        self.pending = (self.seq, time.time(), t)
        return True

    def poll(self):
        """완료된 캡처 → (sim 시각, RGB uint8 (H,W,3)) 또는 None."""
        if self.pending is None:
            return None
        self.rx.settimeout(0.0)
        while True:
            try:
                msg = json.loads(self.rx.recv(65536).decode())
            except (BlockingIOError, socket.timeout):
                return None
            if msg.get('type') == 'captured' and msg.get('seq') == self.pending[0]:
                t = self.pending[2]
                self.pending = None
                self.fps = msg.get('fps')
                w, h = int(msg['w']), int(msg['h'])
                img = np.fromfile(self.raw_path, np.uint8)
                if img.size != w * h * 3:
                    return None
                return t, img.reshape(h, w, 3)

    @property
    def alive(self):
        return self.proc.poll() is None

    def close(self):
        try:
            self.tx.sendto(b'{"type":"quit"}', self.addr)
            self.proc.wait(timeout=5)
        except Exception:     # noqa: BLE001
            self.proc.kill()
        self.rx.close()
        self.tx.close()
        try:
            os.remove(self.raw_path)
        except OSError:
            pass


def beacon_lights_g(eng):
    """비콘 조명 → Godot: 붙을 링크 노드, 링크 로컬 위치·빛 방향(Godot 축), 세기 등."""
    from .robot_model import rot
    kin, bl = eng.kin, eng.cfg.get('beacon_lights', {})
    out = []
    for name, (_parent, T, s) in kin.lights.items():
        kind = 'search' if name == 'searchlight' else 'red' if 'red' in name else 'blue' if 'blue' in name else None
        if kind is None:
            continue
        R = T[:3, :3]
        tilt = bl.get('searchlight', {}).get('tilt_deg', 0.5) if kind == 'search' else bl.get('warning', {}).get('tilt_deg', 2.0)
        R = R @ rot([0, 1, 0], np.radians(float(tilt)))
        d = {'kind': kind, 'link': kin.light_link(name), 'pos': (C @ T[:3, 3]).round(4).tolist(),
             'dir': (C @ R[:, 0]).round(5).tolist(), 'size': list(s.get('size', [0.03, 0.1]))}
        if kind == 'search':
            p = bl.get('searchlight', {})
            d.update(power_lm=float(p.get('power_lm', 10000.0)), beam_deg=float(p.get('beam_deg', 30.0)),
                     beam_v_deg=float(p.get('beam_v_deg', p.get('beam_deg', 30.0))),
                     lens_size=list(p.get('lens_size', [0.09, 0.02])),
                     range_m=float(p.get('range_m', 150.0)), color=list(p.get('color', [1.0, 0.97, 0.92])),
                     energy_per_klm=float(p.get('energy_per_klm', 6.0)))
        else:
            p = bl.get('warning', {})
            d.update(range_m=float(p.get('range_m', 40.0)), energy=float(p.get('energy', 4.0)),
                     beam_deg=float(p.get('beam_deg', 70.0)))
        out.append(d)
    return out


def robot_links_g(kin, q):
    """움직이는 링크(센서타워·크랭크 …) → Godot 로컬 변환 (비콘 기준, 12개 실수)"""
    if not kin.has_mast:
        return {}
    z = np.zeros(3)
    return {name: xform_g(kin.link_T(name, q), z) for name in ['mast'] + list(kin.links)}


def camera_T_b_opt(robot_cfg):
    _, T_bc = sensor_mounts(robot_cfg)['camera']
    return T_bc @ T_CAMLINK_OPTICAL


class CameraModel:
    """Arducam 모델의 오버스캔 핀홀 크기와 plumb_bob 왜곡 remap (render.CameraRenderer 와 같은 계산, GL 불필요)."""

    def __init__(self, cam_cfg):
        import cv2
        self.W, self.H = cam_cfg['width'], cam_cfg['height']
        self.K = np.array(cam_cfg['K'], float).reshape(3, 3)
        self.D = np.array(cam_cfg['D'], float)
        fy = self.K[1, 1]                 # 렌더(Godot)는 정사각 화소: 세로 화각(fy)으로 정하고 가로도 같은 초점거리
        uu, vv = np.meshgrid(np.arange(self.W, dtype=np.float64), np.arange(self.H, dtype=np.float64))
        pts = np.stack([uu.ravel(), vv.ravel()], -1)[:, None, :]
        und = cv2.undistortPoints(pts, self.K, self.D).reshape(self.H, self.W, 2)
        mx, my = np.abs(und[..., 0]).max(), np.abs(und[..., 1]).max()
        self.Wr, self.Hr = int(2 * np.ceil(fy * mx + 4)), int(2 * np.ceil(fy * my + 4))
        self.map_x = (fy * und[..., 0] + self.Wr / 2.0).astype(np.float32)   # fx ≠ fy 여도 출력 K 그대로 (가로 배율은 K 가 맡음)
        self.map_y = (fy * und[..., 1] + self.Hr / 2.0).astype(np.float32)
        self.hfov = 2 * np.degrees(np.arctan(und[self.H // 2, -1, 0]))

    def distort(self, raw):
        import cv2
        return cv2.remap(raw, self.map_x, self.map_y, cv2.INTER_LINEAR)

    def distort_nearest(self, raw):
        """라벨 영상용: 값이 섞이지 않게 최근접 (영상과 같은 왜곡)"""
        import cv2
        return cv2.remap(raw, self.map_x, self.map_y, cv2.INTER_NEAREST)
