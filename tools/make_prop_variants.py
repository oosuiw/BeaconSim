#!/usr/bin/env python3
"""Poly Haven 모듈형 모델 → 쓸 조각만 고른 glTF (원본 .bin·텍스처를 그대로 가리킴, 새 데이터 없음).

assets/props/polyhaven/<원본>/<원본>_1k.gltf 에서 노드 이름 접두어로 고르고, 바닥 중심이 원점이 되게 뿌리 노드로 옮긴 뒤
assets/props/polyhaven/variants/<이름>.gltf 로 씀. 버퍼·이미지 경로는 '../<원본>/...' 로 고침.
"""
import copy
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from beacon_sim import glb_load  # noqa: E402

D = os.path.join(ROOT, 'assets', 'props', 'polyhaven')
OUT = os.path.join(D, 'variants')

# 이름: (원본, 노드 이름 접두어들 (빈 목록 = 전체), 제외 접두어들)
VARIANTS = {
    'fern_a': ('fern_02', ['fern_02_a'], []), 'fern_b': ('fern_02', ['fern_02_b'], []),
    'fern_c': ('fern_02', ['fern_02_c'], []), 'fern_d': ('fern_02', ['fern_02_d'], []),
    'nettle_tall_a': ('nettle_plant', ['nettle_plant_tall_a'], []), 'nettle_tall_b': ('nettle_plant', ['nettle_plant_tall_b'], []),
    'nettle_medium_a': ('nettle_plant', ['nettle_plant_medium_a'], []), 'nettle_medium_b': ('nettle_plant', ['nettle_plant_medium_b'], []),
    'boulder': ('boulder_01', [], []),
    **{f'rock_moss_{i}': ('rock_moss_set_01', [f'rock_moss_set_01_rock0{i}'], []) for i in range(1, 7)},
    'epole_1': ('modular_electricity_poles', ['preset_01_'], []), 'epole_2': ('modular_electricity_poles', ['preset_02_'], []),
    'epole_3': ('modular_electricity_poles', ['preset_03_'], []),
    'fence_panel': ('modular_chainlink_fence', ['modular_chainlink_fence_double'], []),
    'fence_post': ('modular_chainlink_fence', ['modular_chainlink_post_middle'], []),
    'concrete_barrier_a': ('concrete_road_barrier', [], []), 'concrete_barrier_b': ('concrete_road_barrier_02', [], []),
    'flood_light': ('flood_lights', ['flood_lights_standing_double_a'], []),
}


def node_world(js, idx, M=np.eye(4), out=None):
    out = {} if out is None else out
    n = js['nodes'][idx]
    W = M @ glb_load._local(n)
    out[idx] = W
    for c in n.get('children', []):
        node_world(js, c, W, out)
    return out


def main():
    os.makedirs(OUT, exist_ok=True)
    meta = {}
    for name, (src, pre, excl) in VARIANTS.items():
        path = os.path.join(D, src, f'{src}_1k.gltf')
        js = json.load(open(path))
        scene = js['scenes'][js.get('scene', 0)]
        W = {}
        for r in scene['nodes']:
            node_world(js, r, out=W)
        pick = [i for i, n in enumerate(js['nodes']) if 'mesh' in n and (not pre or any(n.get('name', '').startswith(p) for p in pre))
                and not any(n.get('name', '').startswith(e) for e in excl)]
        # 고른 노드의 월드 정점 범위 (바닥 중심 → 원점)
        g = glb_load.load(path)
        names = {js['nodes'][i].get('name', '') for i in pick}
        V = np.concatenate([p['v'] for p in g['prims'] if p['node'] in names])
        lo, hi = V.min(0), V.max(0)
        ctr = np.array([(lo[0] + hi[0]) / 2, lo[1], (lo[2] + hi[2]) / 2])
        new = copy.deepcopy(js)
        new['nodes'] = []
        kids = []
        for i in pick:                                   # 월드 행렬을 그대로 굳혀 평평하게 (부모 관계 무시)
            n = copy.deepcopy(js['nodes'][i])
            n.pop('children', None)
            for k in ('translation', 'rotation', 'scale'):
                n.pop(k, None)
            n['matrix'] = W[i].T.reshape(-1).tolist()
            kids.append(len(new['nodes']))
            new['nodes'].append(n)
        new['nodes'].append({'name': name, 'translation': (-ctr).tolist(), 'children': kids})
        new['scenes'] = [{'nodes': [len(new['nodes']) - 1]}]
        new['scene'] = 0
        for b in new.get('buffers', []):
            b['uri'] = f'../{src}/' + b['uri']
        for im in new.get('images', []):
            if 'uri' in im:
                im['uri'] = f'../{src}/' + im['uri']
        json.dump(new, open(os.path.join(OUT, name + '.gltf'), 'w'))
        tris = sum(len(p['f']) for p in g['prims'] if p['node'] in names)
        meta[name] = {'src': src, 'size_m': [round(float(x), 3) for x in (hi - lo)], 'tris': int(tris)}
        print(f'{name:20s} {src:28s} 크기 {np.round(hi - lo, 2)}  삼각형 {tris}')
    json.dump(meta, open(os.path.join(OUT, 'variants.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
