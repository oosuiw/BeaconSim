"""작은 glTF 2.0 (.glb 바이너리 또는 .gltf + .bin) 읽기 — numpy 만 (외부 의존 없음).

외부 차량 모델(CC0 등) 을 절차 메시와 같은 (v, f) 형식으로 쓰려고 만듦.
지원: 노드 트리 (translation·rotation·scale·matrix), 삼각형 primitive, POSITION·TEXCOORD_0·indices, 내장/외부 PNG 텍스처.
"""
import json
import os
import struct

import numpy as np

_CT = {5120: np.int8, 5121: np.uint8, 5122: np.int16, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}
_NC = {'SCALAR': 1, 'VEC2': 2, 'VEC3': 3, 'VEC4': 4, 'MAT4': 16}


def _quat_m(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _local(n):
    if 'matrix' in n:
        return np.array(n['matrix'], float).reshape(4, 4).T
    M = np.eye(4)
    M[:3, :3] = _quat_m(n.get('rotation', [0, 0, 0, 1])) @ np.diag(n.get('scale', [1, 1, 1]))
    M[:3, 3] = n.get('translation', [0, 0, 0])
    return M


def load(path):
    """→ {'prims': [{'node': 이름, 'v': (N,3) 월드(glTF 축), 'uv': (N,2) 또는 None, 'f': (M,3), 'material': 번호}],
          'images': {번호: 경로 또는 bytes}, 'materials': [...]}"""
    b = open(path, 'rb').read()
    off, js, binc = 12, None, b''
    if b[:4] != b'glTF':                               # .gltf (JSON) + 외부 .bin
        js = json.loads(b)
        uri = js['buffers'][0].get('uri', '')
        binc = open(os.path.join(os.path.dirname(path), uri), 'rb').read() if uri else b''
        off = len(b)
    while off < len(b):
        ln, typ = struct.unpack('<II', b[off:off + 8])
        chunk = b[off + 8:off + 8 + ln]
        if typ == 0x4E4F534A:
            js = json.loads(chunk)
        elif typ == 0x004E4942:
            binc = chunk
        off += 8 + ln

    def acc(i):
        a = js['accessors'][i]
        bv = js['bufferViews'][a['bufferView']]
        dt, nc = _CT[a['componentType']], _NC[a['type']]
        o = bv.get('byteOffset', 0) + a.get('byteOffset', 0)
        stride = bv.get('byteStride', 0)
        isz = np.dtype(dt).itemsize * nc
        if stride and stride != isz:
            raw = np.frombuffer(binc, np.uint8, count=stride * (a['count'] - 1) + isz, offset=o)
            out = np.stack([np.frombuffer(raw[k * stride:k * stride + isz].tobytes(), dt) for k in range(a['count'])])
        else:
            out = np.frombuffer(binc, dt, count=a['count'] * nc, offset=o).reshape(a['count'], nc)
        return out.astype(np.float64) if dt == np.float32 else out.astype(np.int64)

    prims = []

    def walk(ni, M):
        n = js['nodes'][ni]
        W = M @ _local(n)
        if 'mesh' in n:
            for p in js['meshes'][n['mesh']]['primitives']:
                if p.get('mode', 4) != 4:
                    continue
                v = acc(p['attributes']['POSITION'])
                v = (W[:3, :3] @ v.T).T + W[:3, 3]
                uv = acc(p['attributes']['TEXCOORD_0']) if 'TEXCOORD_0' in p['attributes'] else None
                f = acc(p['indices']).reshape(-1, 3) if 'indices' in p else np.arange(len(v)).reshape(-1, 3)
                prims.append({'node': n.get('name', ''), 'v': v, 'uv': uv, 'f': f, 'material': p.get('material')})
        for c in n.get('children', []):
            walk(c, W)

    scene = js.get('scenes', [{}])[js.get('scene', 0)]
    for r in scene.get('nodes', range(len(js['nodes']))):
        walk(r, np.eye(4))
    images = {}
    for i, im in enumerate(js.get('images', [])):
        if 'uri' in im:
            images[i] = os.path.join(os.path.dirname(path), im['uri'])
        elif 'bufferView' in im:
            bv = js['bufferViews'][im['bufferView']]
            images[i] = binc[bv.get('byteOffset', 0):bv.get('byteOffset', 0) + bv['byteLength']]
    return {'prims': prims, 'images': images, 'materials': js.get('materials', []), 'textures': js.get('textures', [])}


def load_posed(path, anim=None, t=0.0):
    """스킨 메시를 동작 anim (이름에 이 글자가 든 첫 동작) 의 t 초 자세로 굽혀서 → load() 와 같은 형식 + 'color' (재질 기본색).
    선형 블렌드 스키닝: v' = Σ w·(G_joint · IBM_joint)·v. 스킨 없는 메시는 노드 변환 그대로."""
    b = open(path, 'rb').read()
    off, js, binc = 12, None, b''
    if b[:4] != b'glTF':
        js = json.loads(b)
        uri = js['buffers'][0].get('uri', '')
        binc = open(os.path.join(os.path.dirname(path), uri), 'rb').read() if uri else b''
        off = len(b)
    while off < len(b):
        ln, typ = struct.unpack('<II', b[off:off + 8])
        chunk = b[off + 8:off + 8 + ln]
        if typ == 0x4E4F534A:
            js = json.loads(chunk)
        elif typ == 0x004E4942:
            binc = chunk
        off += 8 + ln

    def acc(i, raw=False):
        a = js['accessors'][i]
        bv = js['bufferViews'][a['bufferView']]
        dt, nc = _CT[a['componentType']], _NC[a['type']]
        o = bv.get('byteOffset', 0) + a.get('byteOffset', 0)
        stride = bv.get('byteStride', 0)
        isz = np.dtype(dt).itemsize * nc
        if stride and stride != isz:
            out = np.stack([np.frombuffer(binc[o + k * stride:o + k * stride + isz], dt) for k in range(a['count'])])
        else:
            out = np.frombuffer(binc, dt, count=a['count'] * nc, offset=o).reshape(a['count'], nc)
        if raw:
            return out
        if a.get('normalized') and dt in (np.uint8, np.uint16):
            return out.astype(np.float64) / np.iinfo(dt).max
        return out.astype(np.float64) if dt == np.float32 else out.astype(np.int64)

    nodes = js['nodes']
    trs = []
    for n in nodes:
        trs.append([np.array(n.get('translation', [0, 0, 0]), float), np.array(n.get('rotation', [0, 0, 0, 1]), float),
                    np.array(n.get('scale', [1, 1, 1]), float), n.get('matrix')])
    anims = js.get('animations', [])
    sel = None
    if anim:
        for a in anims:
            if anim in a.get('name', ''):
                sel = a
                break
    if sel is not None:
        for ch in sel['channels']:
            smp = sel['samplers'][ch['sampler']]
            ts = acc(smp['input']).reshape(-1)
            vals = acc(smp['output'])
            if smp.get('interpolation') == 'CUBICSPLINE':
                vals = vals.reshape(len(ts), 3, -1)[:, 1]
            k = int(np.clip(np.searchsorted(ts, t), 0, len(ts) - 1))
            path_ = ch['target']['path']
            ni = ch['target'].get('node')
            if ni is None or path_ not in ('translation', 'rotation', 'scale'):
                continue
            trs[ni][{'translation': 0, 'rotation': 1, 'scale': 2}[path_]] = np.array(vals[k], float)
            trs[ni][3] = None

    def local(i):
        tr, q, sc, mat = trs[i]
        if mat is not None:
            return np.array(mat, float).reshape(4, 4).T
        M = np.eye(4)
        M[:3, :3] = _quat_m(q / max(np.linalg.norm(q), 1e-12)) @ np.diag(sc)
        M[:3, 3] = tr
        return M

    G = [None] * len(nodes)
    parent = {c: i for i, n in enumerate(nodes) for c in n.get('children', [])}

    def glob(i):
        if G[i] is None:
            G[i] = (glob(parent[i]) if i in parent else np.eye(4)) @ local(i)
        return G[i]
    mats = js.get('materials', [])
    prims = []
    for ni, n in enumerate(nodes):
        if 'mesh' not in n:
            continue
        skin = js['skins'][n['skin']] if 'skin' in n else None
        if skin is not None:
            ibm = acc(skin['inverseBindMatrices']).reshape(-1, 4, 4).transpose(0, 2, 1) if 'inverseBindMatrices' in skin \
                else np.tile(np.eye(4), (len(skin['joints']), 1, 1))
            J = np.stack([glob(j) for j in skin['joints']]) @ ibm             # (nj, 4, 4)
        W = glob(ni)
        for p in js['meshes'][n['mesh']]['primitives']:
            if p.get('mode', 4) != 4:
                continue
            v = acc(p['attributes']['POSITION'])
            vh = np.c_[v, np.ones(len(v))]
            if skin is not None and 'JOINTS_0' in p['attributes']:
                jn = acc(p['attributes']['JOINTS_0'], raw=True).astype(np.int64)
                wt = acc(p['attributes']['WEIGHTS_0'])
                wt = wt / np.maximum(wt.sum(1, keepdims=True), 1e-9)
                M = np.einsum('vk,vkij->vij', wt, J[jn])                       # (N, 4, 4)
                v = np.einsum('vij,vj->vi', M, vh)[:, :3]
            else:
                v = (W @ vh.T).T[:, :3]
            f = acc(p['indices']).reshape(-1, 3) if 'indices' in p else np.arange(len(v)).reshape(-1, 3)
            mi = p.get('material')
            col = mats[mi].get('pbrMetallicRoughness', {}).get('baseColorFactor', [0.6, 0.6, 0.6, 1]) if mi is not None else [0.6] * 4
            prims.append({'node': n.get('name', ''), 'v': v, 'f': f, 'material': mi,
                          'mat_name': mats[mi].get('name', '') if mi is not None else '', 'color': col[:3]})
    return {'prims': prims, 'materials': mats}
