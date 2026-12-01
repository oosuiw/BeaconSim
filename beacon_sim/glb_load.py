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
