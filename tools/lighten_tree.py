#!/usr/bin/env python3
"""Poly Haven 나무 glTF 경량화 → assets/props/polyhaven/<이름>/<이름>_lite.gltf (+ .bin, 텍스처 복사)

  third_party/meshtools_venv/bin/python tools/lighten_tree.py <원본 .gltf> <이름> [--leaf_keep 0.08] [--leaf_scale 2.5]
      [--bark_faces 5000] [--branch_faces 15000]
줄기·가지(불투명 재질): pymeshlab 텍스처 보존 간소화(quadric). 잎(알파 재질): 잎 조각(연결 성분) 중 일부만 남기고
조각 중심 기준으로 키워 덮는 면적을 보충 (간소화하면 잎이 뭉개짐). 법선은 다시 계산. 재질·텍스처는 원본 그대로.
"""
import argparse
import copy
import json
import os
import shutil
import struct
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from beacon_sim import glb_load  # noqa: E402


def components(f, nv):
    """면 → 연결 성분 번호 (정점 공유 기준, union-find)"""
    par = np.arange(nv)

    def find(x):
        r = x
        while par[r] != r:
            r = par[r]
        while par[x] != r:
            par[x], x = r, par[x]
        return r
    for a, b, c in f:
        ra, rb, rc = find(a), find(b), find(c)
        par[rb] = ra
        par[find(rc)] = ra
    root = np.array([find(i) for i in range(nv)])
    return root[f[:, 0]]


def vnormals(v, f):
    n = np.zeros_like(v)
    fn = np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]])
    for k in range(3):
        np.add.at(n, f[:, k], fn)
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    return (n / np.maximum(ln, 1e-12)).astype(np.float32)


def weld(v, uv, f):
    """같은 (위치, uv) 정점 합치기 (glb_load 는 정점을 공유한 채 주지만 primitive 사이는 따로)"""
    key = np.round(np.c_[v, uv], 6)
    _, idx, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    return v[idx], uv[idx], inv.reshape(-1)[f]


def decimate(v, uv, f, target):
    import pymeshlab as ml
    if len(f) <= target:
        return v, uv, f
    ms = ml.MeshSet()
    ms.add_mesh(ml.Mesh(vertex_matrix=v.astype(np.float64), face_matrix=f.astype(np.int32),
                        v_tex_coords_matrix=uv.astype(np.float64)))
    ms.meshing_remove_duplicate_faces()                 # 양면을 따로 만든 중복 면이 있으면 간소화가 아예 안 됨
    ms.meshing_remove_null_faces()
    ms.meshing_remove_unreferenced_vertices()
    ms.compute_texcoord_transfer_vertex_to_wedge()
    ms.meshing_decimation_quadric_edge_collapse_with_texture(targetfacenum=int(target), preservenormal=True, planarquadric=True)
    m = ms.current_mesh()
    V, F = m.vertex_matrix(), m.face_matrix()
    W = m.wedge_tex_coord_matrix()                      # (3F, 2) 꼭짓점마다
    # 꼭짓점별 uv → 정점 복제 (uv 이음매 보존)
    V2 = V[F].reshape(-1, 3)
    F2 = np.arange(len(V2)).reshape(-1, 3)
    return weld(V2, W.reshape(-1, 2), F2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('src')
    ap.add_argument('name')
    ap.add_argument('--leaf_target', type=int, default=60000, help='잎 삼각형 목표 개수 (남길 비율 = 목표/원래)')
    ap.add_argument('--leaf_gain', type=float, default=0.8, help='잎 확대 = gain × sqrt(1/남길 비율), 1~3')
    ap.add_argument('--bark_faces', type=int, default=5000)
    ap.add_argument('--branch_faces', type=int, default=15000)
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    js = json.load(open(a.src))
    g = glb_load.load(a.src)
    by = {}
    for q in g['prims']:
        by.setdefault(q['material'], []).append(q)
    out_dir = os.path.join(ROOT, 'assets', 'props', 'polyhaven', a.name)
    os.makedirs(os.path.join(out_dir, 'textures'), exist_ok=True)
    blobs, prims, accs, views = [], [], [], []
    off = 0

    def add(arr, comp, typ, target=None, minmax=False):
        nonlocal off
        b = np.ascontiguousarray(arr).tobytes()
        pad = (-len(b)) % 4
        views.append({'buffer': 0, 'byteOffset': off, 'byteLength': len(b), **({'target': target} if target else {})})
        blobs.append(b + b'\0' * pad)
        off += len(b) + pad
        acc = {'bufferView': len(views) - 1, 'componentType': comp, 'count': int(len(arr)), 'type': typ}
        if minmax:
            acc['min'] = arr.min(0).tolist()
            acc['max'] = arr.max(0).tolist()
        accs.append(acc)
        return len(accs) - 1

    total = 0
    for mi, qs in by.items():
        mat = js['materials'][mi]
        vs, uvs, fs, n = [], [], [], 0
        for q in qs:
            vs.append(q['v'])
            uvs.append(q['uv'] if q['uv'] is not None else np.zeros((len(q['v']), 2)))
            fs.append(q['f'] + n)
            n += len(q['v'])
        v, uv, f = np.concatenate(vs), np.concatenate(uvs), np.concatenate(fs)
        leaf = mat.get('alphaMode') in ('BLEND', 'MASK') or 'leaf' in mat.get('name', '').lower() or 'twig' in mat.get('name', '').lower()
        before = len(f)
        if leaf:
            comp = components(f, len(v))
            ids = np.unique(comp)
            frac = min(1.0, a.leaf_target / max(len(f), 1))
            scale = float(np.clip(a.leaf_gain * np.sqrt(1.0 / frac), 1.0, 3.0))
            keep = rng.random(len(ids)) < frac
            kept = set(ids[keep].tolist())
            sel = np.array([c in kept for c in comp])
            f = f[sel]
            used = np.unique(f)
            remap = -np.ones(len(v), int)
            remap[used] = np.arange(len(used))
            cv = comp[sel]
            # 조각 중심 기준 확대
            v2 = v[used].copy()
            fv = remap[f]
            ctr = {}
            for c in np.unique(cv):
                vi = np.unique(fv[cv == c])
                ctr[c] = (vi, v2[vi].mean(0))
            for c, (vi, cc) in ctr.items():
                v2[vi] = cc + (v2[vi] - cc) * scale
            v, uv, f = v2, uv[used], fv
        else:
            v, uv, f = weld(v, uv, f)
            tgt = a.bark_faces if ('trunk' in mat.get('name', '').lower() or mi == 0) and 'branch' not in mat.get('name', '').lower() \
                else a.branch_faces
            v, uv, f = decimate(v, uv, f, tgt)
        v = v.astype(np.float32)
        nrm = vnormals(v, f)
        prims.append({'attributes': {'POSITION': add(v, 5126, 'VEC3', 34962, True), 'NORMAL': add(nrm, 5126, 'VEC3', 34962),
                                     'TEXCOORD_0': add(uv.astype(np.float32), 5126, 'VEC2', 34962)},
                      'indices': add(f.astype(np.uint32).reshape(-1), 5125, 'SCALAR', 34963), 'material': mi})
        total += len(f)
        print(f'  {mat.get("name")}: {before} → {len(f)} 삼각형 ({f"잎 {frac:.3f} 확대 {scale:.2f}" if leaf else "간소화"})')
    binname = a.name + '_lite.bin'
    open(os.path.join(out_dir, binname), 'wb').write(b''.join(blobs))
    new = {'asset': {'version': '2.0', 'generator': 'BeaconSim lighten_tree'},
           'scene': 0, 'scenes': [{'nodes': [0]}], 'nodes': [{'name': a.name, 'mesh': 0}],
           'meshes': [{'name': a.name, 'primitives': prims}], 'accessors': accs, 'bufferViews': views,
           'buffers': [{'uri': binname, 'byteLength': off}]}
    for k in ('materials', 'textures', 'images', 'samplers', 'extensionsUsed'):
        if k in js:
            new[k] = copy.deepcopy(js[k])
    for im in new.get('images', []):                    # 텍스처 복사
        src = os.path.join(os.path.dirname(a.src), im['uri'])
        dst = os.path.join(out_dir, 'textures', os.path.basename(im['uri']))
        shutil.copy(src, dst)
        im['uri'] = 'textures/' + os.path.basename(im['uri'])
    json.dump(new, open(os.path.join(out_dir, a.name + '_lite.gltf'), 'w'))
    print(f'{a.name}: 합계 {total} 삼각형, bin {off / 1e6:.1f} MB')


if __name__ == '__main__':
    main()
