"""작은 Wavefront OBJ 읽기 — numpy 만. 외부 차량 모델(CC0) 용.

→ [{'object': 이름, 'material': 재질 이름, 'v': (N,3), 'uv': (N,2) 또는 None, 'f': (M,3)}]  (오브젝트·재질 묶음마다, 다각형은 부채꼴 삼각형)
"""
import numpy as np


def load(path):
    V, VT = [], []
    groups = {}
    obj, mat = '', ''
    for line in open(path, encoding='utf-8', errors='replace'):
        if not line.strip() or line[0] == '#':
            continue
        k, _, rest = line.strip().partition(' ')
        if k == 'v':
            V.append([float(x) for x in rest.split()[:3]])
        elif k == 'vt':
            VT.append([float(x) for x in rest.split()[:2]])
        elif k == 'o' or k == 'g':
            obj = rest.strip()
        elif k == 'usemtl':
            mat = rest.strip()
        elif k == 'f':
            idx = []
            for tok in rest.split():
                a = tok.split('/')
                vi = int(a[0])
                ti = int(a[1]) if len(a) > 1 and a[1] else 0
                idx.append((vi - 1 if vi > 0 else len(V) + vi, (ti - 1 if ti > 0 else len(VT) + ti) if ti else -1))
            g = groups.setdefault((obj, mat), [])
            for i in range(1, len(idx) - 1):
                g.append((idx[0], idx[i], idx[i + 1]))
    V = np.asarray(V, float)
    VT = np.asarray(VT, float) if VT else None
    out = []
    for (o, m), tris in groups.items():
        corners = np.asarray(tris).reshape(-1, 2)            # (3M, 2): (정점, uv)
        v = V[corners[:, 0]]
        uv = VT[np.clip(corners[:, 1], 0, None)] if VT is not None and (corners[:, 1] >= 0).all() else None
        out.append({'object': o, 'material': m, 'v': v, 'uv': uv, 'f': np.arange(len(v)).reshape(-1, 3)})
    return out
