"""사람 모델 (Quaternius CC0, assets/people/quaternius): 서 있는 자세(Idle 첫 프레임)로 굽힌 메시 — 라이다와 화면이 같은 형상.

variant 0 = 작업자 (형광 조끼·안전모), 1 = 일반 남성 (셔츠 색은 화면에서 사람마다 바꿈).
로컬 좌표: x 전방(얼굴 쪽), y 왼쪽, z 위, 원점 = 발 사이 바닥. 키를 height 에 맞춤.
"""
import os

import numpy as np

from .common import ROOT

DIR = os.path.join(ROOT, 'assets', 'people', 'quaternius')
MODELS = [('worker', 'CharacterArmature|Idle'), ('man', 'Man_Idle')]
_CACHE = {}


def available():
    return all(os.path.isfile(os.path.join(DIR, n + '.glb')) for n, _ in MODELS)


def _base(variant):
    k = int(variant) % len(MODELS)
    if k not in _CACHE:
        from . import glb_load
        name, anim = MODELS[k]
        g = glb_load.load_posed(os.path.join(DIR, name + '.glb'), anim)
        R = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)      # glTF (x 왼쪽, y 위, z 앞) → (앞, 왼쪽, 위)
        parts = [(p['v'] @ R.T, p['f'].astype(np.int32), tuple(float(c) for c in p['color']), p['mat_name'])
                 for p in g['prims']]
        V = np.concatenate([p[0] for p in parts])
        lo, hi = V.min(0), V.max(0)
        ctr = np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]])
        _CACHE[k] = ([(v - ctr, f, c, n) for v, f, c, n in parts], hi[2] - lo[2])
    return _CACHE[k]


def parts(variant, height):
    """→ [(v, f, 색 (선형 0~1), 재질 이름)] 키 height [m]"""
    ps, h = _base(variant)
    s = float(height) / h
    return [((v * s).astype(np.float32), f, c, n) for v, f, c, n in ps]


def mesh(variant, height):
    vs, fs, n = [], [], 0
    for v, f, _c, _n in parts(variant, height):
        vs.append(v)
        fs.append(f + n)
        n += len(v)
    return np.concatenate(vs).astype(np.float32), np.concatenate(fs).astype(np.int32)
