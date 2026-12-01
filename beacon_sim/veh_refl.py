"""주행·사고 차량의 부위별 LiDAR 반사율 (차 한 대 = 반사율 하나 → 부위·도장색별).

RGL 은 물체(entity)마다 반사율 하나만 주므로, 레이가 맞은 점을 차량 로컬 좌표로 옮겨 가장 가까운 부위를 찾고
반사율을 바꾼다 (반사율은 세기와 '어느 거리까지 점이 맞는가'를 함께 정함 → 원거리 검출에 직접 영향).

  차체      도장 밝기에 따라 0.04 (검정) ~ 0.75 (흰색)        905 nm 확산 반사율 근사
  유리      60 % 는 레이가 통과 (점 없음), 나머지 0.06
  타이어    0.03, 검은 플라스틱(범퍼 아래·그릴·미러) 0.06, 휠 0.35, 적재함 = 적재함 색 밝기
  등화      0.5,  번호판(앞·뒤) 재귀반사 3.0
값은 실기 bag 의 차량 점 세기 분포로 다시 맞출 값 (TODO: 실측 보정).
"""
import numpy as np

from . import vehicles

GLASS_PASS = 0.6
TAG_RETRO = {'glass': 0.06, 'tire': 0.03, 'trim': 0.06, 'rim': 0.35}
LAMP_RETRO, PLATE_RETRO = 0.5, 3.0
_PLATE_W, _PLATE_H = 0.52, 0.11


def paint_retro(rgb):
    lum = float(np.dot(np.clip(rgb, 0, 1), [0.2126, 0.7152, 0.0722]))
    return 0.04 + 0.71 * lum ** 1.3


def _sample(parts, n_per_m2=400.0, n_max=60000, seed=0):
    """부품 [(v, f, tag)] → 표면 표본점 (M,3), 부위 번호 (M,), 부위 이름 목록"""
    rng = np.random.default_rng(seed)
    tags = sorted({t for _, _, t in parts})
    P, K = [], []
    for v, f, t in parts:
        tri = v[f]
        a = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
        n = int(np.clip(a.sum() * n_per_m2, 20, n_max))
        pick = rng.choice(len(f), n, p=a / max(a.sum(), 1e-9))
        r1, r2 = rng.random(n), rng.random(n)
        s = np.sqrt(r1)
        q = tri[pick, 0] * (1 - s)[:, None] + tri[pick, 1] * (s * (1 - r2))[:, None] + tri[pick, 2] * (s * r2)[:, None]
        P.append(q)
        K.append(np.full(n, tags.index(t)))
    return np.concatenate(P), np.concatenate(K), tags


class PartLookup:
    """차종(model, variant) / 트레일러 마다 표면 표본 KD 트리 + 등화·번호판 상자 (캐시)"""

    def __init__(self):
        self.cache = {}

    def get(self, key):
        if key in self.cache:
            return self.cache[key]
        from scipy.spatial import cKDTree
        kind, name, var = key
        boxes = []                                           # [(lo, hi, retro)] 로컬 좌표
        if kind == 'trailer':
            tr = vehicles.trailer(name)
            parts = tr['parts']
            for v, _f, _c, _k in tr['lamps']:
                boxes.append((v.min(0) - 0.03, v.max(0) + 0.03, LAMP_RETRO))
            x0 = tr['center'][0] - tr['size'][0] / 2
            boxes.append(self._plate(x0, 0.75, rear=True))
        else:
            m = vehicles.MODELS[name]
            parts, _ = vehicles.build(name, var)
            for v, _f, _c, _k in vehicles.lamps(name, var, kinds=True):
                boxes.append((v.min(0) - 0.03, v.max(0) + 0.03, LAMP_RETRO))
            heavy = m.kind in ('truck', 'bus') and m.L > 6.5
            zp = 0.55 if heavy else 0.38
            boxes.append(self._plate(m.L / 2, zp, rear=False))
            if m.body != 'semi':
                boxes.append(self._plate(-m.L / 2, zp + 0.2, rear=True))
        P, K, tags = _sample(parts)
        self.cache[key] = (cKDTree(P), K, tags, boxes)
        return self.cache[key]

    @staticmethod
    def _plate(x, zc, rear):
        d = (-0.06, 0.04) if not rear else (-0.04, 0.06)
        return (np.array([x + d[0], -_PLATE_W / 2, zc - _PLATE_H / 2]), np.array([x + d[1], _PLATE_W / 2, zc + _PLATE_H / 2]),
                PLATE_RETRO)


LOOKUP = PartLookup()


def apply(p_local, key, body_rgb, cargo_rgb, retro, rng):
    """차량 로컬 좌표 점 (N,3) → (반사율 (N,), 버릴 점 (N,) bool)"""
    tree, K, tags, boxes = LOOKUP.get(key)
    _, j = tree.query(p_local, k=1, distance_upper_bound=0.5)
    ok = j < len(K)
    tag = np.full(len(p_local), '', object)
    tag[ok] = np.asarray(tags, object)[K[j[ok]]]
    r = np.full(len(p_local), paint_retro(body_rgb))
    for t, v in TAG_RETRO.items():
        r[tag == t] = v
    if cargo_rgb is not None:
        r[tag == 'cargo'] = paint_retro(cargo_rgb)
    for lo, hi, v in boxes:
        inb = np.all((p_local >= lo) & (p_local <= hi), axis=1)
        r[inb] = v
    drop = (tag == 'glass') & (rng.random(len(p_local)) < GLASS_PASS)
    return r, drop
