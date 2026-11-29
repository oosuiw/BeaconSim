"""카메라 센서·영상 처리(ISP) 모델 — 렌더(+렌즈 왜곡) 영상을 실제 카메라처럼 만든다.

실기 Arducam B0495 (USB, 자동 노출·자동 화이트밸런스 기본값) 를 흉내 낸다. 순서:
  선형화 → 자동 노출(목표 밝기·게인 상한·반응 속도) → 자동 화이트밸런스(일부만 보정 + 개체 색 편차)
  → 비네팅 → 렌즈 번짐(가우시안) + 움직임 번짐(노출이 길수록) → 센서 잡음(빛 비례 + 읽기, 게인 비례)
  → 톤 곡선(감마·대비) → 채도 → 샤프닝 → YUYV(색 가로 절반) → (JPEG)
값은 실기 ROI 영상 통계(tools/camera_stats.py)에 맞춘 범위에서 실행(맵·시나리오)마다 무작위로 뽑는다.
"""
from dataclasses import asdict, dataclass

import numpy as np


@dataclass
class CamIspParams:
    enabled: bool = True
    ae_target_min: float = 0.25      # 자동 노출 목표 (출력 sRGB 평균, 0~1) 범위
    ae_target_max: float = 0.40
    ae_speed: float = 0.25           # 프레임마다 목표로 다가가는 비율 (log 노출)
    ae_floor_min: float = 0.75       # 노출 하한 (렌더 기준 배율) 범위: 밝은 낮에 화면을 이보다 더 어둡게 깎지 않음
    ae_floor_max: float = 0.95       #   → 낮 카메라 영상은 화면(렌더)과 비슷하거나 아주 조금 어두움
    gain_max_min: float = 0.7        # 노출+게인 상한 (렌더 기준 배율) — 밤에 더 밝게 못 함 (실기 밤 ROI 평균 약 20)
    gain_max_max: float = 1.8
    awb_min: float = 0.3             # 자동 화이트밸런스 보정 강도 (0 안 함 ~ 1 완전 회색)
    awb_max: float = 0.8
    awb_range: float = 1.8           # 화이트밸런스가 채널을 키우거나 줄일 수 있는 한계 (나트륨 2000K 는 다 못 고쳐 주황이 남음)
    wb_bias: float = 0.03            # 카메라 개체 색 편차 (log 표준편차)
    sat_min: float = 0.95            # 채도 배율
    sat_max: float = 1.3
    contrast_min: float = 1.0        # 대비 (톤 곡선 기울기)
    contrast_max: float = 1.35
    blur_min: float = 0.3            # 렌즈 번짐 σ [px, 1920 기준]
    blur_max: float = 0.9
    motion_px: float = 6.0           # 노출이 상한일 때 움직임 번짐 길이 [px] (진동·이동)
    vignette_min: float = 0.05       # 모서리 어두워짐 비율
    vignette_max: float = 0.30
    noise_read: float = 0.9          # 읽기 잡음 [8bit DN] (잡음 제거 뒤 남는 양, 2배 저해상도 = 낮은 주파수)
    noise_shot: float = 0.2          # 빛 비례 잡음 계수
    sharpen_min: float = 0.2         # 샤프닝 세기
    sharpen_max: float = 0.8
    yuyv: bool = True                # 색 가로 절반 (실기 YUYV 4:2:2)
    jpeg_quality: int = 0            # 0 = 압축 안 함 (압축 토픽을 흉내 내려면 70~90)

    def to_dict(self):
        return asdict(self)


def _srgb_to_lin(x):
    return np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4)


def _lin_to_srgb(x):
    x = np.clip(x, 0.0, 1.0)
    return np.where(x <= 0.0031308, 12.92 * x, 1.055 * np.power(x, 1 / 2.4) - 0.055)


class CameraISP:
    def __init__(self, p: CamIspParams, seed=0):
        self.p = p
        self.rng = np.random.default_rng(seed * 7919 + 101)
        self.reseed(seed)

    def reseed(self, seed):
        """실행(시나리오)마다 카메라 성격을 다시 뽑음"""
        r, p = np.random.default_rng(seed * 7919 + 103), self.p
        u = lambda a, b: float(r.uniform(min(a, b), max(a, b)))     # noqa: E731
        self.ae_target = u(p.ae_target_min, p.ae_target_max)
        self.gain_max = u(p.gain_max_min, p.gain_max_max)
        self.ae_floor = min(u(p.ae_floor_min, p.ae_floor_max), self.gain_max)
        self.awb = u(p.awb_min, p.awb_max)
        self.bias = np.exp(r.normal(0, p.wb_bias, 3))
        self.sat = u(p.sat_min, p.sat_max)
        self.contrast = u(p.contrast_min, p.contrast_max)
        self.blur = u(p.blur_min, p.blur_max)
        self.vignette = u(p.vignette_min, p.vignette_max)
        self.sharpen = u(p.sharpen_min, p.sharpen_max)
        self.gain, self.wb = None, None
        self._vig = None

    def state(self):
        return {'gain': round(float(self.gain or 1.0), 3), 'wb': [round(float(x), 3) for x in (self.wb if self.wb is not None else np.ones(3))],
                'ae_target': round(self.ae_target, 3), 'ae_floor': round(self.ae_floor, 2), 'awb': round(self.awb, 2), 'sat': round(self.sat, 2),
                'contrast': round(self.contrast, 2), 'blur': round(self.blur, 2), 'vignette': round(self.vignette, 2)}

    _LUT_IN = ((np.arange(256) / 255.0) ** 2).astype(np.float32)     # 선형화 (감마 2 근사: 출력은 sqrt — 빠름)

    def process(self, rgb):
        """rgb uint8 (H, W, 3) → uint8. 시간 상태(노출·화이트밸런스)를 유지하므로 프레임 순서대로 부를 것."""
        import cv2
        p = self.p
        if not p.enabled:
            return rgb
        H, W = rgb.shape[:2]
        s = W / 1920.0
        # 자동 노출·화이트밸런스 측광: 작은 영상 (가운데·아래 가중)
        sm = self._LUT_IN[cv2.resize(rgb, (96, 60), interpolation=cv2.INTER_AREA)]
        lum = sm @ np.array([0.2126, 0.7152, 0.0722], np.float32)
        w = np.linspace(0.6, 1.4, lum.shape[0])[:, None] * (1.0 - 0.5 * np.abs(np.linspace(-1, 1, lum.shape[1])))[None, :]
        mean_lin = float((lum * w).sum() / w.sum()) + 1e-4
        target_lin = self.ae_target ** 2
        want = float(np.clip(target_lin / mean_lin, self.ae_floor, self.gain_max))
        self.gain = want if self.gain is None else float(np.exp(np.log(self.gain) + p.ae_speed * (np.log(want) - np.log(self.gain))))
        ok = (sm.max(-1) < 0.9 / max(self.gain, 1e-3)) & (sm.mean(-1) > 0.002 / max(self.gain, 1e-3))
        m = sm[ok].mean(0) if ok.sum() > 30 else np.ones(3, np.float32)
        full = np.clip(m[1] / np.maximum(m, 1e-4), 1 / p.awb_range, p.awb_range)
        wb = np.power(full, self.awb) * self.bias
        wb = wb / wb[1]
        self.wb = wb if self.wb is None else self.wb + p.ae_speed * (wb - self.wb)
        if self._vig is None or self._vig.shape[:2] != (H, W):
            yy, xx = np.mgrid[0:H, 0:W].astype(np.float32)
            r2 = ((xx - W / 2) / (W / 2)) ** 2 * 0.5 + ((yy - H / 2) / (H / 2)) ** 2 * 0.5
            self._vig = np.repeat((1.0 - self.vignette * r2)[..., None], 3, -1).astype(np.float32)
        # 선형화 (감마 2 근사, 룩업) → 노출·화이트밸런스 이득 → 비네팅  (cv2 연산: 큰 영상에서 numpy 보다 빠름)
        x = cv2.LUT(rgb, self._LUT_IN)
        x = cv2.transform(x, np.diag((self.gain * self.wb).astype(np.float32)))
        cv2.multiply(x, self._vig, dst=x)
        # 번짐: 렌즈(가우시안) + 움직임(노출이 길수록), 방향 무작위
        if self.blur > 0.05:
            x = cv2.GaussianBlur(x, (0, 0), self.blur * s)
        L = p.motion_px * s * float(np.clip(np.log(max(self.gain, 1.0)) / np.log(max(self.gain_max, 1.01)), 0, 1))
        if L >= 1.5:
            n = int(round(L)) | 1
            k = np.zeros((n, n), np.float32)
            a = self.rng.uniform(0, np.pi)
            for t in np.linspace(-(n - 1) / 2, (n - 1) / 2, n * 2):
                k[int(round(n // 2 + t * np.sin(a))), int(round(n // 2 + t * np.cos(a)))] = 1
            x = cv2.filter2D(x, -1, k / k.sum())
        # 센서 잡음 (잡음 제거 뒤 남는 저주파 잡음): 절반 해상도에서 빛 비례 + 읽기, 게인 비례 → 키워서 더함
        g = max(self.gain, 1.0)
        xs = cv2.resize(x, (W // 2, H // 2), interpolation=cv2.INTER_AREA)
        np.clip(xs, 0, 1, out=xs)
        sig = cv2.sqrt(xs * (p.noise_shot * 255.0) + p.noise_read ** 2) * (np.sqrt(g) / 255.0)
        nz = np.empty_like(xs)
        cv2.randn(nz, 0.0, 1.0)
        x += cv2.resize(sig * nz, (W, H), interpolation=cv2.INTER_LINEAR)
        # 톤 곡선 (감마) · 대비 · 샤프닝 · YUYV · 채도
        np.clip(x, 0, 1, out=x)
        cv2.sqrt(x, dst=x)
        x *= self.contrast
        x += 0.5 * (1 - self.contrast)
        np.clip(x, 0, 1, out=x)
        ycc = cv2.cvtColor(x, cv2.COLOR_RGB2YCrCb)
        Y, cr, cb = cv2.split(ycc)
        if self.sharpen > 0.02:
            Y = cv2.addWeighted(Y, 1 + self.sharpen, cv2.GaussianBlur(Y, (0, 0), 1.2 * s), -self.sharpen, 0)
        for c in (cr, cb):
            if p.yuyv:                               # 4:2:2 — 색 정보 가로 절반
                c[:] = cv2.resize(cv2.resize(c, (W // 2, H), interpolation=cv2.INTER_AREA), (W, H), interpolation=cv2.INTER_LINEAR)
            c -= 0.5
            c *= self.sat
            c += 0.5
        x = cv2.cvtColor(cv2.merge([Y, cr, cb]), cv2.COLOR_YCrCb2RGB)
        np.clip(x, 0, 1, out=x)
        out = cv2.convertScaleAbs(x, alpha=255.0)
        if p.jpeg_quality > 0:
            ok, buf = cv2.imencode('.jpg', out[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, int(p.jpeg_quality)])
            if ok:
                out = cv2.imdecode(buf, cv2.IMREAD_COLOR)[..., ::-1]
        return out
