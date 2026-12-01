"""카메라 센서·영상 처리(ISP) 모델 — 렌더(+렌즈 왜곡) 영상을 실제 카메라처럼 만든다.

실기 Arducam B0495 (USB, 자동 노출·자동 화이트밸런스 기본값) 를 흉내 낸다. 순서:
  선형화 → 자동 노출(목표 밝기·게인 상한·반응 속도) → 자동 화이트밸런스(일부만 보정 + 개체 색 편차)
  → 비네팅 → 렌즈 번짐(가우시안) + 움직임 번짐(노출이 길수록) → 센서 잡음(빛 비례 + 읽기, 게인 비례)
  → 톤 곡선(감마·대비) → 채도 → 샤프닝 → YUYV(색 가로 절반) → (JPEG)
추가 (렌즈): 밝은 광원 번짐(글레어: 전조등·가로등·역광 해), 색수차(가장자리 R·B 어긋남), 비·눈 때 렌즈 물방울(뒤 풍경이 흐리게 굴절).
  AR0234 는 글로벌 셔터라 롤링 셔터 왜곡은 넣지 않음.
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
    glare_min: float = 0.10          # 밝은 광원 번짐 세기 (렌즈 산란·플레어)
    glare_max: float = 0.40
    ca_min: float = 0.0002           # 색수차: 가장자리에서 R·B 배율 차 (1920 폭에서 0.2~0.8 px)
    ca_max: float = 0.0008
    drops: bool = True               # 비·눈일 때 렌즈 물방울 (set_weather)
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
        self.glare = u(p.glare_min, p.glare_max)
        self.ca = u(p.ca_min, p.ca_max)
        self.drop_seed = int(r.integers(1 << 30))
        self.gain, self.wb = None, None
        self._vig = None
        self._drops = None
        self.rain = getattr(self, 'rain', 0.0)

    def set_weather(self, weather, intensity):
        """비·눈이면 렌즈 물방울 (세기 0~1). 맑음·안개는 없음"""
        self.rain = float(intensity) if weather in ('rain', 'snow') else 0.0
        self._drops = None

    def _drop_layer(self, H, W):
        """물방울 마스크 (H, W) 0~1 과 테두리 어두움: 실행마다 고정 배치 (세기에 비례한 개수)"""
        import cv2
        r = np.random.default_rng(self.drop_seed)
        n = int(6 + 60 * self.rain)
        m = np.zeros((H, W), np.float32)
        rim = np.zeros((H, W), np.float32)
        # 굴절: 물방울 안은 둘레 풍경이 뒤집혀 작게 보임 → 1/4 해상도 원천 좌표 (방울 중심 기준 반전·축소, 조금 위쪽)
        h4, w4 = H // 4, W // 4
        gx, gy = np.meshgrid(np.arange(w4, dtype=np.float32), np.arange(h4, dtype=np.float32))
        mx, my = gx.copy(), gy.copy()
        m4 = np.zeros((h4, w4), np.uint8)                      # 이미 다른 방울이 차지한 자리 (겹치면 먼저 그린 방울 유지)
        for _ in range(n):
            cx, cy = int(r.uniform(0, W)), int(r.uniform(0, H))
            rad = int(r.uniform(6, 30) * W / 1920.0 * (0.6 + self.rain))
            ax = (rad, int(rad * r.uniform(0.8, 1.4)))
            cv2.ellipse(m, (cx, cy), ax, 0, 0, 360, 1.0, -1, cv2.LINE_AA)
            cv2.ellipse(rim, (cx, cy), ax, 0, 0, 360, 1.0, max(1, rad // 6), cv2.LINE_AA)
            c4x, c4y, k = cx / 4.0, cy / 4.0, 2.5
            el = np.zeros((h4, w4), np.uint8)
            cv2.ellipse(el, (cx // 4, cy // 4), (max(ax[0] // 4 + 1, 1), max(ax[1] // 4 + 1, 1)), 0, 0, 360, 1, -1)
            sel = (el > 0) & (m4 == 0)
            mx[sel] = c4x - (gx[sel] - c4x) * k                 # 원래 격자 기준 (겹친 방울이 좌표를 두 번 바꾸지 않게)
            my[sel] = c4y - (gy[sel] - c4y) * k - ax[1] / 4.0 * 1.5
            m4 |= el
        m = cv2.GaussianBlur(m, (0, 0), 1.5)
        rim = cv2.GaussianBlur(rim, (0, 0), 1.0) * m
        return m[..., None], rim[..., None], mx, my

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
        # 색수차: R 을 조금 크게, B 를 조금 작게 (영상 가운데 기준) — 8 비트 단계에서 (빠름)
        if self.ca > 1e-5:
            ch = list(cv2.split(rgb))
            for i, k in ((0, 1 + self.ca), (2, 1 - self.ca)):
                M = np.float32([[k, 0, (1 - k) * W / 2], [0, k, (1 - k) * H / 2]])
                ch[i] = cv2.warpAffine(ch[i], M, (W, H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
            rgb = cv2.merge(ch)
        # 선형화 (감마 2 근사, 룩업) → 노출·화이트밸런스 이득 → 비네팅  (cv2 연산: 큰 영상에서 numpy 보다 빠름)
        x = cv2.LUT(rgb, self._LUT_IN)
        x = cv2.transform(x, np.diag((self.gain * self.wb).astype(np.float32)))
        cv2.multiply(x, self._vig, dst=x)
        # 밝은 광원 번짐: 포화 근처(렌더 기준) 부분만 1/8 해상도에서 두 단계로 흐려 더함 (전조등·가로등 둘레 빛무리)
        if self.glare > 0.01:
            hot = cv2.subtract(x, 0.75 * max(self.gain, 1e-3) * self._vig)     # 원래 해상도에서 포화 근처만 (작은 광원이 평균에 묻히지 않게)
            np.maximum(hot, 0.0, out=hot)
            small = cv2.resize(hot, (W // 8, H // 8), interpolation=cv2.INTER_AREA) * 64.0   # 넓이 보존 (1/8 축소 = 1/64)
            if float(small.max()) > 1e-4:
                g1 = cv2.GaussianBlur(small, (0, 0), 1.5) * 0.06 + cv2.GaussianBlur(small, (0, 0), 6.0) * 0.012
                x += cv2.resize(g1, (W, H), interpolation=cv2.INTER_LINEAR) * self.glare
        # 렌즈 물방울 (비·눈): 물방울 자리는 뒤 풍경이 크게 흐려지고(굴절) 조금 밝음, 테두리는 어두움
        if p.drops and self.rain > 0.01:
            if self._drops is None or self._drops[0].shape[:2] != (H, W):
                self._drops = self._drop_layer(H, W)
            dm, rim, mx, my = self._drops
            sm4 = cv2.GaussianBlur(cv2.resize(x, (W // 4, H // 4), interpolation=cv2.INTER_AREA), (0, 0), 1.2)
            sm4 = cv2.remap(sm4, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
            bl = cv2.resize(sm4, (W, H), interpolation=cv2.INTER_LINEAR)
            x = x * (1 - dm) + bl * 1.08 * dm - rim * 0.25 * x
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
