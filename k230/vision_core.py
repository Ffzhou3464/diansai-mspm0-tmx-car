"""Pure Python vision core for 25 cm steel ball tracking (MicroPython + CPython)."""

import math
try:
    import ujson as _json
except ImportError:
    import json as _json

FRAME_HEAD0 = 0xAA
FRAME_HEAD1 = 0x55
FRAME_LEN = 8


def compute_adaptive_gray_threshold(bg_median, offset=55, min_thr=115, max_thr=220):
    """Derive bright steel-ball grayscale lower threshold from narrow beam-band background."""
    thr = int(round(float(bg_median) + float(offset)))
    if thr < int(min_thr):
        thr = int(min_thr)
    elif thr > int(max_thr):
        thr = int(max_thr)
    return thr


def compute_beam_bg_roi(p_left, p_right, img_w=320, img_h=240, half_band_px=12):
    """Compute a tight clipped ROI around the beam segment so floor pixels do not bias thresholds."""
    x0 = int(min(p_left[0], p_right[0])) - int(half_band_px)
    x1 = int(max(p_left[0], p_right[0])) + int(half_band_px)
    y0 = int(min(p_left[1], p_right[1])) - int(half_band_px)
    y1 = int(max(p_left[1], p_right[1])) + int(half_band_px)
    if x0 < 0:
        x0 = 0
    if y0 < 0:
        y0 = 0
    if x1 > int(img_w):
        x1 = int(img_w)
    if y1 > int(img_h):
        y1 = int(img_h)
    w = x1 - x0
    h = y1 - y0
    if w < 1:
        w = 1
    if h < 1:
        h = 1
    return (x0, y0, w, h)


def compute_subpixel_centroid(get_pixel, rect, floor_luma, img_w=320, img_h=240, pad=1):
    """Compute intensity-weighted sub-pixel centroid inside a padded blob bounding box."""
    rx, ry, rw, rh = int(rect[0]), int(rect[1]), int(rect[2]), int(rect[3])
    if rw <= 0 or rh <= 0:
        return float(rx), float(ry)
    x0 = max(0, rx - int(pad))
    y0 = max(0, ry - int(pad))
    x1 = min(int(img_w), rx + rw + int(pad))
    y1 = min(int(img_h), ry + rh + int(pad))
    step = 2 if (rw * rh > 400) else 1
    floor_v = float(floor_luma)
    sum_w = 0.0
    sum_x = 0.0
    sum_y = 0.0
    for y in range(y0, y1, step):
        for x in range(x0, x1, step):
            val = float(get_pixel(x, y))
            if val > floor_v:
                wt = val - floor_v
                sum_w += wt
                sum_x += wt * float(x)
                sum_y += wt * float(y)
    if sum_w <= 0.0:
        return float(rx) + float(rw) * 0.5, float(ry) + float(rh) * 0.5
    return sum_x / sum_w, sum_y / sum_w


def sample_beam_surround_luma(
    get_pixel,
    cx,
    cy,
    half_span_px,
    calibrator,
    img_w=320,
    img_h=240,
    margins=(3.0, 6.0),
):
    """Sample background luma strictly along the beam axis outside the blob to reject floor glare."""
    ux = calibrator.dx / calibrator.beam_len_px
    uy = calibrator.dy / calibrator.beam_len_px
    max_x = int(img_w) - 1
    max_y = int(img_h) - 1
    samples = []
    for margin in margins:
        dist = float(half_span_px) + float(margin)
        for sign in (-1.0, 1.0):
            sx = int(round(float(cx) + sign * dist * ux))
            sy = int(round(float(cy) + sign * dist * uy))
            if sx < 0:
                sx = 0
            elif sx > max_x:
                sx = max_x
            if sy < 0:
                sy = 0
            elif sy > max_y:
                sy = max_y
            samples.append(float(get_pixel(sx, sy)))
    if not samples:
        return 0.0
    samples.sort()
    # Second-smallest tolerates an endstop/floor on one side when the ball is at +/-125 mm.
    return samples[1] if len(samples) >= 2 else samples[0]


def load_beam_calibration(path, defaults):
    """Load optional JSON beam calibration; safely fall back to defaults on any error."""
    out = dict(defaults)
    try:
        with open(path, "r") as fp:
            raw = _json.loads(fp.read())
    except BaseException:
        return out
    if not isinstance(raw, dict):
        return out

    roi = raw.get("roi")
    if isinstance(roi, (list, tuple)) and len(roi) == 4:
        try:
            vals = tuple(int(v) for v in roi)
            if vals[2] > 0 and vals[3] > 0 and vals[0] >= 0 and vals[1] >= 0:
                out["roi"] = vals
        except (TypeError, ValueError):
            pass

    for key in ("p_left", "p_center", "p_right"):
        pt = raw.get(key)
        if isinstance(pt, (list, tuple)) and len(pt) == 2:
            try:
                out[key] = (int(pt[0]), int(pt[1]))
            except (TypeError, ValueError):
                pass

    half_len = raw.get("half_len_mm")
    if half_len is not None:
        try:
            val = float(half_len)
            if 20.0 <= val <= 500.0:
                out["half_len_mm"] = val
        except (TypeError, ValueError):
            pass

    gray_low = raw.get("gray_low")
    if gray_low is not None:
        try:
            val = int(gray_low)
            if 40 <= val <= 245:
                out["gray_low"] = val
        except (TypeError, ValueError):
            pass

    return out


def pack_ball_frame(pos_01mm, valid, seq=0):
    """Pack 8-byte UART frame matching firmware vision_uart.c."""
    pos_int = int(round(pos_01mm))
    if pos_int < -32768:
        pos_int = -32768
    elif pos_int > 32767:
        pos_int = 32767
    raw = pos_int & 0xFFFF
    b2 = raw & 0xFF
    b3 = (raw >> 8) & 0xFF
    b4 = 1 if valid else 0
    b5 = int(seq) & 0xFF
    b6 = 0
    checksum = (b2 + b3 + b4 + b5 + b6) & 0xFF
    return bytes((FRAME_HEAD0, FRAME_HEAD1, b2, b3, b4, b5, b6, checksum))


class BeamCalibrator:
    """Project pixel coordinates onto a 1D beam axis in [-half_len_mm, +half_len_mm]."""

    def __init__(self, left_pt, right_pt, center_pt=None, half_len_mm=125.0):
        self.left_pt = (float(left_pt[0]), float(left_pt[1]))
        self.right_pt = (float(right_pt[0]), float(right_pt[1]))
        self.half_len_mm = float(half_len_mm)
        self.dx = self.right_pt[0] - self.left_pt[0]
        self.dy = self.right_pt[1] - self.left_pt[1]
        self.len_sq = self.dx * self.dx + self.dy * self.dy
        if self.len_sq <= 1e-6:
            raise ValueError("Beam endpoints must be distinct")
        self.beam_len_px = math.sqrt(self.len_sq)
        self.t_center = 0.5
        if center_pt is not None:
            t_c = self._raw_t(center_pt[0], center_pt[1])
            if 0.05 < t_c < 0.95:
                self.t_center = t_c

    def _raw_t(self, px, py):
        return ((float(px) - self.left_pt[0]) * self.dx +
                (float(py) - self.left_pt[1]) * self.dy) / self.len_sq

    def perp_distance_px(self, px, py):
        cross = abs((float(px) - self.left_pt[0]) * self.dy -
                    (float(py) - self.left_pt[1]) * self.dx)
        return cross / self.beam_len_px

    def project_mm(self, px, py):
        t = self._raw_t(px, py)
        if t < 0.0:
            t = 0.0
        elif t > 1.0:
            t = 1.0
        if t <= self.t_center:
            ratio = (t - self.t_center) / self.t_center
        else:
            ratio = (t - self.t_center) / (1.0 - self.t_center)
        return ratio * self.half_len_mm


def select_steel_ball_candidate(
    candidates,
    calibrator=None,
    max_perp_px=18.0,
    perp_slope_px_per_mm=0.35,
    min_area=20,
    max_area=2500,
    max_aspect_ratio=1.8,
    min_fill_ratio=0.38,
    min_mean_luma=80.0,
    max_mean_luma=255.0,
    min_contrast=35.0,
    max_surround_luma=150.0,
    prev_pos_mm=None,
):
    """Select the best bright steel ball on matte black tape using roundness, contrast, and fan envelope."""
    best = None
    best_score = -1e9
    for c in candidates:
        cx = float(c["cx"])
        cy = float(c["cy"])
        area = float(c.get("area", 0))
        w = float(c.get("w", 0))
        h = float(c.get("h", 0))
        if area < min_area or area > max_area or w <= 0 or h <= 0:
            continue
        aspect = max(w / h, h / w)
        if aspect > max_aspect_ratio:
            continue
        fill_ratio = area / (w * h)
        if fill_ratio < min_fill_ratio:
            continue
        mean_luma = c.get("mean_luma", None)
        if mean_luma is not None:
            luma = float(mean_luma)
            if luma < min_mean_luma or luma > max_mean_luma:
                continue
        surround_luma = c.get("surround_luma", None)
        contrast = None
        if surround_luma is not None:
            sur = float(surround_luma)
            if sur > max_surround_luma:
                continue
            if mean_luma is not None:
                contrast = float(mean_luma) - sur
                if contrast < min_contrast:
                    continue
        perp = 0.0
        pos_mm = 0.0
        if calibrator is not None:
            perp = calibrator.perp_distance_px(cx, cy)
            pos_mm = calibrator.project_mm(cx, cy)
            allowed_perp = max_perp_px + abs(pos_mm) * perp_slope_px_per_mm
            if perp > allowed_perp:
                continue

        score = fill_ratio * 120.0 - perp * 1.5 - (aspect - 1.0) * 40.0
        if mean_luma is not None:
            score += float(mean_luma) * 0.10
        if contrast is not None:
            score += contrast * 0.25
        if prev_pos_mm is not None and calibrator is not None:
            score -= abs(pos_mm - prev_pos_mm) * 0.5
        if score > best_score:
            best_score = score
            best = dict(c)
            if calibrator is not None:
                best["pos_mm"] = pos_mm
                best["perp_px"] = perp
    return best


class BallTracker:
    """Lightweight alpha-beta tracker with jump rejection and predictive hold-over."""

    def __init__(
        self,
        max_jump_mm=45.0,
        max_hold_frames=2,
        alpha=0.75,
        beta=0.25,
        vel_decay=0.85,
        default_dt_s=1.0 / 60.0,
        half_len_mm=125.0,
    ):
        self.max_jump_mm = float(max_jump_mm)
        self.max_hold_frames = int(max_hold_frames)
        self.alpha = float(alpha)
        self.beta = float(beta)
        self.vel_decay = float(vel_decay)
        self.default_dt_s = float(default_dt_s)
        self.half_len_mm = float(half_len_mm)
        self.last_valid_mm = 0.0
        self.vel_mm_s = 0.0
        self.has_lock = False
        self.lost_count = 0

    def _safe_dt(self, dt_s):
        dt = self.default_dt_s if dt_s is None else float(dt_s)
        if dt < 0.005:
            return 0.005
        if dt > 0.10:
            return 0.10
        return dt

    def _clamp_pos(self, pos_mm):
        if pos_mm > self.half_len_mm:
            return self.half_len_mm
        if pos_mm < -self.half_len_mm:
            return -self.half_len_mm
        return pos_mm

    def update(self, measured_mm, dt_s=None):
        dt = self._safe_dt(dt_s)
        if measured_mm is not None:
            m = float(measured_mm)
            if not self.has_lock:
                self.last_valid_mm = m
                self.vel_mm_s = 0.0
                self.has_lock = True
                self.lost_count = 0
                return m, True
            pred = self.last_valid_mm + self.vel_mm_s * dt
            jump_limit = self.max_jump_mm * (1 + self.lost_count)
            if abs(m - pred) > jump_limit:
                return self._handle_miss(dt)
            if self.lost_count > 0 and abs(m - pred) > self.max_jump_mm:
                self.last_valid_mm = self._clamp_pos(m)
                self.vel_mm_s = 0.0
                self.lost_count = 0
                return self.last_valid_mm, True
            residual = m - pred
            pos = self._clamp_pos(pred + self.alpha * residual)
            vel = self.vel_mm_s + (self.beta / dt) * residual
            if vel > 1500.0:
                vel = 1500.0
            elif vel < -1500.0:
                vel = -1500.0
            self.last_valid_mm = pos
            self.vel_mm_s = vel
            self.lost_count = 0
            return pos, True
        return self._handle_miss(dt)

    def _handle_miss(self, dt):
        if self.has_lock and self.lost_count < self.max_hold_frames:
            self.lost_count += 1
            pred = self._clamp_pos(self.last_valid_mm + self.vel_mm_s * dt)
            self.vel_mm_s *= self.vel_decay
            self.last_valid_mm = pred
            return pred, True
        self.has_lock = False
        self.lost_count = 0
        self.vel_mm_s = 0.0
        return 0.0, False
