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
    """Derive bright steel-ball grayscale lower threshold from ROI background median."""
    thr = int(round(float(bg_median) + float(offset)))
    if thr < int(min_thr):
        thr = int(min_thr)
    elif thr > int(max_thr):
        thr = int(max_thr)
    return thr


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
    max_aspect_ratio=1.6,
    min_fill_ratio=0.45,
    min_mean_luma=80.0,
    max_mean_luma=255.0,
    prev_pos_mm=None,
):
    """Select the best bright steel ball on matte black tape using roundness and fan envelope."""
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
    """Temporal jump rejection and short hold-over for lost ball frames."""

    def __init__(self, max_jump_mm=45.0, max_hold_frames=2):
        self.max_jump_mm = float(max_jump_mm)
        self.max_hold_frames = int(max_hold_frames)
        self.last_valid_mm = 0.0
        self.has_lock = False
        self.lost_count = 0

    def update(self, measured_mm):
        if measured_mm is not None:
            m = float(measured_mm)
            jump_limit = self.max_jump_mm * (1 + self.lost_count)
            if self.has_lock and abs(m - self.last_valid_mm) > jump_limit:
                return self._handle_miss()
            self.last_valid_mm = m
            self.has_lock = True
            self.lost_count = 0
            return m, True
        return self._handle_miss()

    def _handle_miss(self):
        if self.has_lock and self.lost_count < self.max_hold_frames:
            self.lost_count += 1
            return self.last_valid_mm, True
        self.has_lock = False
        self.lost_count = 0
        return 0.0, False
