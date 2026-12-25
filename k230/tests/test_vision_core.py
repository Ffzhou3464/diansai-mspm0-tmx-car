import sys
from pathlib import Path
import struct

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision_core import (  # noqa: E402
    BallTracker,
    BeamCalibrator,
    compute_adaptive_gray_threshold,
    compute_beam_bg_roi,
    compute_subpixel_centroid,
    load_beam_calibration,
    pack_ball_frame,
    sample_beam_surround_luma,
    select_steel_ball_candidate,
)


def test_pack_ball_frame_protocol_alignment():
    frame = pack_ball_frame(-1234, True, seq=42)
    assert len(frame) == 8
    assert frame[0] == 0xAA
    assert frame[1] == 0x55
    pos_raw = struct.unpack_from("<h", frame, 2)[0]
    assert pos_raw == -1234
    assert frame[4] == 1
    assert frame[5] == 42
    assert frame[6] == 0
    assert frame[7] == (sum(frame[2:7]) & 0xFF)

    invalid_frame = pack_ball_frame(0, False, seq=257)
    assert invalid_frame[4] == 0
    assert invalid_frame[5] == 1
    assert invalid_frame[7] == (sum(invalid_frame[2:7]) & 0xFF)


def test_beam_calibrator_tilted_projection():
    # Tilted beam from (20, 100) to (220, 140), midpoint (120, 120)
    cal = BeamCalibrator((20, 100), (220, 140), center_pt=(120, 120), half_len_mm=125.0)
    assert abs(cal.project_mm(20, 100) - (-125.0)) < 1e-4
    assert abs(cal.project_mm(120, 120) - 0.0) < 1e-4
    assert abs(cal.project_mm(220, 140) - 125.0) < 1e-4
    assert abs(cal.project_mm(170, 130) - 62.5) < 1e-4
    assert cal.perp_distance_px(120, 120) < 1e-4


def test_select_steel_ball_candidate_rejects_glare_and_allows_fan_envelope():
    cal = BeamCalibrator((20, 120), (300, 120), half_len_mm=125.0)
    candidates = [
        # Elongated specular glare strip on beam (rejected by aspect/fill ratio)
        {"cx": 150, "cy": 120, "area": 100, "w": 30, "h": 8, "mean_luma": 240.0},
        # Off-beam object near center (rejected by narrow center envelope)
        {"cx": 160, "cy": 60, "area": 140, "w": 12, "h": 12, "mean_luma": 210.0},
        # Dark tape noise (rejected by bright-ball min_mean_luma)
        {"cx": 165, "cy": 120, "area": 140, "w": 12, "h": 12, "mean_luma": 40.0},
        # True bright steel ball near beam end while tilted > 8 deg (perp=38 px allowed by fan)
        {"cx": 295, "cy": 82, "area": 150, "w": 14, "h": 13, "mean_luma": 225.0},
    ]
    best = select_steel_ball_candidate(candidates, calibrator=cal)
    assert best is not None
    assert best["cx"] == 295


def test_ball_tracker_jump_and_lost_hold():
    tracker = BallTracker(max_jump_mm=45.0, max_hold_frames=2)
    pos, valid = tracker.update(10.0)
    assert valid and pos == 10.0

    # 60 mm jump > 45 mm single-frame gate -> rejected and held (lost_count=1)
    pos, valid = tracker.update(70.0)
    assert valid and pos == 10.0

    # After 1 lost frame, gate relaxes to 90 mm -> 70 mm is accepted and re-locks
    pos, valid = tracker.update(70.0)
    assert valid and pos == 70.0

    # Missing frames exceed max_hold_frames=2 -> invalid
    assert tracker.update(None)[1]
    assert tracker.update(None)[1]
    pos, valid = tracker.update(None)
    assert not valid and pos == 0.0


def test_adaptive_gray_threshold_bounds():
    assert compute_adaptive_gray_threshold(30) == 115
    assert compute_adaptive_gray_threshold(90) == 145
    assert compute_adaptive_gray_threshold(200) == 220


def test_load_beam_calibration_valid_and_fallback(tmp_path):
    defaults = {
        "roi": (0, 60, 320, 120),
        "p_left": (20, 120),
        "p_center": (160, 120),
        "p_right": (300, 120),
        "half_len_mm": 125.0,
        "gray_low": 130,
    }
    # Missing file falls back cleanly
    assert load_beam_calibration(str(tmp_path / "missing.json"), defaults) == defaults

    # Corrupt JSON falls back cleanly
    bad = tmp_path / "bad.json"
    bad.write_text("{not-json", encoding="utf-8")
    assert load_beam_calibration(str(bad), defaults) == defaults

    # Valid JSON overrides provided fields while rejecting out-of-range ones
    good = tmp_path / "beam_cal.json"
    good.write_text(
        '{"roi":[10,50,300,110],"p_left":[15,105],"p_center":[162,106],'
        '"p_right":[305,107],"half_len_mm":125.0,"gray_low":145}',
        encoding="utf-8",
    )
    loaded = load_beam_calibration(str(good), defaults)
    assert loaded["roi"] == (10, 50, 300, 110)
    assert loaded["p_left"] == (15, 105)
    assert loaded["p_center"] == (162, 106)
    assert loaded["p_right"] == (305, 107)
    assert loaded["gray_low"] == 145


def test_compute_beam_bg_roi_narrow_band_and_clipping():
    roi = compute_beam_bg_roi((20, 120), (300, 120), img_w=320, img_h=240, half_band_px=12)
    assert roi == (8, 108, 304, 24)
    clipped = compute_beam_bg_roi((2, 4), (318, 236), img_w=320, img_h=240, half_band_px=12)
    assert clipped == (0, 0, 320, 240)


def test_subpixel_centroid_beats_integer_precision():
    # Asymmetric bright spot centered right of x=100 (weighted mean ~100.333, 120.0).
    buf = {}
    for y in range(118, 123):
        for x in range(98, 103):
            buf[(x, y)] = 30
    buf[(100, 120)] = 200  # w = 100
    buf[(101, 120)] = 150  # w = 50
    cx, cy = compute_subpixel_centroid(lambda x, y: buf.get((x, y), 30), (99, 119, 3, 3), 100)
    assert abs(cx - (100.0 + 50.0 / 150.0)) < 1e-4
    assert abs(cy - 120.0) < 1e-4


def test_sample_beam_surround_luma_along_axis():
    cal = BeamCalibrator((20, 120), (300, 120), half_len_mm=125.0)
    # Mid-beam ball on dark matte tape (luma 35) surrounded by bright floor above/below (220).
    def mid_pixel(x, y):
        return 35 if abs(y - 120) <= 2 else 220

    assert sample_beam_surround_luma(mid_pixel, 160, 120, 6.0, cal) == 35.0

    # Endstop ball: right side (x > 296) hits bright floor (230), left side stays dark tape (40).
    def end_pixel(x, y):
        return 230 if x > 296 else 40

    assert sample_beam_surround_luma(end_pixel, 294, 120, 6.0, cal) == 40.0


def test_select_steel_ball_rejects_bright_floor_surround_and_accepts_crescent():
    cal = BeamCalibrator((20, 120), (300, 120), half_len_mm=125.0)
    candidates = [
        # Bright glare spot sitting on white floor (high surround_luma) must be rejected.
        {"cx": 160, "cy": 120, "area": 140, "w": 12, "h": 12, "mean_luma": 245.0, "surround_luma": 200.0},
        # True steel ball with crescent specular highlight (aspect 1.75, fill 0.42) on dark tape.
        {"cx": 180, "cy": 120, "area": 72, "w": 14, "h": 8, "mean_luma": 215.0, "surround_luma": 40.0},
    ]
    best = select_steel_ball_candidate(candidates, calibrator=cal)
    assert best is not None
    assert best["cx"] == 180


def test_ball_tracker_alpha_beta_predicts_on_brief_miss():
    tracker = BallTracker(max_jump_mm=45.0, max_hold_frames=2, alpha=0.75, beta=0.25, vel_decay=0.85)
    dt = 0.02
    pos0, valid0 = tracker.update(0.0, dt_s=dt)
    assert valid0 and pos0 == 0.0
    pos1, valid1 = tracker.update(4.0, dt_s=dt)
    assert valid1 and pos1 > 2.5 and tracker.vel_mm_s > 0.0
    pos2, valid2 = tracker.update(8.0, dt_s=dt)
    assert valid2 and pos2 > pos1
    vel_before_drop = tracker.vel_mm_s

    # Single dropped frame must predict forward rather than freezing stale position.
    pred, valid_drop = tracker.update(None, dt_s=dt)
    assert valid_drop and pred > pos2
    assert abs(tracker.vel_mm_s - vel_before_drop * 0.85) < 1e-4

    # Re-acquisition continues smoothly from predicted position.
    pos_reacq, valid_reacq = tracker.update(pred + 2.0, dt_s=dt)
    assert valid_reacq and pos_reacq > pred
