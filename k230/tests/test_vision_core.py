import sys
from pathlib import Path
import struct

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from vision_core import (  # noqa: E402
    BeamCalibrator,
    BallTracker,
    pack_ball_frame,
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


def test_select_steel_ball_candidate_rejects_glare():
    cal = BeamCalibrator((20, 120), (300, 120), half_len_mm=125.0)
    candidates = [
        # Bright specular glare strip on beam
        {"cx": 150, "cy": 120, "area": 120, "w": 12, "h": 10, "mean_luma": 235.0},
        # Off-beam dark object
        {"cx": 160, "cy": 60, "area": 140, "w": 12, "h": 12, "mean_luma": 40.0},
        # True steel ball on beam
        {"cx": 195, "cy": 122, "area": 150, "w": 14, "h": 13, "mean_luma": 55.0},
    ]
    best = select_steel_ball_candidate(candidates, calibrator=cal)
    assert best is not None
    assert best["cx"] == 195


def test_ball_tracker_jump_and_lost_hold():
    tracker = BallTracker(max_jump_mm=30.0, max_hold_frames=2)
    pos, valid = tracker.update(10.0)
    assert valid and pos == 10.0

    # Sudden 80 mm jump is rejected and held for frame 1
    pos, valid = tracker.update(90.0)
    assert valid and pos == 10.0

    # Missing frame 2 still holds
    pos, valid = tracker.update(None)
    assert valid and pos == 10.0

    # Missing frame 3 exceeds max_hold_frames=2 -> invalid
    pos, valid = tracker.update(None)
    assert not valid and pos == 0.0
