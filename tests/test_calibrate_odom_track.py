import importlib.util
import math
import subprocess
import sys
from pathlib import Path

import pytest

TOOL_PATH = Path(__file__).resolve().parents[1] / "tools" / "calibrate_odom_track.py"
RADIUS_M = 0.0325
TRACK_M = 0.17


@pytest.fixture(scope="module")
def tool():
    spec = importlib.util.spec_from_file_location("calibrate_odom_track", TOOL_PATH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def gate_results(tool, runs):
    return {name: passed for name, passed, _ in tool.check_gates(runs)}


def synthetic_turn(tool, label, yaw_rad, track_m=TRACK_M, radius_m=0.3):
    """Curva ideal de raio `radius_m` no eixo traseiro, com bitola efetiva `track_m`."""
    centre = abs(yaw_rad) * radius_m
    half = abs(yaw_rad) * track_m / 2
    left, right = (centre - half, centre + half) if yaw_rad > 0 else (centre + half, centre - half)
    return tool.Turn(label, left, right, yaw_rad)


def test_the_tool_imports_without_ros_in_a_fresh_interpreter():
    code = (f"import importlib.util as u, sys; s = u.spec_from_file_location('t', r'{TOOL_PATH}'); m = u.module_from_spec(s); "
            "s.loader.exec_module(m); sys.exit(int('rclpy' in sys.modules))")
    environment = {"PYTHONPATH": __import__("os").pathsep.join(str(p) for p in sorted((TOOL_PATH.parents[1] / "src").iterdir()))}
    assert subprocess.run([sys.executable, "-c", code], env=environment, check=False).returncode == 0


def test_yaw_rate_matches_the_bridge_formula(tool):
    assert tool.yaw_rate_rad_s(0.29, 0.5236, 0.148245) == pytest.approx(0.29 * math.tan(0.5236) / 0.148245)


def test_the_maneuver_has_2_straights_and_4_turns_per_side_with_1_m_legs(tool):
    steps = tool.plan_maneuver(0.29, 0.45, 0.5236, 0.148245)
    assert [step.label for step in steps if step.label.startswith("straight")] == ["straight1", "straight2"]
    lefts = [step for step in steps if step.label.startswith("left")]
    rights = [step for step in steps if step.label.startswith("right")]
    assert len(lefts) == len(rights) == 4
    assert all(step.yaw_rate_rad_s > 0 for step in lefts) and all(step.yaw_rate_rad_s < 0 for step in rights)
    for step in lefts + rights:
        assert abs(step.yaw_rate_rad_s) * step.duration_s == pytest.approx(math.pi / 2)
    scaled = tool.plan_maneuver(0.29, 0.45, 0.5236, 0.148245, turn_scale=1.2)
    assert [s.duration_s for s in scaled if s.label == "left1"] == pytest.approx([1.2 * lefts[0].duration_s])
    legs = [step for step in steps if step.label.startswith("leg_")]
    assert len(legs) == 8 and all(step.speed_m_s * step.duration_s == pytest.approx(1.0) for step in legs)
    assert steps[0].speed_m_s * steps[0].duration_s == pytest.approx(2.0)


def test_fit_recovers_the_effective_track_on_both_sides(tool):
    turns = [synthetic_turn(tool, f"left{i}", math.pi / 2) for i in range(4)]
    turns += [synthetic_turn(tool, f"right{i}", -math.pi / 2) for i in range(4)]
    straights = [tool.Turn("straight1", 2.0, 2.0, 0.0), tool.Turn("straight2", 2.0, 2.0, 0.0)]
    calibration = tool.fit_track(turns, straights)
    assert calibration.b_left_m == pytest.approx(TRACK_M)
    assert calibration.b_right_m == pytest.approx(TRACK_M)
    assert calibration.b_eff_m == pytest.approx(TRACK_M)
    assert calibration.straight_drift_rad_per_m == pytest.approx(0.0)
    assert calibration.turns == 8


def test_fit_reports_the_straight_drift_per_metre_of_wheel_path(tool):
    turns = [synthetic_turn(tool, "left1", 1.5), synthetic_turn(tool, "right1", -1.5)]
    straights = [tool.Turn("straight1", 2.0, 2.0, 0.01), tool.Turn("straight2", 2.0, 2.0, 0.01)]
    assert tool.fit_track(turns, straights).straight_drift_rad_per_m == pytest.approx(0.02 / 4.0)


def test_fit_rejects_runs_without_both_turn_directions_or_without_turning(tool):
    with pytest.raises(ValueError):
        tool.fit_track([synthetic_turn(tool, "left1", 1.5)], [])
    with pytest.raises(ValueError):
        tool.fit_track([tool.Turn("left1", 0.0, 0.0, 0.0), tool.Turn("right1", 0.0, 0.0, -0.1)], [])


def test_interpolation_and_unwrapping_cross_the_pi_boundary(tool):
    yaw = tool.unwrap([3.0, 3.1, -3.1, -3.0])
    assert yaw == pytest.approx([3.0, 3.1, 2 * math.pi - 3.1, 2 * math.pi - 3.0])
    assert tool.interpolate([0.0, 1.0], [0.0, 2.0], 0.25) == pytest.approx(0.5)
    assert tool.interpolate([0.0, 1.0], [0.0, 2.0], 5.0) == 2.0 and tool.interpolate([0.0, 1.0], [0.0, 2.0], -1.0) == 0.0


def test_measure_turn_uses_the_matched_window_in_sim_time(tool):
    track_m = 0.18
    joints = [(t, 0.0, 0.0) for t in (0.0, 1.0)]
    joints += [(1.0 + k * 0.1, 2.0 * k * 0.1, 3.0 * k * 0.1) for k in range(1, 21)]
    pose = [(t, 0.0, 0.0, (3.0 - 0.0 * t)) for t in (0.0, 1.0)]
    yaw_rate = RADIUS_M * (3.0 - 2.0) / track_m
    pose += [(1.0 + k * 0.1, 0.0, 0.0, 3.0 + yaw_rate * k * 0.1 - (2 * math.pi if 3.0 + yaw_rate * k * 0.1 > math.pi else 0.0))
             for k in range(1, 21)]
    turn = tool.measure_turn(tool.Segment("left1", 1.0, 3.0), joints, pose, RADIUS_M)
    assert turn.left_m == pytest.approx(RADIUS_M * 4.0) and turn.right_m == pytest.approx(RADIUS_M * 6.0)
    assert turn.yaw_rad == pytest.approx(yaw_rate * 2.0)
    assert (turn.right_m - turn.left_m) / turn.yaw_rad == pytest.approx(track_m)


def test_gates_pass_for_two_close_runs_and_fail_for_each_violation(tool):
    good = tool.Calibration(0.170, 0.171, 0.1705, 0.001, 8)
    near = tool.Calibration(0.1695, 0.1705, 0.1700, -0.002, 8)
    assert all(passed for _, passed, _ in tool.check_gates([good, near]))
    assert tool.proposed_value_m([good, near]) == 0.1703
    bad_side = tool.Calibration(0.160, 0.180, 0.1705, 0.001, 8)
    assert not gate_results(tool, [bad_side, good])["run1 lados"]
    drifting = tool.Calibration(0.170, 0.171, 0.1705, 0.01, 8)
    assert not gate_results(tool, [drifting, good])["run1 deriva"]
    out_of_range = tool.Calibration(0.20, 0.20, 0.20, 0.0, 8)
    assert not gate_results(tool, [out_of_range, good])["run1 faixa"]
    far = tool.Calibration(0.175, 0.176, 0.1755, 0.0, 8)
    assert not gate_results(tool, [good, far])["entre execuções"]


def test_calib_line_round_trips_through_the_parser(tool):
    calibration = tool.Calibration(0.17, 0.171, 0.1705, 0.0012, 8)
    parsed = tool.parse_calib_lines("ruído\n" + calibration.line() + "\nmais ruído")
    assert len(parsed) == 1 and parsed[0].b_eff_m == pytest.approx(0.1705) and parsed[0].turns == 8


def synthetic_yaw_pose(headings):
    """Amostras a 100 Hz: retas e curvas suaves entre rumos cardeais (rad), uma a cada 2 s."""
    rows = []
    t = 0.0
    previous = headings[0]
    for heading in headings:
        if heading != previous:
            for k in range(1, 151):
                rows.append((t, 0.0, 0.0, previous + (heading - previous) * k / 150))
                t += 0.01
            previous = heading
        for _ in range(200):
            rows.append((t, 0.0, 0.0, heading))
            t += 0.01
    return [(a, b, c, math.atan2(math.sin(d), math.cos(d))) for a, b, c, d in rows]


def test_turn_windows_follow_the_real_heading_across_the_pi_boundary(tool):
    quarter = math.pi / 2
    pose = synthetic_yaw_pose([math.pi, math.pi + quarter, math.pi, math.pi, math.pi + quarter])
    windows = tool.find_turn_windows(pose)
    assert len(windows) == 3
    assert all(1.4 <= w.t1_s - w.t0_s <= 1.7 for w in windows)


def test_a_wobble_that_returns_to_the_same_cardinal_is_not_a_turn(tool):
    pose = [(k * 0.01, 0.0, 0.0, 0.2 * math.sin(k * 0.02) if k < 300 else 0.0) for k in range(600)]
    assert tool.find_turn_windows(pose) == []


def test_mission_fit_reports_min_max_and_the_right_turn_separately(tool):
    turns = [synthetic_turn(tool, "turn1", 1.55, track_m=0.17), synthetic_turn(tool, "turn2", -1.55, track_m=0.169),
             synthetic_turn(tool, "turn3", 1.55, track_m=0.171)]
    b_eff, b_min, b_max, b_right = tool.fit_mission(turns)
    assert b_min == pytest.approx(0.169) and b_max == pytest.approx(0.171) and b_right == pytest.approx(0.169)
    assert b_eff == pytest.approx(0.17)
    assert "turns=3" in tool.mission_line(turns)


def test_mission_gates(tool):
    assert all(passed for _, passed, _ in tool.check_mission_gates([0.1700, 0.1705]))
    assert not all(passed for _, passed, _ in tool.check_mission_gates([0.1700, 0.1760]))
    assert not all(passed for _, passed, _ in tool.check_mission_gates([0.1850, 0.1850]))
