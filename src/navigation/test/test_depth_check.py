import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location("depth_check", Path(__file__).parents[3] / "scripts" / "depth_check.py")
depth_check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(depth_check)


def test_empty_view_passes_and_each_failure_is_named():
    assert depth_check.verdict(300, 10, 0, 0) == (True, [])
    passed, reasons = depth_check.verdict(300, 60, 4, 7)
    assert not passed and len(reasons) == 3
    assert not depth_check.verdict(0, 0, 0, 0)[0]  # no camera is not a pass


def test_reads_the_drones_settings():
    p = depth_check.load_parameters("widow")
    assert p["map.min_range_m"] == 1.0 and p["map.min_points"] == 3 and p["obstacle_threshold_m"] == 2.0
