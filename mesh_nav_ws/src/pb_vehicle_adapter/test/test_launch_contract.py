"""Launch contract for the remaining navigation entries.

MeshNav and SCAN share one simulation. SCAN does not start a second Gazebo,
and neither entry still selects JIE or DDDMR.
"""

import os

from ament_index_python.packages import get_package_share_directory


LAUNCH_DIR = os.path.join(get_package_share_directory("pb_vehicle_adapter"), "launch")


def _read(name):
    with open(os.path.join(LAUNCH_DIR, name + ".launch.py"), encoding="utf-8") as stream:
        return stream.read()


def test_entries_are_meshnav_and_scan():
    names = sorted(
        name[: -len(".launch.py")]
        for name in os.listdir(LAUNCH_DIR)
        if name.endswith(".launch.py")
    )
    assert names == ["meshnav_pb_sim", "scan_pb_sim"]


def test_meshnav_starts_simulation_only_when_asked():
    text = _read("meshnav_pb_sim")
    assert 'IfCondition(LaunchConfiguration("start_sim"))' in text
    assert 'UnlessCondition(LaunchConfiguration("start_sim"))' in text
    assert "jie" not in text
    assert "dddmr" not in text


def test_scan_reuses_the_simulation_and_selects_its_velocity_source():
    text = _read("scan_pb_sim")
    assert '"start_navigation": "false"' in text
    assert '"control_source": "scan"' in text
    assert "jie" not in text
    assert "dddmr" not in text
