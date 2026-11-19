"""Exercise the BT while the controller is accepting a path or preparing its first pose."""

import time

import pytest

from test_navigation import Harness


@pytest.mark.parametrize("feedback_arrives", [True, False])
def test_first_feedback_deadline(tmp_path, feedback_arrives):
    nav = Harness(tmp_path)
    try:
        nav.send_feedback = False
        nav.exe_accept_gate.clear()
        nav.goal()
        nav.wait(nav.exe_accept_seen.is_set)
        # 10 Hz route checks, 0.5 s pose timeout and 2 s goal acceptance timeout.
        time.sleep(0.6)
        nav.exe_accept_gate.set()
        nav.wait(lambda: len(nav.executions) == 1)
        time.sleep(0.2)
        assert not nav.state("failed")
        assert not nav.checks
        if feedback_arrives:
            nav.send_feedback = True
            nav.wait(lambda: len(nav.checks) > 0)
            nav.finish_execution.set()
            nav.wait(lambda: nav.state("succeeded"))
        else:
            nav.wait(lambda: nav.state("failed"))
            nav.wait(nav.cancel_seen.is_set)
            assert "No fresh controller pose" in nav.states[-1]["message"]
    finally:
        nav.close()
