## @file callback_watchdog_test.py
# @brief Diagnostic-only watchdog lifecycle; no ROS, camera or actuators.
"""Diagnostic-only watchdog lifecycle; no ROS, camera or actuators."""
from pathlib import Path
import sys
from unittest.mock import Mock

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from mission.callback_watchdog import CallbackWatchdog


## @brief Verify that missing directory and repeated beats reuse one thread.
# @param tmp_path Tmp path supplied to `CallbackWatchdog` by this helper.
def test_missing_directory_and_repeated_beats_reuse_one_thread(tmp_path):
    dump=Mock();now=[10.]
    watchdog=CallbackWatchdog(tmp_path/'new/state/trace.log',1.,clock=lambda:now[0],dump=dump)
    try:
        thread=watchdog.thread
        now[0]=100.;watchdog.check();dump.assert_not_called()
        now[0]=10.
        for _ in range(1000):watchdog.beat()
        assert watchdog.thread is thread and thread.is_alive()
        now[0]=10.99;watchdog.check();dump.assert_not_called()
        now[0]=11.01;watchdog.check();dump.assert_called_once()
        now[0]=12.;watchdog.check();dump.assert_called_once()
        watchdog.beat()
        now[0]=13.01;watchdog.check();assert dump.call_count==2
        assert watchdog.error==''
    finally:watchdog.close()
    assert not thread.is_alive() and watchdog.file.closed


## @brief Verify that bad path is diagnostic and does not prevent heartbeat.
# @param tmp_path Synthetic tmp path used to exercise this fixture specified acceptance/rejection branch.
def test_bad_path_is_diagnostic_and_does_not_prevent_heartbeat(tmp_path):
    path=tmp_path/'file';path.write_text('occupied')
    watchdog=CallbackWatchdog(path/'trace.log',1.)
    assert watchdog.error and watchdog.thread is None
    watchdog.beat();watchdog.check();watchdog.close()


## @brief Verify that dump failure is recorded once per stall.
# @param tmp_path Tmp path supplied to `CallbackWatchdog` by this helper.
def test_dump_failure_is_recorded_once_per_stall(tmp_path):
    now=[10.];dump=Mock(side_effect=OSError('full disk'))
    watchdog=CallbackWatchdog(tmp_path/'trace.log',1.,clock=lambda:now[0],dump=dump)
    try:
        watchdog.beat()
        now[0]=12.;watchdog.check();watchdog.check()
        assert watchdog.error=='full disk' and dump.call_count==1
    finally:watchdog.close()
