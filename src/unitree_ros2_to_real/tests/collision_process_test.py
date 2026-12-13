## @file collision_process_test.py
# @brief Process boundaries keep cancellation, deadlines and request identity.
"""Process boundaries keep cancellation, deadlines and request identity."""
from pathlib import Path
import sys
import threading
import time
import pytest
sys.path[:0]=[str(Path(__file__).parents[1]/'scripts'),str(Path(__file__).parent/'fixtures')]
from collision_process_fixture import Checker
from mission.collision_process import CollisionProcess
from mission.collision import CollisionCancelled,CollisionComputeTimeout


## @brief Compute worker using `CollisionProcess` and the supplied data.
# @param options Additional named values forwarded unchanged or attached to the diagnostic record.
# @return The result produced by `CollisionProcess` after the preceding validation/projection steps.
def worker(**options):
    cfg=dict(compute=dict(inference_nice=0,collision_ipc_poll_s=.02,collision_stop_timeout_s=1.,collision_io_join_timeout_s=.2),**options)
    local=Checker(cfg)
    return CollisionProcess(local,cfg,None,factory='collision_process_fixture:make_checker',startup_s=5.)


## @brief Verify that sequential replies keep identity and failure evidence.
def test_sequential_replies_keep_identity_and_failure_evidence():
    p=worker()
    try:
        assert p.check([],{},reference_ns=123)
        assert p.last_stats['reference_ns']==123 and p.last_stats['execution']=='process'
        assert not p.check([],{},True,reference_ns=456)
        assert p.last_stats['reference_ns']==456
        assert not p.check([],dict(mode='error'))
        assert p.last_reason=='COLLISION_PROCESS_ERROR:test computation error'
        assert p.check([],{})
    finally:p.close()
    assert not p.process.is_alive()


## @brief Verify that cancelled calculation cannot become home reply.
def test_cancelled_calculation_cannot_become_home_reply():
    p=worker()
    try:
        pid=p.process.pid
        cancel=threading.Timer(.06,lambda:setattr(p,'cancel_reason','OPERATOR'))
        cancel.start();started=time.monotonic()
        with pytest.raises(CollisionCancelled):p.check([],dict(delay=2.),reference_ns=123)
        cancel.join();assert time.monotonic()-started<1.5
        p.cancel_reason=''
        assert p.check([],{},reference_ns=999)
        assert p.last_stats['reference_ns']==999 and p.process.pid==pid
    finally:p.close()


## @brief Verify that expired budget remains timeout and worker can handle home.
def test_expired_budget_remains_timeout_and_worker_can_handle_home():
    p=worker(timeout_s=.05)
    try:
        with pytest.raises(CollisionComputeTimeout):p.check([],dict(delay=2.))
        assert p.check([],{})
        p.work_deadline_ns=time.monotonic_ns()-1
        with pytest.raises(CollisionComputeTimeout):p.check([],dict(delay=.2))
    finally:p.close()


## @brief Verify that generation budget exception preserves type and next reply.
# @param after_submission Synthetic after submission used to exercise this fixture specified
#   acceptance/rejection branch.
@pytest.mark.parametrize('after_submission',[False,True])
def test_generation_budget_exception_preserves_type_and_next_reply(after_submission):
    from mission.grasp_generations import GenerationBudgetExceeded
    p=worker();calls=0
    ## @brief Supply the synthetic budget behavior used by this regression fixture; delegates to
    #   `GenerationBudgetExceeded`.
    # @throws GenerationBudgetExceeded when `GRASP_GENERATION_BUDGET_EXHAUSTED`.
    def budget():
        nonlocal calls
        calls+=1
        if not after_submission or calls>=3:
            raise GenerationBudgetExceeded('GRASP_GENERATION_BUDGET_EXHAUSTED')
    try:
        pid=p.process.pid;p.cancel_check=budget
        with pytest.raises(GenerationBudgetExceeded,match='GRASP_GENERATION_BUDGET_EXHAUSTED'):
            p.check([],dict(delay=2.),reference_ns=123)
        p.cancel_check=None
        assert p.check([],{},reference_ns=999)
        assert p.last_stats['reference_ns']==999 and p.process.pid==pid
    finally:p.close()


## @brief Verify that worker exit fails closed without replaying request.
def test_worker_exit_fails_closed_without_replaying_request():
    p=worker()
    try:
        assert not p.check([],dict(mode='crash'))
        assert p.last_reason.startswith('COLLISION_PROCESS_') and not p.is_alive()
        assert not p.check([],{})
    finally:p.close()


## @brief Verify that unserializable input does not leave an unbounded wait.
def test_unserializable_input_does_not_leave_an_unbounded_wait():
    p=worker()
    try:
        started=time.monotonic()
        assert not p.check([lambda:None],{})
        assert time.monotonic()-started<1.5
        assert p.last_reason.startswith('COLLISION_PROCESS_IO:')
    finally:p.close()


## @brief Verify that unresponsive cancel is terminated and never reused.
def test_unresponsive_cancel_is_terminated_and_never_reused():
    p=worker()
    try:
        cancel=threading.Timer(.05,lambda:setattr(p,'cancel_reason','OPERATOR'))
        cancel.start()
        with pytest.raises(CollisionCancelled):p.check([],dict(mode='ignore_cancel',delay=5.))
        cancel.join();assert not p.is_alive() and not p.process.is_alive()
        p.cancel_reason='';assert not p.check([],{})
    finally:p.close()


## @brief Verify that startup failure and timeout are bounded.
def test_startup_failure_and_timeout_are_bounded():
    with pytest.raises(ValueError,match='START_FAILED'):worker(start_error=True)
    cfg=dict(compute=dict(inference_nice=0,collision_ipc_poll_s=.02,collision_stop_timeout_s=1.,collision_io_join_timeout_s=.2),start_delay=5.)
    with pytest.raises(ValueError,match='START_TIMEOUT'):
        CollisionProcess(Checker(cfg),cfg,None,factory='collision_process_fixture:make_checker',startup_s=.05)


## @brief Verify that shutdown unblocks inflight check and releases owned worker.
def test_shutdown_unblocks_inflight_check_and_releases_owned_worker():
    p=worker();close=threading.Timer(.05,p.close)
    try:
        close.start()
        with pytest.raises(CollisionCancelled):p.check([],dict(delay=5.))
        close.join(timeout=3.)
        assert not close.is_alive() and not p.process.is_alive()
    finally:p.close()
