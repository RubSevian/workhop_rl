## @file collision_process_fixture.py
# @brief Spawn-importable bounded fake; no geometry, ROS, SDK or actuators.
"""Spawn-importable bounded fake; no geometry, ROS, SDK or actuators."""
import os
import time


## @brief Simulate geometry success, rejection, delay, cancellation and startup branches in an isolated
#   worker.
class Checker:
    ## @brief Build isolated Checker test state for `last_stats`, `last_reason`, `last_failure`,
    #   `cancel_reason`, `cancel_check`.
    # @param cfg Synthetic configuration mapping selecting the fixture scenario; reads `get`.
    def __init__(self,cfg):
        self.last_stats={};self.last_reason='';self.last_failure={}
        self.cancel_reason='';self.cancel_check=None;self.work_deadline_ns=None
        self.check_timeout_s=cfg.get('timeout_s');self.cfg=cfg

    ## @brief Run the synthetic cancellation checkpoint and raise CollisionCancelled for a retained
    #   cancellation reason.
    # @throws CollisionCancelled when the explicit error branch is reached.
    def check_deadline(self):
        from mission.collision import CollisionCancelled
        if self.cancel_check is not None:self.cancel_check()
        if self.cancel_reason:raise CollisionCancelled('COLLISION_CANCELLED:'+self.cancel_reason)

    ## @brief Retain a synthetic failure reason and failure mapping, then return false.
    # @param reason Retained diagnostic/rejection reason code.
    # @return False after recording last_reason and last_failure.
    def failure(self,reason):
        self.last_reason=reason;self.last_failure=dict(reason=reason);return False

    ## @brief Simulate configured crash/error/delay branches and cancellation before returning
    #   payload-dependent synthetic validity.
    # @param points Ordered trajectory or geometry samples used by the stated checker.
    # @param scene Coherent measured body, arm and leg geometry with original source stamps.
    # @param payload Whether the trajectory collision model includes the held-object payload.
    # @param reference_ns Original reference timestamp in nanoseconds; None selects the operation default.
    # @return Boolean result of the stated validation predicate.
    # @throws ValueError when `test computation error`.
    def check(self,points,scene,payload,reference_ns=None):
        if scene.get('mode')=='crash':os._exit(3)
        if scene.get('mode')=='error':raise ValueError('test computation error')
        deadline=time.monotonic()+scene.get('delay',0.)
        self.last_stats=dict(samples=0,reference_ns=reference_ns)
        while time.monotonic()<deadline:
            if scene.get('mode')!='ignore_cancel':self.check_deadline()
            self.last_stats['samples']+=1;time.sleep(.002)
        self.check_deadline()
        self.last_reason='';self.last_failure={}
        return not payload


## @brief Simulate a configured collision-worker startup delay or failure before returning the synthetic
#   checker.
# @param cfg Synthetic configuration mapping selecting the fixture scenario; reads `get`.
# @param geometry Validated robot/gripper geometry adapter.
# @return Synthetic Checker instance used by process isolation/cancellation regressions.
# @throws ValueError when `test startup error`.
def make_checker(cfg,geometry):
    if cfg.get('start_error'):raise ValueError('test startup error')
    time.sleep(cfg.get('start_delay',0.))
    return Checker(cfg)
