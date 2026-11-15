"""Spawn-importable bounded fake; no geometry, ROS, SDK or actuators."""
import os
import time


class Checker:
    def __init__(self,cfg):
        self.last_stats={};self.last_reason='';self.last_failure={}
        self.cancel_reason='';self.cancel_check=None;self.work_deadline_ns=None
        self.check_timeout_s=cfg.get('timeout_s');self.cfg=cfg

    def check_deadline(self):
        from mission.collision import CollisionCancelled
        if self.cancel_check is not None:self.cancel_check()
        if self.cancel_reason:raise CollisionCancelled('COLLISION_CANCELLED:'+self.cancel_reason)

    def failure(self,reason):
        self.last_reason=reason;self.last_failure=dict(reason=reason);return False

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


def make_checker(cfg,geometry):
    if cfg.get('start_error'):raise ValueError('test startup error')
    time.sleep(cfg.get('start_delay',0.))
    return Checker(cfg)
