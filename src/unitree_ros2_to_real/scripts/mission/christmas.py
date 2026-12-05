"""Box approach followed by manual RL. No navigation goals or grasp/close cycle."""
import math

from .core import Mission, TERMINAL


class ChristmasMission(Mission):
    def __init__(self, cfg, session):
        super().__init__(cfg, session)
        self.box_plan_id = 0
        self.box_hold_q = None

    def start_box(self, now):
        if self.state != 'WAIT_GOAL':
            return False, 'BOX_START_REQUIRES_WAITING'
        if not all(self.fresh(n, now) for n in ('r3', 'nav', 'owner', 'perception', 'scene', 'base', 'legs')):
            return False, 'BOX_START_INPUT_STALE'
        r3, owner, nav = (self.inputs[n] for n in ('r3', 'owner', 'nav'))
        if (r3.get('operation_profile') != 'christmas' or r3.get('state') != 'ACTIVE'
                or r3.get('phase') != 'RL_ZERO' or r3.get('fault_latched')
                or r3.get('motion_command') != [0, 0, 0]
                or not owner.get('arm_home_ready') or not owner.get('feedback_ready')
                or not owner.get('target_valid') or not nav.get('navigation_ready')
                or not self.inputs['perception'].get('ready')):
            return False, 'BOX_START_NOT_READY'
        if (r3.get('controller_session_id') != self.r3_session
                or owner.get('owner_session_id') != self.owner_session
                or nav.get('session_id') != self.nav_session
                or r3.get('navigation_session_id') != self.nav_session):
            return False, 'BOX_START_SESSION_CHANGED'
        error = self.scene_error(now)
        if error:
            return False, error
        self.revision += 1  # Local task identity, never a forged navigation goal.
        self.started = self.goal_reached = now
        self.stable_since = None
        self.transition('BASE_SETTLE', now, 'BOX_SEARCH_REQUESTED')
        return True, 'BOX_SEARCH_ACCEPTED'

    def wait_goal_step(self, now, ros_now_ns, active):
        # A map click cannot start this mode. Only the explicit start service.
        if not active:
            self.cancel(now, 'R3_AUTHORITY_REVOKED')
        else:
            self.reason = 'WAIT_BOX_SEARCH_COMMAND'
        return self.drain()

    def request(self, operation, now):
        if operation not in ('scan_pose', 'box_approach', 'home'):
            raise ValueError('CHRISTMAS_OPERATION_FORBIDDEN:' + operation)
        super().request(operation, now)

    def scan_home_plan(self):
        # An arbitrary new joint pose has no unchecked HOME authorization.
        return None

    def done_motion(self, operation, now):
        if operation == 'scan_pose':
            self.transition('ARM_SEARCH', now, 'BOX_SCAN_POSE_CONFIRMED')
            self.detect_at = now + self.cfg['search']['settle_s']
        elif operation == 'box_approach':
            owner = self.inputs['owner']
            self.box_plan_id = owner['mission_id']
            self.box_hold_q = list(owner['q'])
            self.transition('BOX_PUSH_READY', now, 'RELEASE_STICKS_THEN_MANUAL_RL')
        else:
            super().done_motion(operation, now)

    def hold_error(self, now):
        if not all(self.fresh(n, now) for n in ('r3', 'nav', 'owner', 'perception', 'base', 'legs', 'scene')):
            return 'BOX_HOLD_INPUT_STALE'
        r3, nav, owner = (self.inputs[n] for n in ('r3', 'nav', 'owner'))
        if (r3.get('operation_profile') != 'christmas' or r3.get('state') != 'ACTIVE'
                or r3.get('phase') not in ('RL_ZERO', 'RL_ACTIVE') or r3.get('fault_latched')):
            return 'R3_AUTHORITY_REVOKED'
        if (r3.get('controller_session_id') != self.r3_session
                or r3.get('navigation_session_id') != self.nav_session
                or nav.get('session_id') != self.nav_session
                or owner.get('owner_session_id') != self.owner_session):
            return 'BOX_HOLD_SESSION_CHANGED'
        if (not nav.get('navigation_ready') or not owner.get('feedback_ready')
                or not owner.get('target_valid') or owner.get('gripper_command_active')
                or owner.get('mission_state') != 'SUCCEEDED'
                or owner.get('mission_id') != self.box_plan_id):
            return 'BOX_HOLD_UNCONFIRMED'
        q = owner.get('q', [])
        if (self.box_hold_q is None or len(q) != 7
                or any(not math.isfinite(v) for v in q)
                or max(abs(a-b) for a, b in zip(q, self.box_hold_q)) > self.cfg['execution']['joint_reached_tolerance_rad']):
            return 'BOX_HOLD_POSE_CHANGED'
        if self.inputs['base'].get('tilt_rad', math.inf) > self.cfg['settle']['max_tilt_rad']:
            return 'BOX_HOLD_TILT_UNSAFE'
        return self.scene_error(now)

    def step(self, now, ros_now_ns):
        if self.state == 'BOX_PUSH_READY':
            error = self.hold_error(now)
            if error:
                self.cancel(now, error, True)
            return self.drain()
        return super().step(now, ros_now_ns)

    def status(self, now):
        result = super().status(now)
        result.update(task_mode='christmas', box_plan_id=self.box_plan_id,
                      box_hold_q=self.box_hold_q,
                      can_start_box=self.state == 'WAIT_GOAL',
                      manual_rl_allowed=self.state == 'BOX_PUSH_READY' and not self.hold_error(now))
        return result
