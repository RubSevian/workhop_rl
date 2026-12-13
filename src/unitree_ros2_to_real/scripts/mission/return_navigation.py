"""!
@brief Track one explicitly requested return to the saved start pose within the same localization
    epoch.

@details Pure mission logic: effects are returned to the ROS adapter. It does not own motor output
    or invoke hardware APIs.
"""
import copy
import math

RETURN_PHASES = frozenset(('RETURN_NAV_PREPARE', 'RETURN_NAVIGATING', 'RETURN_NAV_SETTLE'))
HOME_RESULTS = frozenset(('GRASP_PRESUMED_SUCCESS', 'TARGET_NOT_GRASPED',
                          'OBJECT_NOT_FOUND', 'GRASP_UNREACHABLE', 'MISSION_COMPLETED_UNVERIFIED'))


class ReturnNavigation:
    """!
    @brief Keep the saved start, return goal identity and final arrival-quality confirmation.
    """
    def __init__(self):
        """!
        @brief Initialize an unrequested return with no saved departure or arrival evidence.
        """
        self.candidate = None
        self.start = None
        self.request_ns = 0
        self.goal_stamp_ns = 0
        self.goal_revision = None
        self.last_send = 0.
        self.loaded = False
        self.reached_at = None
        self.zero_since = None
        self.finished_ns = None
        self.closure = None
        self.arrival_limits = None
        self.error_xy_m = None
        self.settle_quality = None
        self.completion_quality = None
        self.zero_after_ns = 0

    def observe_departure(self, mission, now, goal_stamp_ns=None):
        """!
        @brief Cache a fresh stopped pose preceding the outbound operator goal.

        @details The candidate is copied only with RL_ZERO and a zero movement command. ROS capture
            time and host receipt time keep their separate clock domains.
        @param mission Mission engine supplying current scene, authority and freshness checks.
        @param now Current host MONOTONIC time in seconds.
        @param goal_stamp_ns Optional outbound ROS goal timestamp in nanoseconds; freezes an
            eligible preceding pose.
        """
        scene = mission.inputs.get('scene', {})
        r3 = mission.inputs.get('r3', {})
        body = scene.get('body', {})
        if (mission.fresh('scene', now) and not mission.scene_error(now)
                and r3.get('phase') == 'RL_ZERO' and r3.get('motion_command') == [0, 0, 0]
                and (goal_stamp_ns is None or body.get('ros_ns', 0) < goal_stamp_ns)):
            self.candidate = copy.deepcopy(body)
        if goal_stamp_ns is not None:
            body = self.candidate or {}
            if (body.get('ros_ns', 0) < goal_stamp_ns
                    and 0 <= now-body.get('mono_ns', 0)/1e9 <= mission.cfg['limits']['sensor_age_s']):
                self.start = copy.deepcopy(body)
            else:
                self.start = None

    def blocker(self, m, now, *, admission=False):
        """!
        @brief Check whether this return still has fresh, same-session authority and geometry.

        @details Loaded returns require continuing GRASPED evidence. Only the matching
            already-completed goal may pass normal FAR cleanup; cancellation and stale data remain
            blockers.
        @param m Mission engine containing accepted input snapshots and their original timestamps.
        @param now Current host MONOTONIC time in seconds.
        @param admission True for an initial request; additionally requires completed HOME and a
            stopped base.
        @return An empty string when allowed, otherwise the first rejection reason code.
        """
        if self.start is None:
            return 'RETURN_START_POSE_UNAVAILABLE'
        if admission and (m.state not in HOME_RESULTS or not m.base_motion_window['home_completed_ns']):
            return 'RETURN_REQUIRES_COMPLETED_HOME'
        if not all(m.fresh(name, now) for name in ('r3', 'nav', 'owner', 'scene')):
            return 'RETURN_INPUT_STALE'
        r3, nav, owner, scene = (m.inputs[name] for name in ('r3', 'nav', 'owner', 'scene'))
        if (r3.get('state') != 'ACTIVE' or r3.get('fault_latched')
                or r3.get('operation_profile') != 'full_navigation_mission'
                or r3.get('phase') not in ('RL_ZERO', 'RL_ACTIVE')):
            return 'RETURN_R3_AUTHORITY_REVOKED'
        if (not owner.get('arm_home_ready') or not owner.get('feedback_ready')
                or not owner.get('target_valid') or m.pending is not None):
            return 'RETURN_ARM_NOT_HOME'
        # The bridge stops FAR after SUCCEEDED as normal goal cleanup. Only
        # an already acknowledged return goal may finish through that cleanup;
        # a pending cancel still blocks admission and all unfinished goals.
        goal = nav.get('goal', {})
        completion_cleanup = (
            not admission and m.state in ('RETURN_NAVIGATING', 'RETURN_NAV_SETTLE')
            and bool(self.goal_stamp_ns) and self.goal_revision is not None
            and goal.get('stamp_ns') == self.goal_stamp_ns
            and goal.get('revision') == self.goal_revision
            and goal.get('state') == 'SUCCEEDED')
        if (not nav.get('navigation_ready') or nav.get('cancel_latched')
                or (nav.get('far_cancel_pending') and not completion_cleanup)):
            return 'RETURN_NAV_UNAVAILABLE_OR_CANCELLED'
        if (nav.get('session_id') != m.nav_session or r3.get('navigation_session_id') != m.nav_session
                or r3.get('controller_session_id') != m.r3_session
                or owner.get('owner_session_id') != m.owner_session
                or scene['body'].get('navigation_session_id') != self.start['navigation_session_id']
                or scene['body'].get('tf_revision') != self.start['tf_revision']):
            return 'RETURN_LOCALIZATION_OR_OWNER_EPOCH_CHANGED'
        error = m.scene_error(now)
        if error:
            return error
        if self.loaded and owner.get('grasp_assessment') != 'GRASPED':
            return 'RETURN_GRASP_NO_LONGER_CONFIRMED'
        if admission and (r3.get('phase') != 'RL_ZERO' or r3.get('motion_command') != [0, 0, 0]):
            return 'RETURN_REQUIRES_RL_ZERO'
        return ''

    def request(self, m, now):
        """!
        @brief Admit one operator-requested return after measured arm HOME.
        @param m Mission engine whose state and input ownership are checked.
        @param now Current host MONOTONIC time in seconds.
        @return A pair (accepted, reason); acceptance enters preparation and does not directly move
            the base.
        """
        if self.request_ns:
            return False, 'RETURN_ALREADY_REQUESTED'
        error = self.blocker(m, now, admission=True)
        if error:
            return False, error
        self.loaded = m.state == 'GRASP_PRESUMED_SUCCESS'
        if self.loaded and m.inputs['owner'].get('grasp_assessment') != 'GRASPED':
            return False, 'RETURN_GRASP_NO_LONGER_CONFIRMED'
        self.request_ns = int(now*1e9)
        m.transition('RETURN_NAV_PREPARE', now, 'OPERATOR_RETURN_REQUEST')
        return True, 'RETURN_ACCEPTED_WAITING_FOR_NAV_HANDSHAKE'

    def target(self):
        """!
        @brief Read the saved original start position in map coordinates.
        @return The XYZ target in metres, or None when no valid departure pose was saved.
        """
        return [self.start['map_vehicle'][i][3] for i in range(3)] if self.start else None

    def arrival_error(self, m, goal, now):
        """!
        @brief Validate pinned goal radii and classify the current measured return distance.

        @details Uses the greater of NAV and coherent-scene XY distances. Crossing the desired
            radius retains an ACCEPTABLE warning and resets confirmation; exceeding the declared
            outer radius rejects arrival. This helper relies on blocker() for source freshness.
        @param m Mission engine with already validated fresh inputs from the matching sessions.
        @param goal NAV goal status carrying distance, active radius and optional desired/acceptable
            radii.
        @param now Current host MONOTONIC time in seconds, used for a new zero-acknowledgment
            boundary.
        @return An empty string when arrival evidence is acceptable, otherwise a rejection reason.
        """
        desired = goal.get('desired_tolerance_m', goal.get('tolerance_m'))
        acceptable = goal.get('acceptable_tolerance_m', desired)
        active = goal.get('tolerance_m')
        distance = goal.get('error_xy_m')
        if (any(type(v) not in (int, float) or not math.isfinite(v)
                for v in (desired, acceptable, active, distance))
                or not 0 < desired <= acceptable or active not in (desired, acceptable)
                or distance < 0 or goal.get('completion_quality') not in (None, 'DESIRED', 'ACCEPTABLE')):
            return 'RETURN_ARRIVAL_EVIDENCE_INVALID'
        limits = (desired, acceptable)
        if self.arrival_limits is not None and limits != self.arrival_limits:
            return 'RETURN_GOAL_TOLERANCE_CHANGED'
        self.arrival_limits = limits
        current = m.inputs['scene']['body']['map_vehicle']
        target = self.target()
        measured = math.hypot(current[0][3]-target[0], current[1][3]-target[1])
        if not math.isfinite(measured):
            return 'RETURN_ARRIVAL_EVIDENCE_INVALID'
        self.error_xy_m = max(distance, measured)
        if self.error_xy_m > acceptable:
            return 'RETURN_LEFT_GOAL_TOLERANCE'
        quality = ('ACCEPTABLE' if distance > desired or measured > desired
                   or goal.get('completion_quality') == 'ACCEPTABLE' or active > desired else 'DESIRED')
        # A recorded deviation is retained for the whole final confirmation.
        # Crossing back into the desired radius must not erase the warning.
        if self.settle_quality is None or self.settle_quality == 'DESIRED' and quality == 'ACCEPTABLE':
            self.settle_quality = quality
            self.zero_since = None
            self.zero_after_ns = int(now*1e9)
        return ''

    def step(self, m, now, ros_now_ns):
        """!
        @brief Advance the return handshake, navigation or stopped-arrival confirmation.

        @details A matched NAV success still needs a post-decision RL_ZERO acknowledgment and the
            configured confirmation delay. Final quality may downgrade to ACCEPTABLE without issuing
            a new movement goal. Session, grasp, freshness and outer-radius failures cancel the
            mission.
        @param m Mission engine whose state and queued effects may be updated.
        @param now Current host MONOTONIC time in seconds.
        @param ros_now_ns Current ROS time in nanoseconds, used only when stamping a new return
            goal.
        @return The drained mission effects; the caller performs any ROS service or publication
            work.
        """
        error = self.blocker(m, now)
        if error:
            m.cancel(now, error, True)
            return m.drain()
        nav = m.inputs['nav']; goal = nav['goal']
        if m.state == 'RETURN_NAV_PREPARE':
            if now-self.request_ns/1e9 > 5.:
                m.cancel(now, 'RETURN_GOAL_HANDSHAKE_TIMEOUT', True)
            elif (nav.get('return_request_ns') == self.request_ns and nav.get('base_locked') is False):
                if not self.goal_stamp_ns:
                    self.goal_stamp_ns = ros_now_ns
                if goal.get('stamp_ns') == self.goal_stamp_ns and goal.get('state') in ('REQUESTED', 'ACTIVE', 'REPLANNING', 'ARRIVAL_CONFIRMING', 'SUCCEEDED'):
                    self.goal_revision = goal['revision']
                    m.revision, m.goal_stamp = self.goal_revision, self.goal_stamp_ns
                    m.transition('RETURN_NAVIGATING', now)
                elif now-self.last_send >= .2:
                    self.last_send = now
                    m.effects.append(('return_navigation_goal', dict(target=self.target(), stamp_ns=self.goal_stamp_ns)))
        else:
            timeout = m.cfg['execution']['navigation_timeout_s']
            if timeout is not None and now-self.request_ns/1e9 > timeout:
                m.cancel(now, 'RETURN_NAV_TIMEOUT', True)
                return m.drain()
            if goal.get('stamp_ns') != self.goal_stamp_ns or goal.get('revision') != self.goal_revision:
                m.cancel(now, 'RETURN_GOAL_REPLACED', True)
            elif goal.get('state') == 'SUCCEEDED':
                if self.reached_at is None:
                    self.reached_at = now
                    m.transition('RETURN_NAV_SETTLE', now)
                error = self.arrival_error(m, goal, now)
                if error:
                    m.cancel(now, error, True)
                    return m.drain()
                if now-self.reached_at > m.cfg['settle']['timeout_s']:
                    m.cancel(now, 'RETURN_SETTLE_TIMEOUT', True)
                    return m.drain()
                if self.settle_quality == 'ACCEPTABLE':
                    m.reason = 'RETURN_ACCEPTABLE_CONFIRMATION'
                r3 = m.inputs['r3']
                zero = (r3.get('phase') == 'RL_ZERO' and r3.get('motion_command') == [0, 0, 0]
                        and r3.get('observed_ns', 0) >= self.zero_after_ns)
                self.zero_since = (now if self.zero_since is None else self.zero_since) if zero else None
                if self.zero_since is not None and now-self.zero_since >= m.cfg['settle']['min_stable_s']:
                    current = m.inputs['scene']['body']['map_vehicle']; start = self.start['map_vehicle']
                    delta = [current[i][3]-start[i][3] for i in range(3)]
                    yaw = lambda matrix: math.atan2(matrix[1][0], matrix[0][0])
                    self.closure = dict(delta_xyz_m=delta, distance_xy_m=math.hypot(*delta[:2]),
                        yaw_error_rad=math.remainder(yaw(current)-yaw(start), 2*math.pi),
                        orientation_restored=False, external_ground_truth=False)
                    self.finished_ns = int(now*1e9)
                    self.completion_quality = self.settle_quality
                    m.transition('RETURNED_TO_START', now,
                                 'RETURN_ARRIVED_ACCEPTABLE' if self.completion_quality == 'ACCEPTABLE' else '')
            elif goal.get('state') not in ('REQUESTED', 'ACTIVE', 'REPLANNING', 'ARRIVAL_CONFIRMING'):
                m.cancel(now, 'RETURN_NAV_'+str(goal.get('state')), True)
        return m.drain()

    def status(self):
        """!
        @brief Describe the saved return target and final-quality confirmation.
        @return A status mapping with original clock-domain stamps, radii/distances in metres,
            quality and closure. Completion fields stay unset until return confirmation finishes.
        """
        return dict(start=self.start, request_ns=self.request_ns, goal_stamp_ns=self.goal_stamp_ns,
                    goal_revision=self.goal_revision, loaded=self.loaded, finished_ns=self.finished_ns,
                    closure=self.closure, completion_quality=self.completion_quality,
                    settle_quality=self.settle_quality, error_xy_m=self.error_xy_m,
                    desired_tolerance_m=self.arrival_limits[0] if self.arrival_limits else None,
                    acceptable_tolerance_m=self.arrival_limits[1] if self.arrival_limits else None)
