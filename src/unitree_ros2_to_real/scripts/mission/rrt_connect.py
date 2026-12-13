## @file rrt_connect.py
# @brief Bounded bidirectional RRT-Connect; geometry and ownership stay with Mission.
"""Bounded bidirectional RRT-Connect; geometry and ownership stay with Mission.

No ROS, IK or actuator access. This is a local implementation of the algorithm,
not the OMPL binary used in the offline comparison. Every edge uses the caller's
validator; approximate paths are never returned.
"""
from __future__ import annotations
import time
import numpy as np


## @brief Internal search exhaustion, distinct from cancellation/scene failures.
class SearchBudgetExceeded(Exception):
    """Internal search exhaustion, distinct from cancellation/scene failures."""


## @brief Bound RRT search by one monotonic deadline and a shared extension count.
class SearchBudget:
    ## @brief Create the original monotonic RRT deadline and common extension counter.
    # @param timeout_s Bounded timeout in seconds.
    # @param max_extensions Maximum total RRT extensions charged to the common search budget.
    def __init__(self, timeout_s, max_extensions):
        self.started = time.monotonic()
        self.deadline = None if timeout_s is None else self.started + timeout_s
        self.max_extensions = max_extensions
        self.extensions = 0

    ## @brief Reject search work after the shared timeout or extension budget is exhausted.
    # @throws SearchBudgetExceeded when `TIME_BUDGET`.
    def check(self):
        if self.deadline is not None and time.monotonic() >= self.deadline:
            raise SearchBudgetExceeded('TIME_BUDGET')

    ## @brief Charge one extension against the common bounded search budget.
    # @throws SearchBudgetExceeded when `EXTENSION_BUDGET`.
    def extend(self):
        self.check()
        if self.extensions >= self.max_extensions:
            raise SearchBudgetExceeded('EXTENSION_BUDGET')
        self.extensions += 1


from .config import validate_rrt_config as validate_config


## @brief Yield bounded RRT-Connect work checkpoints while preserving both trees and the shared search
#   budget.
# @param start Exact initial bounded joint-coordinate vector in radians.
# @param goal Exact requested final joint-coordinate vector in radians.
# @param lower Lower joint-coordinate bounds in radians.
# @param upper Upper joint-coordinate bounds in radians.
# @param edge_valid Callable checking one joint-space edge against the existing collision contract.
# @param check_cancel Cancellation checkpoint invoked during bounded computation.
# @param budget Shared monotonic search/extension budget.
# @param range_rad Maximum joint-space extension range in radians.
# @param seed Deterministic random seed for reproducible offline search.
# @param shortcut_checks Maximum optional checked path-shortcut attempts.
# @return Generator yielding None at search work checkpoints; StopIteration.value is the exact
#   start-to-goal joint waypoints in radians, or None when no path is found.
# @throws ValueError when `INVALID_RRT_INPUT`.
def _connect_steps(start, goal, lower, upper, edge_valid, check_cancel, budget, *,
            range_rad=.35, seed=41, shortcut_checks=8):
    """Return exact start→goal waypoints or None; propagate all external errors.

    Euclidean metric in bounded joint space, no wrapping through joint limits.
    Budget is shared by all candidates in a fallback pass. Cancellation is checked
    before each extension/edge; the caller also checks it inside collision work.
    """
    start, goal, lower, upper = [np.asarray(x, dtype=float).copy() for x in (start, goal, lower, upper)]
    if (start.ndim != 1 or any(x.shape != start.shape for x in (goal, lower, upper))
            or not np.isfinite([start, goal, lower, upper]).all()
            or np.any(lower >= upper) or not np.isfinite(range_rad) or range_rad <= 0):
        raise ValueError('INVALID_RRT_INPUT')
    if any(np.any(q < lower) or np.any(q > upper) for q in (start, goal)):
        return None

    ## @brief Check cancellation/deadline and collision validity for one candidate joint-space edge.
    # @param a Edge start joint vector in radians.
    # @param b Edge end joint vector in radians.
    # @return The edge validator result after cancellation and shared-budget checks before and after the
    #   call.
    def valid(a, b):
        check_cancel(); budget.check()
        result = edge_valid(a, b)
        check_cancel(); budget.check()
        return result

    if not valid(start, start) or not valid(goal, goal):
        return None
    if np.array_equal(start, goal):
        return np.array([start, goal])
    rng = np.random.default_rng(seed)
    trees = [([start], [-1]), ([goal], [-1])]

    ## @brief Extend one RRT tree toward the selected joint target within the shared budget.
    # @param tree Existing RRT tree containing parent-linked joint configurations.
    # @param target Target coordinates or transform used by this operation.
    # @return Tuple of `index`, `True`. Tuple of `None`, `False`. Tuple of `len(vertices) - 1`, `reached`.
    def extend(tree, target):
        check_cancel(); budget.extend()
        vertices, parents = tree
        index = int(np.argmin(np.linalg.norm(np.asarray(vertices) - target, axis=1)))
        delta = target - vertices[index]
        distance = float(np.linalg.norm(delta))
        if distance == 0:
            return index, True
        reached = distance <= range_rad
        q = target.copy() if reached else vertices[index] + range_rad * delta / distance
        if not valid(vertices[index], q):
            return None, False
        vertices.append(q); parents.append(index)
        return len(vertices) - 1, reached

    ## @brief Recover the parent-linked joint path from a selected RRT node to its root.
    # @param tree Existing RRT tree containing parent-linked joint configurations.
    # @param index Zero-based index into the surrounding sample/candidate/tree collection.
    # @return The computed or retained `out[::-1]` value.
    def branch(tree, index):
        out = []
        while index >= 0:
            out.append(tree[0][index]); index = tree[1][index]
        return out[::-1]

    side = 0
    while True:
        check_cancel(); budget.check()
        a, b = trees[side], trees[1 - side]
        index, _ = extend(a, rng.uniform(lower, upper))
        yield
        if index is not None:
            while True:
                other, reached = extend(b, a[0][index])
                if other is None:
                    yield
                    break
                if reached:
                    left, right = branch(a, index), branch(b, other)
                    path = left + right[-2::-1]
                    if side == 1:
                        path.reverse()
                    # Deterministic checked shortcuts; retain a valid raw path if
                    # optional shortening runs out of budget.
                    path = np.asarray(path)
                    keep = np.ones(len(path), dtype=bool)
                    stack = [(0, len(path) - 1)]
                    try:
                        for _ in range(shortcut_checks):
                            if not stack: break
                            i, j = stack.pop()
                            if j <= i + 1: continue
                            if valid(path[i], path[j]): keep[i+1:j] = False
                            else:
                                mid = (i+j)//2
                                stack.extend([(mid,j), (i,mid)])
                    except SearchBudgetExceeded:
                        pass
                    check_cancel()
                    return path[keep]
                yield
        side = 1 - side


## @brief Resumable search: RNG, trees and a pending CONNECT survive each slice.
class ConnectSearch:
    """Resumable search: RNG, trees and a pending CONNECT survive each slice."""
    ## @brief Create a resumable bounded RRT search without eagerly replaying all extensions.
    # @param args Additional positional values forwarded to the existing callable or retained by this
    #   fixture.
    # @param kwargs Additional named values forwarded unchanged or attached to the diagnostic record.
    def __init__(self, *args, **kwargs):
        self._steps = _connect_steps(*args, **kwargs)
        self.done = False
        self.path = None

    ## @brief Advance the existing RRT generator by a bounded number of extensions.
    # @param extensions Maximum number of RRT extensions to service in this call.
    # @return The computed or retained `self.path` value.
    def advance(self, extensions):
        for _ in range(extensions):
            if self.done:
                break
            try:
                next(self._steps)
            except StopIteration as result:
                self.done, self.path = True, result.value
        return self.path


## @brief Collect bounded RRT-Connect search results while propagating cancellation and checker errors.
# @param args Additional positional values forwarded to the existing callable or retained by this fixture.
# @param kwargs Additional named values forwarded unchanged or attached to the diagnostic record.
# @return The computed or retained `search.path` value.
def connect(*args, **kwargs):
    search = ConnectSearch(*args, **kwargs)
    while not search.done:
        search.advance(1)
    return search.path


## @brief Try bounded RRT pregrasp fallbacks without bypassing complete-path admission.
# @param planning Existing read-only planning adapter with unchanged collision/admission contracts.
# @param start Measured initial arm-plus-gripper joint vector in radians.
# @param current Current measured joint configuration or retained observation.
# @param reference_ns Original reference timestamp in nanoseconds; None selects the operation default.
# @param candidates Bounded candidate set checked against the unchanged scene/owner contracts.
# @param validate_complete Callable performing full existing candidate-path admission.
# @param config Configuration values consumed by this component; no new authority is implied by loading
#   them. Reads `get`, `max_extensions`, `seed`, `range_rad`, `shortcut_checks`.
# @param records Diagnostic attempt records updated by the bounded search/generation.
# @return First candidate whose exact RRT pregrasp path passes complete admission, or None for exhausted
#   search/budget or no admissible candidate.
# @throws ValueError when `RRT_ENDPOINT_MISMATCH`.
def fallback_pregrasp(planning, start, current, reference_ns, candidates,
                      validate_complete, config, records):
    """Mission adapter: one shared search budget; full existing admission remains.

    Called only after the direct pass returns no candidate. The candidates are
    the cost-ordered pregrasp geometry rejections, not IK/staleness failures.
    """
    from .planning import CandidatePathRejected
    validate_config(config)
    budget = SearchBudget(config.get('timeout_s'), config['max_extensions'])
    bounds = planning._command_joint_bounds
    scene = planning.collision_scene(current)
    velocity = np.asarray(scene['velocity_limits'], dtype=float)[:6]
    rate = float(scene['command_rate_hz'])
    step = float(planning.cfg['collision']['sample_max_joint_step_rad'])

    ## @brief Sample and check the proposed pregrasp edge against the unchanged measured collision scene.
    # @param a Edge start arm joint vector in radians.
    # @param b Edge end arm joint vector in radians.
    # @return True when the velocity-sampled edge passes collision admission; false for
    #   CandidatePathRejected.
    def edge_valid(a, b):
        # Full checker, including enabled environment rules. The edge samples
        # satisfy velocity admission; execution is retimed by Planning.samples.
        n = max(1, int(np.ceil(max(np.max(np.abs(b-a))/step,
                                  np.max(np.abs(b-a)*rate/velocity)))))
        q = a + np.linspace(0., 1., n+1)[:, None]*(b-a)
        points = np.column_stack((q, np.full(n+1, start[6])))
        try:
            planning.checked(points, current, False, reference_ns=reference_ns)
            return True
        except CandidatePathRejected:
            return False

    prior_cancel = getattr(planning.collision, 'cancel_check', None)

    ## @brief Combine the caller cancellation checkpoint with the shared RRT budget.
    def search_cancel():
        if prior_cancel is not None:
            prior_cancel()
        budget.check()

    for index, candidate in enumerate(candidates):
        planning.collision.check_deadline()
        record = dict(candidate_cost=float(candidate.cost), seed=config['seed']+index,
                      status='SEARCHING', scope='pregrasp', implementation='local_rrt_connect')
        records.append(record)
        began = time.monotonic()
        try:
            planning.collision.cancel_check = search_cancel
            path = connect(start[:6], candidate.pregrasp_joints, bounds[:, 0], bounds[:, 1],
                           edge_valid, lambda: prior_cancel() if prior_cancel is not None else None,
                           budget, range_rad=config['range_rad'], seed=config['seed']+index,
                           shortcut_checks=config['shortcut_checks'])
            record['status'] = 'PATH_FOUND' if path is not None else 'INVALID_ENDPOINT'
        except SearchBudgetExceeded as error:
            record['status'] = str(error)
            return None
        except BaseException:
            record['status'] = 'INTERRUPTED_OR_ERROR'
            raise
        finally:
            planning.collision.cancel_check = prior_cancel
            record.update(search_s=time.monotonic()-began, total_extensions=budget.extensions)
        if path is None:
            continue
        if not np.array_equal(path[0], start[:6]) or not np.array_equal(path[-1], candidate.pregrasp_joints):
            raise ValueError('RRT_ENDPOINT_MISMATCH')
        record.update(waypoints=len(path), path_rad=path.tolist())
        # Search termination is distinct from existing final validation deadlines.
        # Check every phase, including closure and return with payload.
        began = time.monotonic()
        try:
            if validate_complete(candidate, path[1:]):
                record['status'] = 'SELECTED_COLLISION_CHECKED'
                return candidate
            record['status'] = 'FINAL_PATH_REJECTED'
        except BaseException:
            record['status'] = 'FINAL_VALIDATION_ERROR'
            raise
        finally:
            record['final_validation_s'] = time.monotonic()-began
    return None


## @brief Try checked reverse paths and bounded return RRT under one generation budget.
# @param planning Existing read-only planning adapter with unchanged collision/admission contracts.
# @param start Measured initial arm-plus-gripper joint vector in radians.
# @param current Current measured joint configuration or retained observation.
# @param reference_ns Original reference timestamp in nanoseconds; None selects the operation default.
# @param candidates Bounded candidate set checked against the unchanged scene/owner contracts.
# @param validate Candidate/result validator retaining the original admission checks.
# @param config Configuration values consumed by this component; no new authority is implied by loading
#   them. Reads `get`, `max_extensions`.
# @param records Diagnostic attempt records updated by the bounded search/generation.
# @param gripper_reference Measured/approved gripper state against which the checked path is admitted.
# @return First candidate with fully admitted outbound and return paths, or None after all
#   candidates/search budgets are exhausted.
def fallback_complete(planning, start, current, reference_ns, candidates,
                      validate, config, records, gripper_reference):
    """Try checked reverse paths before return RRT; share one generation budget.

    candidates contains (candidate, rejected phase). validate performs local
    preflight or complete command admission. Only geometry failures are retryable.
    The cache lives solely in this frozen scene and never serves final admission.
    """
    import copy
    from .planning import CandidatePathRejected
    validate_config(config)
    budget = SearchBudget(config.get('timeout_s'), config['max_extensions'])
    frozen = copy.deepcopy(current)
    gripper_reference = copy.deepcopy(gripper_reference)
    scene = planning.collision_scene(frozen)
    velocity = np.asarray(scene['velocity_limits'], dtype=float)[:6]
    rate = float(scene['command_rate_hz'])
    step = float(planning.cfg['collision']['sample_max_joint_step_rad'])
    bounds = planning._command_joint_bounds
    prior_cancel = getattr(planning.collision, 'cancel_check', None)
    cache = {}
    stats = dict(scope='generation', max_extensions=budget.max_extensions,
                 total_extensions=0, geometry_checks=0, cache_hits=0,
                 status='SEARCHING', implementation='local_rrt_connect')
    records.append(stats)
    outgoing, returning = [], []

    ## @brief Apply the original cancellation and common generation/search deadline.
    def cancel():
        if prior_cancel is not None:
            prior_cancel()
        budget.check()

    ## @brief Check a proposed fallback edge with the correct held-payload collision model.
    # @param a Directed edge start arm joint vector in radians.
    # @param b Directed edge end arm joint vector in radians.
    # @param payload Whether the trajectory collision model includes the held-object payload.
    # @return Cached or freshly checked directed-edge validity for the frozen scene and payload state.
    def edge_valid(a, b, payload):
        cancel()
        # Direction is retained: the checker may impose directional conditions.
        key = (bool(payload), np.asarray(a).tobytes(), np.asarray(b).tobytes())
        if key in cache:
            stats['cache_hits'] += 1
            return cache[key]
        n = max(1, int(np.ceil(max(np.max(np.abs(b-a))/step,
                                  np.max(np.abs(b-a)*rate/velocity)))))
        q = a + np.linspace(0., 1., n+1)[:, None]*(b-a)
        points = np.column_stack((q, np.full(n+1, start[6])))
        stats['geometry_checks'] += 1
        try:
            planning.checked(points, frozen, payload, reference_ns=reference_ns,
                             gripper_reference=gripper_reference)
            valid = True
        except CandidatePathRejected:
            valid = False
        cancel()
        cache[key] = valid
        return valid

    ## @brief Package one identified outbound/return candidate as a bounded fallback search job.
    # @param candidate One proposed grasp or motion candidate; it is not an execution approval.
    # @param index Zero-based index into the surrounding sample/candidate/tree collection.
    # @param direction Selected outbound/return candidate direction.
    # @param outbound Already checked outbound joint path used by a return/reverse candidate.
    # @return New dictionary with `candidate`, `index`, `search`, `record`, `outbound` fields.
    def job(candidate, index, direction, outbound=None):
        payload = direction == 'return'
        a = candidate.retreat_joints if payload else start[:6]
        b = start[:6] if payload else candidate.pregrasp_joints
        seed = config['seed'] + 2*index + int(payload)
        record = dict(scope=direction, candidate_cost=float(candidate.cost), seed=seed,
                      extensions=0, search_s=0., status='SEARCHING')
        records.append(record)
        search = ConnectSearch(a, b, bounds[:, 0], bounds[:, 1],
            lambda a,b:edge_valid(a,b,payload), cancel, budget,
            range_rad=config['range_rad'], seed=seed, shortcut_checks=config['shortcut_checks'])
        return dict(candidate=candidate, index=index, search=search, record=record, outbound=outbound)

    ## @brief Run full existing admission on a complete outbound/return candidate pair.
    # @param candidate One proposed grasp or motion candidate; it is not an execution approval.
    # @param outbound Already checked outbound joint path used by a return/reverse candidate.
    # @param return_path Optional checked return joint path.
    # @param reverse Whether to validate/use the checked reverse direction.
    # @return The result produced by `validate` after the preceding validation/projection steps.
    def admit(candidate, outbound, return_path=None, reverse=False):
        # Never use the search cache or search deadline for final command checks.
        planning.collision.cancel_check = prior_cancel
        try:
            return validate(candidate, outbound[1:], return_path, reverse=reverse)
        finally:
            planning.collision.cancel_check = cancel

    ## @brief Prefer a checked reverse return path or enqueue a bounded return-search job.
    # @param candidate One proposed grasp or motion candidate; it is not an execution approval.
    # @param index Zero-based index into the surrounding sample/candidate/tree collection.
    # @param outbound Already checked outbound joint path used by a return/reverse candidate.
    # @return Boolean predicate result for the acceptance/matching conditions stated above.
    def reverse_or_queue(candidate, index, outbound):
        # validate constructs the connector retreat -> pregrasp when necessary,
        # retimes the whole reverse route and checks with the post-grasp model.
        if admit(candidate, outbound, reverse=True):
            return True
        returning.append(job(candidate, index, 'return', outbound))
        return False

    ## @brief Advance one queued fallback search by the configured bounded extension slice.
    # @param queue Existing bounded work queue; callers retain its ownership.
    # @return Candidate accepted by the current resumable path search, or None while pending, exhausted,
    #   missing a path or rejected by complete admission.
    # @throws SearchBudgetExceeded when `EXTENSION_BUDGET`.
    def advance_one(queue):
        task = queue.pop(0)
        search, record = task['search'], task['record']
        before, tick = budget.extensions, time.monotonic()
        try:
            remaining = budget.max_extensions - budget.extensions
            if remaining <= 0:
                raise SearchBudgetExceeded('EXTENSION_BUDGET')
            search.advance(min(4, remaining))
        finally:
            record['extensions'] += budget.extensions - before
            record['search_s'] += time.monotonic() - tick
        if not search.done:
            queue.append(task)
            return None
        if search.path is None:
            record['status'] = 'INVALID_ENDPOINT'
            return None
        path, candidate = search.path, task['candidate']
        record.update(status='PATH_FOUND', path_rad=path.tolist())
        if record['scope'] == 'pregrasp':
            accepted = reverse_or_queue(candidate, task['index'], path)
        else:
            accepted = admit(candidate, task['outbound'], path[1:])
        record['status'] = 'SELECTED_COLLISION_CHECKED' if accepted else 'FINAL_PATH_REJECTED'
        if accepted:
            stats['status'] = 'SELECTED_COLLISION_CHECKED'
            return candidate
        return None

    began = time.monotonic()
    try:
        # Preflight fixed approach/close/withdrawal before spending tree work.
        for index, (candidate, phase) in enumerate(candidates):
            planning.collision.check_deadline()
            if not validate(candidate, local_only=True):
                continue
            if phase == 'return_scan':
                outbound = np.array([start[:6], candidate.pregrasp_joints])
                if reverse_or_queue(candidate, index, outbound):
                    stats['status'] = 'SELECTED_COLLISION_CHECKED'
                    return candidate
            else:
                outgoing.append(job(candidate, index, 'pregrasp'))
        planning.collision.cancel_check = cancel
        # Reserve half for return when needed. If no return is ready, outbound
        # may use the whole budget. No candidate can consume a round alone.
        while outgoing and (not returning or budget.extensions < budget.max_extensions//2):
            selected = advance_one(outgoing)
            if selected is not None:
                return selected
        # Last resort: alternate directions, round-robin within each direction.
        # A long outbound queue must not starve the first return candidate.
        while outgoing or returning:
            for queue in (returning, outgoing):
                if queue:
                    selected = advance_one(queue)
                    if selected is not None:
                        return selected
        stats['status'] = 'NO_COMPLETE_PATH'
        return None
    except SearchBudgetExceeded as error:
        stats['status'] = str(error)
        return None
    except BaseException:
        stats['status'] = 'INTERRUPTED_OR_ERROR'
        raise
    finally:
        planning.collision.cancel_check = prior_cancel
        stats.update(total_extensions=budget.extensions, elapsed_s=time.monotonic()-began)
