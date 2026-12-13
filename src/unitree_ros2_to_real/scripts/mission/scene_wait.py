## @file scene_wait.py
# @brief Wait for delayed measurements, never move a camera exposure timestamp.
"""Wait for delayed measurements, never move a camera exposure timestamp."""
import time


## @brief Classify scene failures that permit waiting for new measured data.
# @param reason Retained diagnostic/rejection reason code.
# @return Boolean result of the stated validation predicate.
def transient_scene_error(reason):
    return (reason in ('BODY_SNAPSHOT_MISSING','COHERENT_JOINT_SNAPSHOT_MISSING',
                       'BODY_CAPTURE_AFTER_PENDING','BODY_CAPTURE_BEFORE_MISSING',
                       'SCENE_SNAPSHOT_SKEW','BODY_TF_STALE_OR_UNBOUND',
                       'PUBLISHER_CHECK_STALE')
            or reason.startswith('SCENE_SNAPSHOT_STALE:'))


## @brief Wait for measured context supporting one fixed exposure timestamp.
# @param read Callable reading current measured context without changing the fixed exposure time.
# @param capture_ns Fixed camera exposure timestamp in ROS nanoseconds; waiting must not move this
#   timestamp.
# @param max_age_s Maximum permitted original observation age in seconds.
# @param poll_s Polling interval in seconds; does not refresh source measurement times.
# @return First available camera-scene context accepted before the original monotonic deadline;
#   nonretryable or expired waits propagate their error.
# @throws ValueError when `RGBD_STALE_OR_REPEATED`.
def camera_context(read, capture_ns, max_age_s, poll_s):
    deadline=capture_ns+round(max_age_s*1e9)
    while True:
        if time.monotonic_ns()>deadline:
            raise ValueError('RGBD_STALE_OR_REPEATED')
        try:
            result=read()
        except ValueError as error:
            reason=str(error)
            if not transient_scene_error(reason):raise
            remaining=(deadline-time.monotonic_ns())/1e9
            if remaining<=0:raise ValueError('RGBD_STALE_OR_REPEATED') from error
            time.sleep(min(poll_s,remaining))
            continue
        if time.monotonic_ns()>deadline:
            raise ValueError('RGBD_STALE_OR_REPEATED')
        return result


## @brief Try bounded newest-first camera candidates while preserving each exposure TTL.
# @param frames Bounded camera candidates or coordinate-frame adapter used by this operation.
# @param admit Callable validating one camera or path candidate.
# @param check_deadline Callable enforcing the original bounded operation deadline.
# @param max_age_s Maximum permitted original observation age in seconds.
# @param poll_s Polling interval in seconds; does not refresh source measurement times.
# @return The computed or retained `result` value.
# @throws ValueError when `RGBD_STALE_OR_REPEATED`.
def select_camera_frame(frames, admit, check_deadline, max_age_s, poll_s):
    """Try a bounded burst, newest first; every exposure keeps its own TTL.

    frames are (capture_mono_ns, opaque_frame). admit must not wait: this loop
    waits for real history while allowing another measured exposure to match.
    """
    remaining=list(frames)
    ttl=round(max_age_s*1e9)
    while remaining:
        check_deadline()
        retry=[]
        for stamp,frame in reversed(remaining):
            now=time.monotonic_ns()
            if not 0<=now-stamp<=ttl:continue
            try:
                check_deadline()
                result=admit(frame)
            except ValueError as error:
                if str(error) in ('RGBD_STALE_OR_REPEATED','RGBD_SCENE_UNMATCHABLE'):continue
                if not (transient_scene_error(str(error)) or str(error)=='RGBD_TF_FEEDBACK_STALE'):raise
                retry.append((stamp,frame));continue
            check_deadline()
            # Descheduling inside admission cannot renew an exposure.
            if 0<=time.monotonic_ns()-stamp<=ttl:return result
        remaining=list(reversed(retry))
        if remaining:
            delay=min(poll_s,max(0.,(remaining[-1][0]+ttl-time.monotonic_ns())/1e9))
            if delay>0:time.sleep(delay)
    raise ValueError('RGBD_STALE_OR_REPEATED')
