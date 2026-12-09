## @file health_contract.py
# @brief Shared source-age contracts; facts here never grant actuator authority.
"""Shared source-age contracts; facts here never grant actuator authority."""
STATUS_TOPICS = {
    'r3': '/go2/locomotion_status', 'owner': '/rars01/commissioning/state',
    'nav': '/go2/navigation/status', 'perception': '/rars01/mission/perception_health',
    'legs': '/go2/scene/leg_samples',
}


## @brief Resolve the configured freshness limit for the named producer.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `limits`, `execution`.
# @param name Source, topic, operation or field identifier selecting the retained state entry.
# @return The computed or retained `cfg['limits']['legs_age_s']` value. The computed or retained
#   `cfg['limits']['sensor_age_s']` value. The selected success/available result or the explicit fallback
#   from the conditional branch.
def source_ttl(cfg, name):
    if name == 'legs':
        return cfg['limits']['legs_age_s']
    if name in ('base', 'scene'):
        return cfg['limits']['sensor_age_s']
    execution = cfg['execution']
    key = {'r3': 'r3_status_ttl_s', 'nav': 'nav_status_ttl_s', 'perception': 'perception_status_ttl_s'}.get(name)
    return execution.get(key, execution['heartbeat_ttl_s']) if key else execution['heartbeat_ttl_s']


## @brief Describe a rejected input using its original stamp and current mission phase.
# @param cfg Validated mission configuration containing the limits and operation settings used here. Reads
#   `frames`.
# @param name Source, topic, operation or field identifier selecting the retained state entry.
# @param data Status/measurement mapping accepted by the surrounding adapter. Reads `get`.
# @param now Current host-monotonic time in seconds, unless the surrounding simulation callback supplies
#   its own clock.
# @param phase Current controller/mission phase used to interpret diagnostics or admission.
# @param reason Retained diagnostic/rejection reason code.
# @param action Diagnostic disposition applied to the rejected or observed input.
# @return New dictionary with `subsystem`, `source_topic`, `reason`, `source_stamp`, `receive_mono_ns`,
#   `status_age_ms`, `ttl_ms`, `phase`, `action_taken`, `session`, `operator_next_step` fields.
def input_diagnostic(cfg, name, data, now, *, phase, reason, action):
    stamp = data.get('observed_ns')
    topic = STATUS_TOPICS.get(name, name)
    if name == 'legs' and cfg['frames']['leg_state_transport'] == 'raw':
        topic = '/lowstate'
    return dict(subsystem=name, source_topic=topic, reason=reason,
                source_stamp=stamp, receive_mono_ns=int(now * 1e9),
                status_age_ms=(now - stamp / 1e9) * 1000 if type(stamp) is int else None,
                ttl_ms=source_ttl(cfg, name) * 1000, phase=phase, action_taken=action,
                session=data.get('session_id', data.get('controller_session_id', data.get('owner_session_id'))),
                operator_next_step='Wait for fresh valid input; inspect the named source if unavailable.')


CONTROLLED_HOME_PHASES=frozenset(('ARM_RETURN_HOME','ARM_HOME_BLOCKED','ARM_HOME_SETTLE'))
