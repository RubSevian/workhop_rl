## @file publisher_cache.py
# @brief Bounded graph observations for telemetry, never an actuator-command lease.
"""Bounded graph observations for telemetry, never an actuator-command lease.

Only the ROS executor refreshes. Readers see one complete immutable observation;
an expired/missing observation is a rejection, never last-known permission.
Compute admission additionally refreshes the graph synchronously.
"""
import time


## @brief Retain bounded single-publisher evidence with an independent cache age limit.
class PublisherCache:
    ## @brief Configure authoritative topic names and the maximum graph-observation age.
    # @param topics Configured authoritative ROS topics to observe.
    # @param max_age_s Maximum permitted original observation age in seconds.
    def __init__(self, topics, max_age_s=.5):
        self.topics=tuple(topics)
        self.max_age_ns=round(max_age_s*1e9)
        self.observation=None
        self.refreshes=0
        self.queries=0

    ## @brief Query configured publisher counts and retain the original refresh-start stamp, so DDS query
    #   time counts toward evidence age.
    # @param count_publishers Callable returning the current publisher count for one configured topic.
    # @param now_ns Zero-argument host-monotonic nanosecond clock; graph freshness is stamped at refresh
    #   start.
    def refresh(self, count_publishers, now_ns=time.monotonic_ns):
        started=now_ns()
        counts={}
        for topic in self.topics:
            try:
                count=count_publishers(topic)
                counts[topic]=count if type(count) is int and count>=0 else None
            except Exception:
                counts[topic]=None
        self.queries+=len(self.topics)
        self.refreshes+=1
        # Age from START: a stalled DDS query cannot renew old evidence.
        self.observation=(started,counts,(now_ns()-started)/1e9)

    ## @brief Explain a missing, stale or nonunique publisher observation.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @param topic ROS topic whose source ownership or data is being inspected.
    # @return Empty string for fresh single-publisher evidence, otherwise a
    #   missing/stale/ambiguous-publisher diagnostic code.
    def reason(self, now_ns, topic=None):
        observation=self.observation
        if observation is None:return 'PUBLISHER_CHECK_MISSING'
        stamp,counts,_=observation
        if not 0<=now_ns-stamp<=self.max_age_ns:return 'PUBLISHER_CHECK_STALE'
        for name in ((topic,) if topic is not None else self.topics):
            count=counts.get(name)
            if count!=1:return 'PUBLISHER_NOT_UNIQUE:'+name+':'+str(count)
        return ''

    ## @brief Check current unique-publisher evidence for one topic.
    # @param topic ROS topic whose source ownership or data is being inspected.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @return Boolean result of the stated validation predicate.
    def unique(self, topic, now_ns):
        return not self.reason(now_ns,topic)

    ## @brief Describe cached counts and original graph observation age.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @return New dictionary with `reason`, `refreshes`, `queries`, `age_s`, `duration_s`, `counts` fields.
    def status(self, now_ns):
        observation=self.observation
        return dict(reason=self.reason(now_ns),refreshes=self.refreshes,queries=self.queries,
            age_s=None if observation is None else (now_ns-observation[0])/1e9,
            duration_s=None if observation is None else observation[2],
            counts={} if observation is None else dict(observation[1]))


## @brief Retain authoritative endpoint identities without querying DDS on each sensor callback.
class EndpointCache:
    """Complete endpoint/GID snapshot; a count alone cannot bind a producer."""
    ## @brief Configure endpoint-identity topics and the original graph-snapshot age limit.
    # @param topics Configured authoritative ROS topics to observe.
    # @param max_age_s Maximum permitted original observation age in seconds.
    def __init__(self,topics,max_age_s):
        self.topics=tuple(dict.fromkeys(topics));self.max_age_ns=round(max_age_s*1e9)
        self.observation=None;self.refreshes=0;self.queries=0

    ## @brief Refresh all configured endpoints and optionally checkpoint before publishing the new cache.
    # @param query Callable returning publisher endpoint records for one configured topic.
    # @param now_ns Zero-argument host-monotonic nanosecond clock; graph freshness is stamped before
    #   querying endpoints.
    # @param before_publish Optional callable receiving refresh-start nanoseconds and the collected
    #   endpoint mapping before cache installation.
    # @throws ValueError when `missing GID`.
    def refresh(self,query,now_ns=time.monotonic_ns,*,before_publish=None):
        started=now_ns();values={}
        for topic in self.topics:
            try:
                endpoints=tuple(query(topic))
                if any(not bytes(p.endpoint_gid) for p in endpoints):raise ValueError('missing GID')
                values[topic]=endpoints
            except Exception:values[topic]=()
        if before_publish is not None:before_publish(started,values)
        self.observation=(started,values,(now_ns()-started)/1e9)
        self.refreshes+=1;self.queries+=len(self.topics)

    ## @brief Read endpoints only while the original graph snapshot remains fresh.
    # @param topic ROS topic whose source ownership or data is being inspected.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @return Tuple of cached publisher endpoint records for the topic, or an empty tuple when the
    #   snapshot/topic is missing or stale.
    def endpoints(self,topic,now_ns):
        row=self.observation
        if row is None or not 0<=now_ns-row[0]<=self.max_age_ns:return ()
        return row[1].get(topic,())

    ## @brief Explain stale or ambiguous endpoint ownership for the requested topic.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @param topic ROS topic whose source ownership or data is being inspected.
    # @return Empty string for fresh unique endpoints, otherwise a missing/stale/ambiguous diagnostic;
    #   known competing endpoints remain a rejection after cache expiry.
    def reason(self,now_ns,topic=None):
        row=self.observation
        if row is None:return 'PUBLISHER_CHECK_MISSING'
        names=(topic,) if topic is not None else self.topics
        # Known competing owners stay a refusal even if the timer later stalls.
        for name in names:
            count=len(row[1].get(name,()))
            if count>1:return 'PUBLISHER_NOT_UNIQUE:'+name+':'+str(count)
        if not 0<=now_ns-row[0]<=self.max_age_ns:return 'PUBLISHER_CHECK_STALE'
        for name in names:
            count=len(row[1].get(name,()))
            if count!=1:return 'PUBLISHER_NOT_UNIQUE:'+name+':'+str(count)
        return ''

    ## @brief Check whether exactly one fresh authoritative endpoint remains.
    # @param topic ROS topic whose source ownership or data is being inspected.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @return Boolean result of the stated validation predicate.
    def unique(self,topic,now_ns):
        return not self.reason(now_ns,topic)

    ## @brief Describe endpoint-cache freshness and ownership diagnostics.
    # @param now_ns Current host MONOTONIC time in nanoseconds.
    # @return New dictionary with `reason`, `age_s`, `duration_s`, `refreshes`, `queries`, `counts` fields.
    def status(self,now_ns):
        row=self.observation
        return dict(reason=self.reason(now_ns),age_s=None if row is None else (now_ns-row[0])/1e9,
            duration_s=None if row is None else row[2],refreshes=self.refreshes,queries=self.queries,
            counts={} if row is None else {t:len(v) for t,v in row[1].items()})
