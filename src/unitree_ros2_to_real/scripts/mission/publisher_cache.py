"""Bounded graph observations for telemetry, never an actuator-command lease.

Only the ROS executor refreshes. Readers see one complete immutable observation;
an expired/missing observation is a rejection, never last-known permission.
Compute admission additionally refreshes the graph synchronously.
"""
import time


class PublisherCache:
    def __init__(self, topics, max_age_s=.5):
        self.topics=tuple(topics)
        self.max_age_ns=round(max_age_s*1e9)
        self.observation=None
        self.refreshes=0
        self.queries=0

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

    def reason(self, now_ns, topic=None):
        observation=self.observation
        if observation is None:return 'PUBLISHER_CHECK_MISSING'
        stamp,counts,_=observation
        if not 0<=now_ns-stamp<=self.max_age_ns:return 'PUBLISHER_CHECK_STALE'
        for name in ((topic,) if topic is not None else self.topics):
            count=counts.get(name)
            if count!=1:return 'PUBLISHER_NOT_UNIQUE:'+name+':'+str(count)
        return ''

    def unique(self, topic, now_ns):
        return not self.reason(now_ns,topic)

    def status(self, now_ns):
        observation=self.observation
        return dict(reason=self.reason(now_ns),refreshes=self.refreshes,queries=self.queries,
            age_s=None if observation is None else (now_ns-observation[0])/1e9,
            duration_s=None if observation is None else observation[2],
            counts={} if observation is None else dict(observation[1]))


class EndpointCache:
    """Complete endpoint/GID snapshot; a count alone cannot bind a producer."""
    def __init__(self,topics,max_age_s):
        self.topics=tuple(dict.fromkeys(topics));self.max_age_ns=round(max_age_s*1e9)
        self.observation=None;self.refreshes=0;self.queries=0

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

    def endpoints(self,topic,now_ns):
        row=self.observation
        if row is None or not 0<=now_ns-row[0]<=self.max_age_ns:return ()
        return row[1].get(topic,())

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

    def unique(self,topic,now_ns):
        return not self.reason(now_ns,topic)

    def status(self,now_ns):
        row=self.observation
        return dict(reason=self.reason(now_ns),age_s=None if row is None else (now_ns-row[0])/1e9,
            duration_s=None if row is None else row[2],refreshes=self.refreshes,queries=self.queries,
            counts={} if row is None else {t:len(v) for t,v in row[1].items()})
