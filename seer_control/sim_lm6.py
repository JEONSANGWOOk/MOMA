"""Offline LM6 arrival trigger; no hardware or Runtime API access."""
import math


class LM6Arrival:
    def __init__(self):
        self.context=None
        self.latched=False
        self.settled_at=None

    def update(self, *, context, eligible, busy, navigating, pose, node, now):
        if context != self.context:
            self.context=context;self.latched=False;self.settled_at=None
        if not eligible or not isinstance(node,dict):
            self.settled_at=None
            return False
        if busy:
            self.settled_at=None
            return False
        values=[pose.get('x'),pose.get('y'),pose.get('speed',0.),node.get('x'),node.get('y')]
        if not all(type(v) in (int,float) and math.isfinite(v) for v in values):
            self.settled_at=None
            return False
        distance=math.hypot(values[0]-values[3],values[1]-values[4])
        if navigating or distance>.20:
            self.latched=False;self.settled_at=None
            return False
        if distance>.08 or abs(values[2])>.01 or pose.get('stopped') or pose.get('blocked'):
            self.settled_at=None
            return False
        if self.latched:return False
        if self.settled_at is None:self.settled_at=now
        if now-self.settled_at<.5:return False
        self.latched=True
        return True
