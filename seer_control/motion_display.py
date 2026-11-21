"""Bounded visual smoothing only; never feed these values to robot control."""
import math

class MotionDisplay:
    def __init__(self):
        self.values=None;self.stamp=None;self.context=None
    def update(self,values,now,context=None,angular=(),jump=1.):
        values=dict(values)
        if not all(isinstance(v,(int,float)) and math.isfinite(v) for v in values.values()):return values
        dt=now-self.stamp if self.stamp is not None else 0
        reset=(self.values is None or self.context!=context or self.values.keys()!=values.keys() or not 0<dt<=.5)
        if not reset and jump is not None:
            reset=any(abs(v-self.values[k])>jump for k,v in values.items() if k not in angular)
        if reset:self.values=values
        else:
            alpha=1-math.exp(-dt/.05)
            for key,target in values.items():
                delta=target-self.values[key]
                if key in angular:delta=math.atan2(math.sin(delta),math.cos(delta))
                self.values[key]+=delta*alpha
                if abs(delta)<1e-5:self.values[key]=target
        self.stamp=now;self.context=context
        return dict(self.values)


class JointTimeline:
    """Timestamped visual interpolation; stale samples never drive extrapolation."""
    def __init__(self):
        from collections import deque
        self.samples=deque(maxlen=16);self.context=None
    def update(self,names,values,stamp,now,context=None,delay=.055):
        if len(names)!=6 or len(values)!=6 or any(type(v) not in (int,float) or not math.isfinite(v) for v in values):return {}
        if type(stamp) not in (int,float) or not math.isfinite(stamp) or not 0<=now-stamp<=.8:return {}
        if self.context!=context or self.samples and (stamp<self.samples[-1][0] or stamp-self.samples[-1][0]>.5):self.samples.clear()
        self.context=context
        if not self.samples or stamp>self.samples[-1][0]:self.samples.append((stamp,tuple(values)))
        target=now-delay;chosen=self.samples[0][1]
        for index,(at,q) in enumerate(self.samples):
            if at>=target:
                if index:
                    before,old=self.samples[index-1];alpha=max(0.,min(1.,(target-before)/max(1e-9,at-before)))
                    chosen=tuple(a+(b-a)*alpha for a,b in zip(old,q))
                break
            chosen=q
        return dict(zip(names,chosen))
