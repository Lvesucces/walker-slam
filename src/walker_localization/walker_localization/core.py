"""ROS-independent rigid transforms and localization validity."""
import math


def multiply(a,b):
    return [sum(a[4*r+k]*b[4*k+c] for k in range(4)) for r in range(4) for c in range(4)]


def rigid(t):
    if not isinstance(t,(list,tuple)) or len(t)!=16 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in t):return False
    if any(abs(t[12+i]-v)>.0001 for i,v in enumerate((0,0,0,1))):return False
    if max(abs(sum(t[k*4+i]*t[k*4+j] for k in range(3))-(i==j)) for i in range(3) for j in range(3))>.002:return False
    det=t[0]*(t[5]*t[10]-t[6]*t[9])-t[1]*(t[4]*t[10]-t[6]*t[8])+t[2]*(t[4]*t[9]-t[5]*t[8])
    return abs(det-1)<.002 and max(abs(t[i]) for i in (3,7,11))<10000


def difference(a,b):
    distance=math.sqrt(sum((a[i]-b[i])**2 for i in (3,7,11)))
    cosine=(sum(a[r*4+c]*b[r*4+c] for r in range(3) for c in range(3))-1)/2
    return distance,math.acos(max(-1.,min(1.,cosine)))


def quaternion(t):
    trace=t[0]+t[5]+t[10]
    if trace>0:
        s=math.sqrt(trace+1)*2;q=[(t[9]-t[6])/s,(t[2]-t[8])/s,(t[4]-t[1])/s,s/4]
    else:
        i=max(range(3),key=lambda i:t[5*i]);j=(i+1)%3;k=(i+2)%3
        s=math.sqrt(max(0,1+t[5*i]-t[5*j]-t[5*k]))*2
        q=[0.,0.,0.,0.];q[i]=s/4;q[j]=(t[4*i+j]+t[4*j+i])/s;q[k]=(t[4*i+k]+t[4*k+i])/s;q[3]=(t[4*k+j]-t[4*j+k])/s
    norm=math.sqrt(sum(v*v for v in q));return [v/norm for v in q]


class Tracker:
    def __init__(self,input_timeout=1.5,correction_timeout=8.,confirmations=3):
        self.input_timeout=input_timeout;self.correction_timeout=correction_timeout;self.confirmations=confirmations
        self.generation=0;self.transform=None;self.candidate=None;self.confirmed=0
        self.epoch=None;self.input_stamp=-1;self.input_time=None;self.result_stamp=-1;self.correction_time=None
        self.reason='waiting_for_sensors';self.metrics={};self.failed=False

    def invalidate(self,reason):
        self.generation+=1;self.transform=None;self.candidate=None;self.confirmed=0
        self.result_stamp=-1;self.correction_time=None;self.reason=reason;self.failed=False

    def observe(self,stamp,epoch,now):
        if self.epoch is not None and epoch!=self.epoch:self.invalidate('estimator_restarted')
        elif self.input_stamp>=0 and stamp<self.input_stamp:self.invalidate('clock_reset')
        elif self.input_time is not None and now-self.input_time>self.input_timeout:self.invalidate('input_gap')
        self.epoch=epoch;self.input_stamp=stamp;self.input_time=now

    def accept(self,result,stamp,generation,now,sample_time):
        if generation!=self.generation or stamp<=self.result_stamp:return False
        if not 0<=now-sample_time<self.correction_timeout:return False
        self.result_stamp=stamp
        self.metrics={k:result.get(k) for k in ('overlap','rmse','gap','seconds','candidates')}
        if result.get('valid') is not True or result.get('ambiguous') or not rigid(result.get('transform')):
            self.reason=result.get('reason','invalid_result');self.confirmed=0;self.candidate=None;self.failed=True;return False
        t=list(result['transform'])
        if self.transform is None:
            if self.candidate is not None:
                distance,angle=difference(t,self.candidate)
                if distance>.25 or angle>.0873:self.confirmed=0
            self.candidate=t;self.confirmed=min(self.confirmations,self.confirmed+1);self.reason='verifying_candidates'
            if self.confirmed<self.confirmations:return False
            # A long global search establishes a candidate, not a fresh current
            # correction. Confirm it on recent data before exposing a pose.
            if now-sample_time>min(2.,self.correction_timeout*.5):return False
        else:
            distance,angle=difference(t,self.transform)
            if distance>.5 or angle>.1746:self.invalidate('correction_jump');return False
        self.transform=t;self.correction_time=sample_time;self.reason='accepted';self.failed=False;return True

    def status(self,now):
        input_age=None if self.input_time is None else max(0,now-self.input_time)
        age=None if self.correction_time is None else max(0,now-self.correction_time)
        if self.transform is not None and (input_age is None or input_age>self.input_timeout or age is None or age>self.correction_timeout):
            self.invalidate('input_stale' if input_age is None or input_age>self.input_timeout else 'correction_expired')
        valid=self.transform is not None
        state='degraded' if valid and self.failed else 'localized' if valid else 'waiting' if input_age is None or input_age>self.input_timeout else 'verifying' if self.confirmed else 'searching'
        if not valid and self.reason in ('input_stale','correction_expired','estimator_stopped','estimator_restarted','clock_reset','correction_jump','sensor_timestamp_stale','input_gap'):state='lost'
        return dict(valid=valid,state=state,reason=self.reason,confirmed=self.confirmed,generation=self.generation,
                    input_age=input_age,correction_age=age,**self.metrics)
