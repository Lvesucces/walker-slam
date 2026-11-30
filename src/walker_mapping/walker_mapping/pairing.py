"""Bounded exact-time scan/pose join. A consumed timestamp is never reused."""
from collections import OrderedDict

class PairQueue:
    def __init__(self,capacity=8,pending_capacity=20):
        if capacity<1 or pending_capacity<1:raise ValueError('queue capacities must be positive')
        self.capacity=capacity;self.pending_capacity=pending_capacity
        self.clouds=OrderedDict();self.poses=OrderedDict();self.ready={}
        self.last=-1;self.dropped=0;self.received=0

    def cloud(self,key,msg):
        if key>self.last:self.received+=1
        self._put(self.clouds,self.poses,key,msg,True)

    def pose(self,key,msg):
        self._put(self.poses,self.clouds,key,msg,False)

    def _put(self,own,other,key,msg,is_cloud):
        if key<=self.last or key in self.ready:return
        if key in other:
            counterpart=other.pop(key)
            own.pop(key,None)
            self.ready[key]=(msg,counterpart) if is_cloud else (counterpart,msg)
            if len(self.ready)>self.capacity:
                del self.ready[min(self.ready)];self.dropped+=1
        else:
            own[key]=msg
            while len(own)>self.pending_capacity:
                del own[min(own)];self.dropped+=1

    def pop(self):
        if not self.ready:return None
        key=min(self.ready);result=self.ready.pop(key);self.last=key
        for cache in (self.clouds,self.poses):
            for old in [k for k in cache if k<=key]:
                del cache[old];self.dropped+=1
        return result
