from collections import Counter
import math
from core import convert, OPTICAL

class Gate:
    def __init__(self):
        self.clock=None
        self.images={}
        self.last={}
        self.prev=None
        self.lock=None
        self.good=self.resets=0
        self.count=Counter()
        self.events=[]
        self.sent=[]
        self.last_now=0

    def trip(self,why,now):
        if not self.lock:
            self.lock=why
            self.events.append([now,why])
            self.resets+=1

    def tick(self,now):
        if self.prev and any(now-self.last[k]>.16 for k in 'lrp'):
            self.trip('timeout',now)

    def update(self,event):
        k,t,now,*v=event
        self.count[k]+=1
        if k not in ('l','r','p'):
            return
        if self.clock is None:
            self.clock=t-1
        if not all(map(math.isfinite,[t,now,*v])):
            self.trip("invalid",now)
        if now<self.last_now or t<=self.last.get(k,0):
            self.trip('rollback',now)
        self.last_now=now
        self.tick(now)
        self.last[k]=t
        if k!='p':
            self.images[k]=(t,v[0])
            if self.prev and v[0]<1.8:
                self.trip("texture",now)
            return
        if not self.lock:
            try:
                m=convert((t,now,v[:3],v[3:7],v[7:]),OPTICAL,self.clock)
            except ValueError as e:
                self.trip(str(e),now)
        if not self.lock:
            if len(self.images)<2 or any(abs(t-s)>.09 for s,x in self.images.values()):
                if not self.prev:
                    self.count['waiting']+=1
                    return
                self.trip('stereo',now)
            else:
                values=[x for s,x in self.images.values()]
                if min(values)<1.8 or max(values)<2.5:
                    self.trip('texture',now)
        if self.prev and not self.lock:
            s,p,q=self.prev
            dt=t-s
            dot=abs(sum(x*y for x,y in zip(q,m['q'])))
            if math.dist(p,m['position'])>.025+3.5*dt or 2*math.acos(min(1,dot))>.05+4*dt:
                self.trip('jump',now)
        if self.lock:
            self.count['blocked:'+self.lock]+=1
            return
        self.prev=(t,m['position'],m['q'])
        self.good+=1
        if self.good<10:
            self.count['warmup']+=1
            return
        m['quality']=max(1,round(95-200*(now-t)-300*max(m['position_variance'])-3*max(0,8-min(values))))
        m['reset_counter']=self.resets
        self.sent.append(now)
        self.count['preview']+=1
        return m

    def summary(self):
        return dict(counts=self.count,events=self.events,resets=self.resets,
                    max_gap_s=max((b-a for a,b in zip(self.sent,self.sent[1:])),default=None),
                    last_preview=self.sent[-1] if self.sent else None)
