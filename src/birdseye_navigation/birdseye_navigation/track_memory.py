import math
import numpy as np
from .lane_geometry import (WHEEL_DIAMETER, WHEEL_BASE, MAX_AGE, X_MIN,
                             wrapAngle, pathArc, pathLength, pathFeatures,
                             worldPoints, localPoints)

from .configuration import ROBOT, NAVIGATION, MEMORY

PAIR_CONFIDENCE = NAVIGATION['pair_confidence']
SINGLE_CONFIDENCE = NAVIGATION['single_confidence']
MEMORY_TIME = MEMORY['lifetime_s']
MEMORY_DISTANCE = MEMORY['maximum_distance_m']


def cleanPath(value):
    p = np.asarray(value, dtype=float)
    if p.ndim != 2 or p.shape[1] != 2 or not 5 <= len(p) <= 64:
        raise ValueError('Invalid path shape')
    if not np.isfinite(p).all() or np.max(abs(p)) > 1.5:
        raise ValueError('Invalid path coordinates')
    if pathLength(p) < .08 or np.max(np.linalg.norm(np.diff(p,axis=0),axis=1)) > .10:
        raise ValueError('Invalid path spacing')
    return p


class PathMemory:
    def __init__(self):
        self.clear()
    def clear(self):
        self.points = np.empty((0,2))
        self.times = np.empty(0)
        self.travel = np.empty(0)
    def prune(self, now, travel):
        good = ((now-self.times>=0)&(now-self.times<=MEMORY_TIME)&
                (travel-self.travel>=0)&(travel-self.travel<=MEMORY_DISTANCE))
        # Never connect disjoint segments through a stale section.
        bad = np.flatnonzero(~good)
        start = bad[-1]+1 if len(bad) else 0
        self.points=self.points[start:]
        self.times=self.times[start:]
        self.travel=self.travel[start:]
    def project(self, point, direction, tolerance=.055):
        if len(self.points)<2: return None
        a=self.points[:-1]; d=np.diff(self.points,axis=0)
        length=np.linalg.norm(d,axis=1); safe=np.maximum(length,1e-8)
        f=np.clip(np.sum((point-a)*d,axis=1)/safe**2,0.,1.)
        error=np.linalg.norm(a+f[:,None]*d-point,axis=1)
        norm=np.linalg.norm(direction)
        if norm<1e-8: return None
        align=d@direction/(safe*norm)
        ids=np.flatnonzero((length>1e-8)&(error<=tolerance)&(align>=.65))
        if not len(ids): return None
        arc=pathArc(self.points)[:-1]+f*length
        score=error+.025*(1-align)
        i=ids[np.argmin(score[ids])]
        if np.any((score[ids]<=score[i]+.012)&(abs(arc[ids]-arc[i])>.12)):
            return None
        return int(i),float(arc[i]),float(score[i])
    def match(self, path):
        """Validate the whole overlapping prefix, not merely its first points.
        Beyond the old endpoint a genuinely new visible extension is allowed.
        """
        if len(path)<5 or len(self.points)<2: return None
        oldArc=pathArc(self.points); newArc=pathArc(path)
        oldEnd=oldArc[-1]
        tail=self.points[-1]-self.points[-2]
        tailNorm=np.linalg.norm(tail)
        if tailNorm<1e-8: return None
        tail=tail/tailNorm
        matches=[]
        for k, point in enumerate(path):
            tangent=path[min(k+1,len(path)-1)]-path[max(k-1,0)]
            if matches and matches[-1][1]>=oldEnd-.04 and np.dot(point-self.points[-1],tail)>.008:
                # Only a continuation past the endpoint can end overlap checking.
                break
            m=self.project(point,tangent,tolerance=.045)
            if m is None: return None
            if matches:
                advance=m[1]-matches[-1][1]
                step=newArc[k]-newArc[k-1]
                if advance<-.008 or advance>step+.035: return None
            matches.append(m)
        if len(matches)<3 or matches[-1][1]-matches[0][1]<.04: return None
        scores=np.array([m[2] for m in matches])
        if np.sqrt(np.mean(scores**2))>.035: return None
        return matches[0][0],float(np.sqrt(np.mean(scores**2)))
    def combine(self, path, stamp, travel, match):
        count=0 if match is None else match[0]+1
        while count and np.linalg.norm(self.points[count-1]-path[0])<.008:
            count-=1
        if count and np.linalg.norm(self.points[count-1]-path[0])>.075:
            count=0
        self.points=np.vstack((self.points[:count],path))[-96:]
        self.times=np.r_[self.times[:count],np.full(len(path),stamp)][-96:]
        self.travel=np.r_[self.travel[:count],np.full(len(path),travel)][-96:]
        return self.points


class RouteTracker:
    """Stores only observed edges and separately tracks inferred centerlines."""
    def __init__(self):
        self.measured=PathMemory()
        self.active=PathMemory()
        self.edges={s:PathMemory() for s in ('left','right')}
    def clear(self):
        self.__init__()
    def choose(self, candidates, pose, stamp, travel):
        for mem in (self.measured,self.active,*self.edges.values()):
            mem.prune(stamp,travel)
        options=[]
        for candidate in candidates[:14]:
            try:
                c=candidate.copy(); conf=float(c['confidence'])
                if not math.isfinite(conf) or not 0<=conf<=1: continue
                source=c['width_source']; side=c.get('observed_side')
                measured=source=='measured' and side is None
                if not measured and (source!='inferred' or side not in self.edges): continue
                if conf<(PAIR_CONFIDENCE if measured else SINGLE_CONFIDENCE): continue
                local=cleanPath(c['path_m']); center=worldPoints(local,pose)
                edges={s:worldPoints(cleanPath(c[s+'_m']),pose) for s in (('left','right') if measured else (side,))}
                matches={s:self.edges[s].match(p) for s,p in edges.items()}
                activeMatch=self.active.match(center)
                if len(self.active.points):
                    # No jumping to another corridor without spatial overlap.
                    if activeMatch is None: continue
                    if not measured and matches[side] is None: continue
                    matchedEdges=[m[1] for m in matches.values() if m is not None]
                    # A direct two-edge observation can renew an expired edge
                    # memory only if its center strongly matches the active route.
                    if measured and not matchedEdges and activeMatch[1]>.025: continue
                    score=activeMatch[1]+(float(np.mean(matchedEdges)) if matchedEdges else .015)
                    score+=.015*(1-conf)+.10*max(0.,local[0,0]-X_MIN)+(.008 if not measured else 0.)
                else:
                    if not measured: continue
                    score=abs(local[0,1])+.015*(1-conf)+.10*max(0.,local[0,0]-X_MIN)
                options.append((float(score),c,center,edges,matches,activeMatch,measured))
            except (ValueError,TypeError,KeyError,IndexError): continue
        if not options: return None,'Unverified lane association'
        options.sort(key=lambda x:x[0]); best=options[0]
        for other in options[1:]:
            if other[0]-best[0]>.015: break
            # Same corridor may be sampled at different starting positions.
            a,b=best[2],other[2]
            distance=np.linalg.norm(a[:,None,:]-b[None,:,:],axis=2)
            ia=np.flatnonzero(distance.min(axis=1)<.045)
            ib=np.flatnonzero(distance.min(axis=0)<.045)
            same=len(ia)>=4 and len(ib)>=4 and np.max(distance[ia[0]:ia[-1]+1].min(axis=1))<.055 and np.max(distance[:,ib[0]:ib[-1]+1].min(axis=0))<.055
            sides=(other[1].get('observed_side'),best[1].get('observed_side'))
            if (None not in sides and sides[0]!=sides[1]) or not same:
                return None,'Ambiguous lane association'
        _,c,center,edges,matches,activeMatch,measured=best
        for s,p in edges.items(): self.edges[s].combine(p,stamp,travel,matches[s])
        self.active.combine(center,stamp,travel,activeMatch)
        if measured:
            self.measured.combine(center,stamp,travel,self.measured.match(center))
        return (c,self.active.points.copy()),None



class TurnMonitor:
    def __init__(self): self.clear()
    def clear(self): self.direction=0; self.start=0.; self.lastTurn=0.; self.straight=0
    def update(self, bend, yaw):
        sign=1 if bend>10 else -1 if bend<-10 else 0
        if sign:
            if sign!=self.direction:
                self.direction=sign; self.start=yaw
            self.straight=0
            angle=math.degrees(yaw-self.start)
            if abs(angle)>=120 and sign*angle>0:
                return ('LEFT_U_TURN' if sign>0 else 'RIGHT_U_TURN'),angle
            return ('LEFT_CURVE' if sign>0 else 'RIGHT_CURVE'),angle
        if self.direction:
            angle=math.degrees(yaw-self.start); self.straight+=1
            if self.straight<3: return ('LEFT_CURVE' if self.direction>0 else 'RIGHT_CURVE'),angle
            self.lastTurn=angle; self.direction=0
        return 'STRAIGHT',0.


class LapMonitor:
    # Diagnostic estimate only; not a grading detector or motor-stop trigger.
    def __init__(self): self.clear()
    def clear(self): self.origin=None; self.distance=0.; self.count=0; self.departed=False; self.started=0.; self.lastLap=None
    def update(self, pose, travel, now, armed, minimum):
        if not armed:
            self.clear(); return
        if self.origin is None:
            self.origin=pose.copy(); self.distance=travel; self.started=now; return
        d=np.linalg.norm(pose[:2]-self.origin[:2]); angle=abs(wrapAngle(pose[2]-self.origin[2]))
        if d>.30: self.departed=True
        if self.departed and travel-self.distance>=minimum and d<.08 and angle<math.radians(25):
            self.count+=1; self.lastLap=now-self.started; self.started=now; self.distance=travel; self.departed=False
