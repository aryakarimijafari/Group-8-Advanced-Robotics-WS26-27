<<<<<<< HEAD
import json
import math
import time
from collections import deque
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String, Empty
from cv_bridge import CvBridge
from .configuration import CAMERA, NAVIGATION, ROBOT, MEMORY, resolvePath
from .birdseye_calibration import Birdseye
from .lane_geometry import (LaneDetector, X_MIN, X_MAX, Y_MIN, Y_MAX,
                            SCALE, STEP, WHEEL_DIAMETER, WHEEL_BASE, TAPE_WIDTH,
                            pathArc, pathLength, pathFeatures, worldPoints, localPoints, toGround, toPixel, wrapAngle)
from .track_memory import PathMemory

RECOVERY_TIME = MEMORY['recovery_time_s']
RECOVERY_DISTANCE = MEMORY['recovery_distance_m']
MAX_RATE = math.radians(NAVIGATION['max_turn_rate_deg_s'])
FRAME_AGE = NAVIGATION['frame_age_s']
FEEDBACK_TIMEOUT = NAVIGATION['feedback_timeout_s']
COMMAND_GAP = NAVIGATION['command_gap_s']
CAMERA_LOSS = NAVIGATION['camera_loss_s']
STRAIGHT_CLEARANCE_DISTANCE = .05
RECOVERY_CLEAR_FRAMES = 2

def now_stale(t):
    return time.monotonic()-t>FEEDBACK_TIMEOUT

def stampNS(msg):
    return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec

class FastLane(LaneDetector):
    def resetTracking(self):
        super().resetTracking()
        self.blocked = False

    def detect(self,mask,valid,hint,accept):
        # Run ordinary tracing once, then check for a transverse end boundary.
        self.blocked = False
        self.cornerDetected = False
        self.cornerReason = 'No transverse boundary'
        z = self.detectLane(mask,valid,hint,accept)
        lines = self.transverseLines(mask)
        self.frameLines = lines
        p = z[0] if z is not None else None
        boundary = self.transverseBoundary(p,mask,lines) if p is not None else None
        if boundary is None and hint is not None and lines:
            # An ordinary candidate may already point sideways and miss a
            # transverse boundary that still blocks the stored incoming route.
            ids = np.flatnonzero((hint[:,0]>=0)&(hint[:,0]<=X_MAX))
            if len(ids)>=5 and np.all(np.diff(ids)==1):
                incoming = hint[ids]
                boundary = self.transverseBoundary(incoming,mask,lines)
                if boundary is not None:
                    p = incoming
        if boundary is not None:
            corner = self.transverseCorner(p,mask,valid,boundary,accept,hint)
            if corner is not None:
                self.blocked = False
                self.cornerDetected = True
                return corner
            # A previously reconstructed exit may still be usable in memory.
            # A straight or exhausted stored path must not cross this tape.
            if hint is not None and self.hasLateralExit(hint,boundary):
                arc = pathArc(hint)
                s = np.linspace(0,arc[-1],max(2,math.ceil(arc[-1]*SCALE)+1))
                samples = np.column_stack([np.interp(s,arc,hint[:,k]) for k in (0,1)])
                u,v = toPixel(samples).T
                h,w = mask.shape
                inside = (u>=0)&(u<w)&(v>=0)&(v<h)
                u,v = u[inside],v[inside]
                if len(u) and not np.any(mask[v,u]!=0):
                    self.blocked = False
                    return None
            self.blocked = True
            return None
        self.blocked = False
        return z

    def hasLateralExit(self,path,boundary=None):
        d = np.diff(path,axis=0)
        length = np.linalg.norm(d,axis=1)
        headings = np.arctan2(d[:,1],d[:,0])
        lateral = (abs(headings)>=math.radians(75))&(abs(headings)<=math.radians(105))
        if boundary is not None:
            hit,normal,_ = boundary
            offset = (hit-path[:-1])@normal
            lateral &= (offset>=self.laneWidth/2-TAPE_WIDTH)&(offset<=self.laneWidth/2+2*TAPE_WIDTH)
        lateral &= path[:-1,0]>=0
        for sign in (-1,1):
            ids = np.flatnonzero(lateral&(sign*headings>0))
            for run in np.split(ids,np.flatnonzero(np.diff(ids)!=1)+1):
                if np.sum(length[run])>=2*STEP-1e-9:
                    return True
        return False

    def detectLane(self,mask,valid,hint,accept):
        self.frameCandidates = []
        n = np.count_nonzero(mask)
        if n<15 or n>.60*np.count_nonzero(valid):
            return None
        def attempt(seeds,side):
            for seed in seeds[:2]:
                result = self.trace(seed,mask,valid,side)
                c = self.candidate(result,side)
                if c is None:
                    continue
                p = np.asarray(c['path_m'])
                if abs(p[0,1])>.24 or (hint is None and p[0,0]>X_MIN+.22):
                    continue
                if hint is None and abs(pathFeatures(p)[0])>=math.radians(80):
                    continue
                z = p,1 if side is None else 2,c['confidence']
                self.frameCandidates.append(z)
                if accept(p):
                    return z
            return None
        if hint is not None:
            z = attempt(self.hintSeeds(mask,valid,hint,None),None)
            if z is not None:
                return z
            for side in ('left','right'):
                z = attempt(self.hintSeeds(mask,valid,hint,side),side)
                if z is not None:
                    return z
        z = attempt(self.seeds(mask,valid),None)
        if z is not None:
            return z
        if hint is not None:
            z = self.circle(mask,accept)
            if z is not None:
                return z
        z = attempt(self.gridSeeds(mask,valid,allowHorizontal=hint is not None),None)
        if z is not None:
            return z
        for search in (self.seeds,self.gridSeeds):
            options = []
            for side in ('left','right'):
                seeds = (search(mask,valid,side,allowHorizontal=hint is not None)
                         if search==self.gridSeeds else search(mask,valid,side))
                z = attempt(seeds,side)
                if z is not None:
                    options.append(z)
            if options:
                return min(options,key=lambda z: abs(z[0][0,1])+
                           .025*abs(pathFeatures(z[0])[0])-.025*z[2])
        return None

    def circle(self,mask,accept):
        # A tight U-turn can place its centerline inside the blind zone,
        # even though its outer tape remains visible.
        _,labels,stats,_ = cv2.connectedComponentsWithStats(mask,connectivity=8)
        candidates = []
        for k in np.argsort(stats[1:,cv2.CC_STAT_AREA])[-3:]+1:
            if stats[k,cv2.CC_STAT_AREA]<45:
                continue
            v,u = np.where(labels==k)
            p = toGround(np.column_stack((u,v)))[::max(1,len(u)//600)]
            origin = p.mean(axis=0)
            q = p-origin
            try:
                fit = np.linalg.lstsq(np.column_stack((2*q,np.ones(len(q)))),
                                     np.sum(q*q,axis=1),rcond=None)[0]
            except np.linalg.LinAlgError:
                continue
            center = origin+fit[:2]
            r = float(np.median(np.linalg.norm(p-center,axis=1)))
            err = abs(np.linalg.norm(p-center,axis=1)-r)
            residual = float(np.percentile(err,90))
            if not .12<=r<=.60 or residual>.014:
                continue
            a = np.sort(np.arctan2(p[:,1]-center[1],p[:,0]-center[0]))
            gaps = np.diff(np.r_[a,a[0]+2*math.pi])
            j = int(np.argmax(gaps))
            span = 2*math.pi-gaps[j]
            if span<math.radians(35) or span>math.radians(210):
                continue
            start = a[(j+1)%len(a)]
            for radius in (r-(self.laneWidth+TAPE_WIDTH)/2,
                           r+(self.laneWidth+TAPE_WIDTH)/2):
                if not .10<=radius<=.50:
                    continue
                angles = np.linspace(start,start+span,max(5,round(radius*span/.025)+1))
                path = center+radius*np.column_stack((np.cos(angles),np.sin(angles)))
                for route in (path,path[::-1]):
                    for i in range(len(route)-4):
                        p = route[i:]
                        if p[1,0]<p[0,0]-1e-8 or np.linalg.norm(p[0])>.45:
                            continue
                        if pathLength(p)>=.10 and accept(p):
                            score = abs(p[0,1])+.15*np.linalg.norm(p[0])-.05*pathLength(p)
                            confidence = .55+.15*min(1.,span/1.5)*max(0.,1-residual/.025)
                            if confidence<NAVIGATION['single_confidence']:
                                continue
                            candidates.append((score,p.copy(),confidence))
                            break
        if not candidates:
            return None
        _,path,confidence = min(candidates,key=lambda c:c[0])
        return path,2,confidence

class RouteMemory(PathMemory):
    def prune(self,now,travel):
        good = ((now-self.times>=0)&(now-self.times<=MEMORY['lifetime_s'])&
                (travel-self.travel>=0)&(travel-self.travel<=MEMORY['maximum_distance_m']))
        ids = np.flatnonzero(good)
        if not len(ids):
            self.clear()
            return
        # Keep the contiguous valid segment containing the newest observation.
        # An expired retained tail must not erase the newer observed prefix.
        newest = ids[np.argmax(self.times[ids])]
        a,b = int(newest),int(newest)+1
        while a>0 and good[a-1]:
            a -= 1
        while b<len(good) and good[b]:
            b += 1
        self.points,self.times,self.travel = self.points[a:b],self.times[a:b],self.travel[a:b]

    def joinIndex(self,p):
        if len(self.points)<2:
            return 0
        a = self.project(p[0],p[1]-p[0],tolerance=.065)
        b = self.project(p[2],p[3]-p[2],tolerance=.075)
        if a is None or b is None or b[1]<a[1]-.005 or b[1]-a[1]>.12:
            return None
        return a[0]+1

    def store(self,p,stamp,travel):
        count = self.joinIndex(p)
        if count is None:
            return False
        # Keep a previously reconstructed perpendicular exit when only its
        # incoming section is visible again. Do not overwrite it with a
        # straight extrapolation through the corner.
        if count and len(self.points)-count>=4:
            direction = p[1]-p[0]
            segments = np.diff(self.points[count-1:],axis=0)
            lengths = np.linalg.norm(segments,axis=1)
            alignment = segments@direction/np.maximum(lengths*np.linalg.norm(direction),1e-9)
            if np.sum(lengths[np.abs(alignment)<=math.cos(math.radians(75))])>=2*STEP-1e-9:
                match = self.match(p)
                if match is None:
                    return False
                end = self.project(p[-1],p[-1]-p[-2],tolerance=.045)
                start = self.project(p[0],direction,tolerance=.045)
                arc = pathArc(self.points)
                if start is not None and end is not None and end[1]<arc[-1]-2*STEP:
                    # Renew only the portion actually reobserved.
                    seen = (arc>=start[1])&(arc<=end[1])
                    self.times[seen] = stamp
                    self.travel[seen] = travel
                    return True
        while count and (
            np.linalg.norm(self.points[count-1]-p[0])<.001 or
            np.dot(p[0]-self.points[count-1],p[1]-p[0])<=0
        ):
            count -= 1
        if count and np.linalg.norm(self.points[count-1]-p[0])>.075:
            return False

        tail = len(self.points)
        if len(self.points)>=2 and len(p)>=4:
            matches = [self.project(p[i],p[i]-p[i-1],tolerance=.035)
                       for i in range(len(p)-3,len(p))]
            if all(m is not None for m in matches):
                arcs = [m[1] for m in matches]
                observed = pathLength(p[-3:])
                if arcs[0]<=arcs[1]<=arcs[2] and abs(arcs[2]-arcs[0]-observed)<=.04:
                    oldArc = pathArc(self.points)
                    j = matches[-1][0]+1
                    direction = p[-1]-p[-2]
                    while j<len(self.points) and oldArc[j]-arcs[-1]<=.05:
                        delta = self.points[j]-p[-1]
                        distance = np.linalg.norm(delta)
                        if distance>.05:
                            break
                        if distance>=.005 and np.dot(delta,direction)>0:
                            alignment = np.dot(delta,direction)/(distance*max(np.linalg.norm(direction),1e-9))
                            if alignment>=.65:
                                tail = j
                            break
                        j += 1

        self.points = np.vstack((self.points[:count],p,self.points[tail:]))[-96:]
        self.times = np.r_[self.times[:count],np.full(len(p),stamp),self.times[tail:]][-96:]
        self.travel = np.r_[self.travel[:count],np.full(len(p),travel),self.travel[tail:]][-96:]
        return True

def control(path,mode,curveProbability=0.,corner=False):
    if len(path)<5:
        return None
    a,d = path[:-1],np.diff(path,axis=0)
    length = np.linalg.norm(d,axis=1)
    f = np.clip(-np.sum(a*d,axis=1)/np.maximum(length**2,1e-12),0,1)
    q = a+f[:,None]*d
    dist = np.linalg.norm(q,axis=1)
    ids = np.flatnonzero((length>.001)&(d[:,0]>=-1e-8)&(dist<X_MIN+.20))
    if not len(ids):
        return None
    i = ids[np.argmin(dist[ids])]
    arc = pathArc(path)
    projected = arc[:-1]+f*length
    if np.any((dist[ids]<dist[i]+.02)&(abs(projected[ids]-projected[i])>.15)):
        return None
    remain = np.vstack((q[i],path[i+1:]))
    remain = remain[np.r_[True,np.linalg.norm(np.diff(remain,axis=0),axis=1)>.001]]
    if len(remain)<3 or pathLength(remain)<.075:
        return None
    s = pathArc(remain)
    ss = np.linspace(0,min(s[-1],.35),8)
    near = np.column_stack([np.interp(ss,s,remain[:,j]) for j in (0,1)])
    heading,bend,k = pathFeatures(near)
    sharp = (corner or abs(bend)>math.radians(NAVIGATION['sharp_bend_deg']) or
             abs(heading)>math.radians(NAVIGATION['sharp_heading_deg']) or
             abs(k)>NAVIGATION['sharp_curvature'])
    curved = (abs(bend)>math.radians(NAVIGATION['curve_bend_deg']) or
              curveProbability>NAVIGATION['curve_probability'])
    look = (NAVIGATION['sharp_lookahead_m'] if sharp else
            NAVIGATION['curve_lookahead_m'] if curved else NAVIGATION['straight_lookahead_m'])
    # Count the distance from the robot to the visible/stored path,
    # even when the first usable segment is not segment zero.
    gap = float(dist[i])
    t = min(s[-1],max(.075,look-gap))
    # For a sharp route visible beyond the blind area, use the actual
    # distance to the lookahead circle rather than gap + path length.
    horizontal = corner or (sharp and np.any(np.abs(np.arctan2(np.diff(remain,axis=0)[:,1],
                                                     np.diff(remain,axis=0)[:,0]))>=math.radians(80)))
    if sharp and (gap>=X_MIN or horizontal) and gap<look:
        radial = np.linalg.norm(remain,axis=1)
        crossings = np.flatnonzero((radial[:-1]<look)&(radial[1:]>=look))
        if len(crossings):
            j = crossings[0]
            t = float(np.interp(look,radial[j:j+2],s[j:j+2]))
        elif np.all(radial<look):
            t = s[-1]
        t = min(s[-1],max(.075,t))
    x,y = [float(np.interp(t,s,remain[:,j])) for j in (0,1)]
    if horizontal:
        if x<0 or x*x+y*y<.0025:
            usable = np.flatnonzero((s<=t)&(remain[:,0]>=0)&
                                    (np.linalg.norm(remain,axis=1)>=.05))
            if not len(usable):
                return None
            x,y = map(float,remain[usable[-1]])
    elif x<=.025 or x*x+y*y<.0025:
        return None
    curvature = 2*y/(x*x+y*y)
    v = (NAVIGATION['straight_speed_mps'] if mode==1 else
         NAVIGATION['single_lane_speed_mps'] if mode==2 else NAVIGATION['memory_speed_mps'])
    if sharp:
        v = min(v,NAVIGATION['sharp_turn_speed_mps'])
    elif curved:
        v = min(v,NAVIGATION['curve_speed_mps'])
    # Add heading anticipation only for a sustained, ordered lateral exit.
    # Normal Pure Pursuit is unchanged when no such exit is present.
    if horizontal:
        directions = np.diff(remain,axis=0)
        lengths = np.linalg.norm(directions,axis=1)
        angles = np.arctan2(directions[:,1],directions[:,0])
        lateral = ((abs(angles)>=math.radians(75))&
                   (abs(angles)<=math.radians(105)))
        j = 0
        while j<len(angles):
            if not lateral[j]:
                j += 1
                continue
            end = j+1
            while end<len(angles) and lateral[end] and angles[end]*angles[j]>0:
                end += 1
            if np.sum(lengths[j:end])>=(STEP if corner else 3*STEP)-1e-9:
                exitDirection = np.sum(directions[j:end],axis=0)
                exitHeading = math.atan2(exitDirection[1],exitDirection[0])
                cornerDistance = gap+s[j]
                approach = look+3*STEP
                weight = float(np.clip(1-cornerDistance/max(approach,STEP),0,1))
                curvature += weight*exitHeading/max(look,STEP)
                break
            j = end
    omega = float(np.clip(NAVIGATION['steering_gain']*v*curvature,-MAX_RATE,MAX_RATE))
    if not math.isfinite(v) or v<=0 or not math.isfinite(omega):
        return None
    return dict(linear_velocity_mps=float(v),angular_velocity_deg_s=math.degrees(omega),
                curve_deg=math.degrees(bend),target_m=[x,y])


class CornerPlan:
    def __init__(self,geometry,pose,travel,laneWidth):
        corner,incoming,outgoing,hit,extent,end = geometry
        self.created = time.monotonic()
        self.startTravel = travel
        self.exit = worldPoints(np.array([corner,corner+outgoing]),pose)
        self.exit = self.exit[1]-self.exit[0]
        self.angle = wrapAngle(math.atan2(outgoing[1],outgoing[0])-
                               math.atan2(incoming[1],incoming[0]))
        self.reason = 'Horizontal left turn' if self.angle>0 else 'Horizontal right turn'
        # Round the measured centreline intersection using a feasible
        # differential-drive radius, without inventing a longer exit.
        tanHalf = math.tan(abs(self.angle)/2)
        approach = float(np.dot(corner,incoming))
        exitLength = float(np.dot(end-corner,outgoing))
        self.radius = min(laneWidth/3,approach/tanHalf,exitLength/tanHalf)
        if not math.isfinite(self.radius) or self.radius<WHEEL_BASE/1.8:
            raise ValueError('Insufficient measured room for forward turn')
        offset = self.radius*tanHalf
        start = corner-offset*incoming
        finish = corner+offset*outgoing
        sign = 1 if self.angle>0 else -1
        center = start+sign*self.radius*np.array([-incoming[1],incoming[0]])
        theta = math.atan2(start[1]-center[1],start[0]-center[0])
        angles = np.linspace(theta,theta+self.angle,
                             max(3,math.ceil(abs(self.angle)*self.radius/(STEP/3))+1))
        arc = center+self.radius*np.column_stack((np.cos(angles),np.sin(angles)))
        arc[0],arc[-1] = start,finish
        origin = corner-approach*incoming
        points = np.vstack((origin,arc,end))
        points = points[np.r_[True,np.linalg.norm(np.diff(points,axis=0),axis=1)>1e-6]]
        self.path = worldPoints(points,pose)
        self.arc = pathArc(self.path)
        self.arcStart = float(np.linalg.norm(start-origin))
        self.arcEnd = self.arcStart+pathLength(arc)
        self.progress = 0.
        self.onPath = False
        self.laneWidth = laneWidth
        self.tape = worldPoints(hit+np.linspace(0,extent,max(3,math.ceil(extent/STEP)+1))[:,None]*outgoing,pose)

    def expired(self,travel):
        return (time.monotonic()-self.created>=MEMORY['lifetime_s'] or
                travel-self.startTravel>=MEMORY['maximum_distance_m'])

    def project(self,pose):
        self.onPath = False
        a,d = self.path[:-1],np.diff(self.path,axis=0)
        length = np.linalg.norm(d,axis=1)
        f = np.clip(np.sum((pose[:2]-a)*d,axis=1)/length**2,0,1)
        q = a+f[:,None]*d
        s = self.arc[:-1]+f*length
        error = np.linalg.norm(q-pose[:2],axis=1)
        ids = np.flatnonzero(s>=self.progress-STEP)
        if not len(ids):
            return None
        i = ids[np.argmin(error[ids])]
        if error[i]>self.laneWidth/2-WHEEL_BASE/2:
            return None
        self.progress = max(self.progress,float(s[i]))
        self.onPath = True
        return q[i],d[i]/length[i]

    def ready(self,pose):
        error = wrapAngle(math.atan2(self.exit[1],self.exit[0])-pose[2])
        return (self.onPath and self.progress>=self.arcEnd-STEP and
                abs(error)<=math.radians(NAVIGATION['sharp_heading_deg']/2))

    def accepts(self,p,pose):
        # Reacquire only the outgoing lane, not the incoming parallel lane.
        if len(p)<5 or p[0,0]>X_MIN+.22:
            return False
        world = worldPoints(p,pose)
        d = world[3]-world[0]
        norm = np.linalg.norm(d)
        if norm<STEP or np.dot(d,self.exit)/norm<math.cos(math.radians(35)):
            return False
        delta = world[0]-self.path[-1]
        normal = np.array([-self.exit[1],self.exit[0]])
        return (abs(np.dot(delta,normal))<=self.laneWidth/4 and
                -2*STEP<=np.dot(delta,self.exit)<=X_MIN+.22)

    def visible(self,mask,valid,pose,clearance):
        u,v = toPixel(localPoints(self.tape,pose)).T
        h,w = mask.shape
        inside = (u>=0)&(u<w)&(v>=0)&(v<h)
        u,v = u[inside],v[inside]
        seen = valid[v,u]
        return (np.count_nonzero(seen)>=3 and
                np.count_nonzero(seen & (clearance[v,u]<=TAPE_WIDTH*SCALE))>=
                max(3,math.ceil(.6*np.count_nonzero(seen))))

    def clear(self,mask,valid,pose,clearance,extra=None):
        # Only check currently observed ground. Blind portions keep their
        # original geometry; do not renew them as new camera observations.
        s = np.linspace(self.progress,self.arc[-1],
                        max(2,math.ceil((self.arc[-1]-self.progress)*SCALE)+1))
        points = np.column_stack([np.interp(s,self.arc,self.path[:,j]) for j in (0,1)])
        if extra is not None:
            points = np.vstack((points,extra))
        u,v = toPixel(localPoints(points,pose)).T
        h,w = mask.shape
        inside = (u>=0)&(u<w)&(v>=0)&(v<h)
        u,v = u[inside],v[inside]
        seen = valid[v,u]
        return not np.any(seen & (clearance[v,u]<WHEEL_BASE*SCALE/2))

    def command(self,pose):
        projection = self.project(pose)
        if projection is None or self.arc[-1]-self.progress<STEP/2:
            return None
        q,tangent = projection
        # Local tangent feedback + curvature feedforward, independent of
        # camera orientation and the normal Pure Pursuit target selection.
        error = wrapAngle(math.atan2(tangent[1],tangent[0])-pose[2])
        lateral = np.dot(q-pose[:2],[-tangent[1],tangent[0]])
        v = min(NAVIGATION['sharp_turn_speed_mps'],MAX_RATE*self.radius)
        k = math.copysign(1/self.radius,self.angle) if self.arcStart<=self.progress<self.arcEnd else 0.
        omega = v*k+NAVIGATION['steering_gain']*(error+math.atan2(lateral,self.radius))
        omega = float(np.clip(omega,-min(MAX_RATE,1.8*v/WHEEL_BASE),min(MAX_RATE,1.8*v/WHEEL_BASE)))
        s = min(self.arc[-1],self.progress+self.radius)
        target = np.array([[np.interp(s,self.arc,self.path[:,j]) for j in (0,1)]])
        return dict(linear_velocity_mps=v,angular_velocity_deg_s=math.degrees(omega),
                    curve_deg=math.degrees(self.angle),target_m=localPoints(target,pose)[0].tolist())

=======

import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')   # numpy must not spin a thread pool
os.environ.setdefault('OMP_NUM_THREADS', '1')

import json
import math
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Empty, String
from cv_bridge import CvBridge

from .birdseye_calibration import Birdseye
from .configuration import CAMERA, MEMORY, NAVIGATION, ROBOT, SPEED_PROFILES, resolvePath
from .lane_geometry import (LANE_WIDTH, LANE_WIDTH_MAX, LANE_WIDTH_MIN, SCALE, STEP,
                            TAPE_WIDTH, WHEEL_BASE, WHEEL_DIAMETER, X_MAX, X_MIN, Y_MAX,
                            Y_MIN, localPoints, pathArc, toGround, worldPoints,
                            wrapAngle)

# ---------------------------------------------------------------- settings
FRAME_AGE = NAVIGATION['frame_age_s']
FEEDBACK_TIMEOUT = NAVIGATION['feedback_timeout_s']
CAMERA_LOSS = NAVIGATION['camera_loss_s']
CONTROL_PERIOD = max(.02, NAVIGATION['update_interval_s'])
OMEGA_ACCEL = NAVIGATION['omega_accel_rad_s2']

# Centre-line tracking: lateral error decays over about this distance.
TRACKING = NAVIGATION['tracking_distance_m']
K_LATERAL = 1 / TRACKING ** 2
K_HEADING = 1.8 / TRACKING

# Firmware: forward wheels only, |omega| <= 1.8 v / wheel base.
MAX_CURVATURE = 1.8 / WHEEL_BASE * .95

MEMORY_DISTANCE = MEMORY['maximum_distance_m']   # how long a stored point lives (travel)
BLIND_DISTANCE = MEMORY['recovery_distance_m']   # driving without a new detection

PATH_SPACING = .01                               # stored route resolution
PATH_SMOOTHING = .03                             # Gaussian sigma; rounds square corners


class SpeedProfile:
    """One entry of speed_profiles in robot.yaml."""

    def __init__(self, name):
        if name not in SPEED_PROFILES:
            raise ValueError(f'Unknown speed_mode {name!r}; choose from {list(SPEED_PROFILES)}')
        p = SPEED_PROFILES[name]
        self.name = name
        self.straight = p['straight_speed_mps']
        self.single = p['single_lane_speed_mps']
        self.memory = p['memory_speed_mps']
        self.minimum = p['min_speed_mps']
        self.lateralAccel = p['lateral_accel_mps2']
        self.accel = p['accel_mps2']
        self.brake = p['brake_mps2']
        self.maxRate = math.radians(p['max_turn_rate_deg_s'])
        self.maxWheel = p['max_wheel_speed_mps']


RAY = np.arange(.004, .26, .004)                 # ~2 px steps at 550 px/m
TURNS = np.radians([0, 6, -6, 12, -12, 20, -20, 30, -30, 42, -42, 55, -55, 70, -70, 90, -90])
SEED_HEADINGS = np.radians(np.arange(-75, 76, 5))
WIDTH_TOL = .02


def stampNS(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def normals(headings):
    h = np.asarray(headings, float).reshape(-1)
    return np.column_stack((-np.sin(h), np.cos(h)))


def headingsOf(path):
    d = np.gradient(path, axis=0)
    return np.arctan2(d[:, 1], d[:, 0])


def smoothPath(path, born):
    """Resample a path every 1 cm, low-pass it and return its signed curvature (left > 0)."""
    arc = pathArc(path)
    s = np.r_[np.arange(0, arc[-1], PATH_SPACING), arc[-1]]
    p = np.column_stack([np.interp(s, arc, path[:, j]) for j in (0, 1)])
    b = np.interp(s, arc, born)
    n = int(round(PATH_SMOOTHING / PATH_SPACING))
    x = np.arange(-3 * n, 3 * n + 1)
    kernel = np.exp(-.5 * (x / n) ** 2)
    kernel /= kernel.sum()
    padded = np.pad(p, ((3 * n, 3 * n), (0, 0)), mode='edge')
    smooth = np.column_stack([np.convolve(padded[:, j], kernel, mode='valid') for j in (0, 1)])
    if len(smooth) < 5:
        return smooth, b, np.zeros(len(smooth))
    d = np.gradient(smooth, axis=0)
    a = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    k = np.gradient(a) / np.maximum(np.linalg.norm(d, axis=1), 1e-9)
    k = np.convolve(np.pad(k, 2, mode='edge'), np.ones(5) / 5, mode='valid')
    return smooth, b, np.clip(k, -MAX_CURVATURE, MAX_CURVATURE)


def cleanMask(mask, valid):
    """Close pixel gaps in the tape and drop specks smaller than one tape width."""
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    mask[~valid] = 0
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    keep = np.maximum(stats[:, cv2.CC_STAT_WIDTH], stats[:, cv2.CC_STAT_HEIGHT]) >= TAPE_WIDTH * SCALE
    keep[0] = False
    return keep[labels].astype(np.uint8) * 255


# ---------------------------------------------------------------- perception
class LanePerception:
    """Finds lane centre lines in a bird's-eye tape mask (robot frame, metres)."""

    def __init__(self, valid):
        self.setValid(valid)
        self.laneWidth = LANE_WIDTH       # inner edge to inner edge, slowly adapted
        self.lines = []                   # tape centre lines of the last frame

    def setValid(self, valid):
        self.valid = valid
        self.h, self.w = valid.shape
        self.code = np.zeros((self.h + 2) * (self.w + 2), np.uint8)

    def setFrame(self, mask):
        """Per frame: one lookup image with a 1-pixel border.
        0 outside the camera view, 1 visible floor, 2 visible tape."""
        code = np.zeros((self.h + 2, self.w + 2), np.uint8)
        code[1:-1, 1:-1] = self.valid
        code[1:-1, 1:-1][mask > 0] = 2
        self.code = code.ravel()

    # ---- low level
    def index(self, points):
        """Flat index into the bordered lookup images; points off the image hit the border."""
        p = np.asarray(points, float)
        u = np.rint((Y_MAX - p[..., 1]) * SCALE).astype(np.intp) + 1
        v = np.rint((X_MAX - p[..., 0]) * SCALE).astype(np.intp) + 1
        np.minimum(np.maximum(u, 0, out=u), self.w + 1, out=u)
        np.minimum(np.maximum(v, 0, out=v), self.h + 1, out=v)
        return v * (self.w + 2) + u

    def lookup(self, points):
        """0 outside the camera view, 1 visible floor, 2 visible tape."""
        return self.code[self.index(points)]

    def measure(self, points, headings, mask):
        """Distance to the first visible tape on the left and right of each point."""
        p = np.asarray(points, float).reshape(-1, 2)
        n = normals(headings)
        result = []
        for sign in (1., -1.):
            q = p[:, None, :] + sign * n[:, None, :] * RAY[None, :, None]
            code = self.lookup(q)
            # The ray must stay inside the camera view until it meets tape.
            seen = np.logical_and.accumulate(code > 0, axis=1)
            hit = seen & (code == 2)
            result.append((hit.any(axis=1), RAY[hit.argmax(axis=1)]))
        (okL, dl), (okR, dr) = result
        return okL, dl, okR, dr

    def centre(self, points, headings, mask):
        """Re-centre points between the tapes. kind: 2 both tapes, 1 one tape, 0 none."""
        p = np.asarray(points, float).reshape(-1, 2)
        okL, dl, okR, dr = self.measure(p, headings, mask)
        half = self.laneWidth / 2
        width = dl + dr
        pair = okL & okR & (width >= LANE_WIDTH_MIN - WIDTH_TOL) & (width <= LANE_WIDTH_MAX + WIDTH_TOL)
        left = okL & ~pair & (np.abs(dl - half) <= .07)
        right = okR & ~pair & ~left & (np.abs(dr - half) <= .07)
        shift = np.select([pair, left, right], [(dl - dr) / 2, dl - half, half - dr], np.nan)
        kind = np.select([pair, left | right], [2, 1], 0)
        c = p + np.nan_to_num(shift)[:, None] * normals(headings)
        onTape = self.lookup(c) == 2
        kind = np.where(onTape | ~np.isfinite(shift), 0, kind)
        return c, kind, np.where(pair, width, np.nan)

    # ---- tracing
    def trace(self, start, heading, mask, maxLength, pairOnly=False):
        points, kinds, widths = [np.asarray(start, float)], [], []
        h, length = heading, 0.
        while length < maxLength:
            hs = h + TURNS
            q = points[-1] + STEP * np.column_stack((np.cos(hs), np.sin(hs)))
            c, kind, width = self.centre(q, hs, mask)
            move = c - points[-1]
            dist = np.linalg.norm(move, axis=1)
            forward = move @ np.array([math.cos(h), math.sin(h)])
            good = (kind > 0) & (dist >= .5 * STEP) & (dist <= 1.8 * STEP) & (forward > .3 * STEP)
            # One tape cannot justify a sharp turn; diagonal rays give false readings.
            good &= (kind == 2) | ((not pairOnly) & (np.abs(TURNS) <= math.radians(20)))
            if len(points) > 6:
                old = np.asarray(points[:-5])
                good &= np.min(np.linalg.norm(c[:, None] - old[None], axis=2), axis=1) > STEP
            if not good.any():
                break
            cost = np.linalg.norm(c - q, axis=1) / STEP + .25 * np.abs(TURNS) + .6 * (kind == 1)
            i = np.flatnonzero(good)[np.argmin(cost[good])]
            points.append(c[i])
            kinds.append(kind[i])
            widths.append(width[i])
            length += dist[i]
            base = points[max(0, len(points) - 4)]
            target = math.atan2(*(points[-1] - base)[::-1])
            h += float(np.clip(wrapAngle(target - h), -.8, .8))
        return np.asarray(points), np.asarray(kinds, int), np.asarray(widths, float), \
            self.blockedAhead(points[-1], h, mask)

    def blockedAhead(self, point, heading, mask):
        """True when visible tape lies straight ahead of a path end (a dead end)."""
        ahead = point + np.arange(.02, .10, .004)[:, None] * np.array([math.cos(heading), math.sin(heading)])
        return bool(np.any(self.lookup(ahead) == 2))

    # ---- seeds
    def pairSeeds(self, mask, limit=6):
        """Lane centres between two tapes, searched over the whole visible ground."""
        seeds = []
        for x in np.arange(X_MIN + .01, X_MAX - .03, .02):
            v = int(round((X_MAX - x) * SCALE))
            row, visible = mask[v] > 0, self.valid[v]
            d = np.diff(np.r_[0, row.astype(np.int8), 0])
            starts, ends = np.flatnonzero(d == 1), np.flatnonzero(d == -1)
            for a, b in zip(ends[:-1], starts[1:]):
                gap = (b - a) / SCALE
                if not LANE_WIDTH_MIN - .03 <= gap <= 2 * LANE_WIDTH_MAX or not visible[a:b].all():
                    continue
                p = toGround(np.array([(a + b - 1) / 2, v]))
                if any(np.linalg.norm(p - s[0]) < .06 for s in seeds):
                    continue
                okL, dl, okR, dr = self.measure(np.repeat(p[None], len(SEED_HEADINGS), 0),
                                                SEED_HEADINGS, mask)
                width = np.where(okL & okR, dl + dr, np.inf)
                if not LANE_WIDTH_MIN - WIDTH_TOL <= width.min() <= LANE_WIDTH_MAX + WIDTH_TOL:
                    continue
                # The lane direction gives the narrowest cross-section; pixel steps make
                # several headings equal, so take the middle of the narrowest group.
                group = np.flatnonzero(width <= width.min() + .006)
                j = int(group[len(group) // 2])
                c = p + normals(SEED_HEADINGS[j])[0] * (dl[j] - dr[j]) / 2
                seeds.append((c, float(SEED_HEADINGS[j])))
                if len(seeds) >= limit:
                    return seeds
        return seeds

    def hintSeeds(self, mask, hint):
        """Re-measure the stored route where the camera can see it."""
        if hint is None or len(hint) < 4:
            return []
        h = headingsOf(hint)
        ids = np.flatnonzero((self.lookup(hint) > 0) & (hint[:, 0] <= X_MAX - .05))
        seeds = []
        for i in ids[::10][:4]:
            hs = h[i] + TURNS[:5]
            c, kind, _ = self.centre(np.repeat(hint[i][None], len(hs), 0), hs, mask)
            good = np.flatnonzero(kind > 0)
            if len(good):
                j = good[np.argmin(np.linalg.norm(c[good] - hint[i], axis=1))]
                if np.linalg.norm(c[j] - hint[i]) < self.laneWidth / 3:
                    seeds.append((c[j], float(hs[j])))
        return seeds

    def singleSeeds(self, mask):
        """Last resort: one visible tape, lane assumed on the side facing the robot."""
        for x in np.arange(X_MIN + .02, X_MAX - .1, .02):
            v = int(round((X_MAX - x) * SCALE))
            d = np.diff(np.r_[0, (mask[v] > 0).astype(np.int8), 0])
            starts, ends = np.flatnonzero(d == 1), np.flatnonzero(d == -1) - 1
            seeds = []
            for a, b in zip(starts, ends):
                ya, yb = toGround(np.array([[a, v], [b, v]]))[:, 1]
                if min(ya, yb) > 0:        # tape on the left, lane to its right
                    seeds.append((np.array([x, min(ya, yb) - self.laneWidth / 2]), 0.))
                elif max(ya, yb) < 0:
                    seeds.append((np.array([x, max(ya, yb) + self.laneWidth / 2]), 0.))
            if seeds:
                return seeds
        return []

    # ---- one visible tape (outer edge of a hairpin, narrow view)
    def followTape(self, tape, start, heading):
        """Walk along the tape, re-centring across it at every step."""
        across = np.arange(-2 * TAPE_WIDTH, 2 * TAPE_WIDTH + 1e-9, .002)
        points, h = [start], heading
        # Small turns first; a gap in the tape is jumped only straight ahead.
        steps = np.r_[np.full(7, STEP), np.full(3, 2 * STEP), np.full(3, 3 * STEP)]
        turns = np.radians([0, 10, -10, 20, -20, 35, -35, 0, 8, -8, 0, 8, -8])
        for _ in range(40):
            a = h + turns
            q = points[-1] + steps[:, None] * np.column_stack((np.cos(a), np.sin(a)))
            n = np.column_stack((-np.sin(a), np.cos(a)))
            hit = self.lookup(q[:, None] + across[None, :, None] * n[:, None]) == 2
            ok = np.flatnonzero(hit.sum(axis=1) >= 3)
            if not len(ok):
                break
            i = ok[0]
            best, step = q[i] + across[hit[i]].mean() * n[i], steps[i]
            if step > STEP:                                    # fill the jumped gap
                points.extend(np.linspace(points[-1], best, int(round(step / STEP)) + 1)[1:-1])
            points.append(best)
            base = points[max(0, len(points) - 4)]
            h = math.atan2(best[1] - base[1], best[0] - base[0])
        return np.asarray(points)

    def tapeLine(self, component, tape):
        """Centre line of the tape through one component, from the end nearest the robot."""
        v, u = np.nonzero(component)
        ground = toGround(np.column_stack((u, v)))
        p = ground[np.argmin(np.linalg.norm(ground, axis=1))]
        near = ground[np.linalg.norm(ground - p, axis=1) < .06]
        if len(near) < 5:
            return None
        d = np.linalg.svd(near - near.mean(axis=0), full_matrices=False)[2][0]
        h = math.atan2(d[1], d[0])
        line = np.vstack((self.followTape(tape, p, h + math.pi)[::-1], self.followTape(tape, p, h)[1:]))
        if len(line) < 5:
            return None
        if np.linalg.norm(line[-1]) < np.linalg.norm(line[0]):
            line = line[::-1]                                  # start at the end nearest the robot
        # Remove pixel noise, keep the end points.
        return np.vstack((line[:1], np.column_stack(
            [np.convolve(line[:, j], np.ones(3) / 3, 'valid') for j in (0, 1)]), line[-1:]))

    def tapeCandidates(self, mask):
        count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        order = np.argsort(-stats[1:, cv2.CC_STAT_AREA])[:4] + 1
        offset = (self.laneWidth + TAPE_WIDTH) / 2
        out, lines = [], []
        self.lines = lines
        for k in order:
            if max(stats[k, cv2.CC_STAT_WIDTH], stats[k, cv2.CC_STAT_HEIGHT]) < .08 * SCALE:
                continue
            line = self.tapeLine(labels == k, mask > 0)
            if line is None or any(np.median(np.min(np.linalg.norm(
                    line[:, None] - o[None], axis=2), axis=1)) < .03 for o in lines):
                continue                                       # same tape seen across a gap
            lines.append(line)
            for side in (1., -1.):                             # lane left / right of the tape
                centre = line + side * offset * normals(headingsOf(line))
                # Inside a bend the offset folds over itself; keep only points that
                # are a full offset away from every part of the tape (trims corners).
                dist = np.min(np.linalg.norm(centre[:, None] - line[None], axis=2), axis=1)
                centre = centre[dist >= .95 * offset]
                if len(centre) < 5 or np.max(np.linalg.norm(np.diff(centre, axis=0), axis=1)) > .25:
                    continue
                clear = self.lookup(centre) != 2
                end = int(np.argmin(clear)) if not clear.all() else len(centre)
                if end >= 5:
                    out.append(centre[:end])
        return out

    # ---- candidates
    def candidates(self, mask, hint=None):
        self.setFrame(mask)
        seeds = self.hintSeeds(mask, hint) + self.pairSeeds(mask)
        if not seeds:
            seeds = self.singleSeeds(mask)
        out = []
        for start, heading in seeds[:5]:
            if any(np.min(np.linalg.norm(c['path'] - start, axis=1)) < .05 for c in out):
                continue                                       # this lane is already traced
            fwd, fk, fw, deadEnd = self.trace(start, heading, mask, .70)
            back, bk, bw, _ = self.trace(start, heading + math.pi, mask, .35, pairOnly=True)
            path = np.vstack((back[::-1][:-1], fwd))
            kinds = np.r_[bk[::-1], fk]
            widths = np.r_[bw[::-1], fw]
            if len(path) < 5:
                continue
            if any(self.same(path, c['path']) for c in out):
                continue
            paired = np.mean(kinds == 2) if len(kinds) else 0.
            out.append(dict(path=path, mode=1 if paired >= .5 else 2, deadEnd=deadEnd,
                            confidence=float(.5 + .45 * paired),
                            width=float(np.nanmedian(widths)) if np.isfinite(widths).any() else np.nan))
        for path in self.tapeCandidates(mask):
            if not any(self.same(path, c['path']) for c in out):
                d = path[-1] - path[-2]
                out.append(dict(path=path, mode=2, confidence=.55, width=np.nan,
                                deadEnd=self.blockedAhead(path[-1], math.atan2(d[1], d[0]), mask)))
        # Join each candidate to the robot. A path is cut where it comes closer
        # than 4 cm to visible tape; if that happens before the measured part
        # starts (the robot would cross tape to reach it) the path is dropped.
        clearance = cv2.copyMakeBorder(
            cv2.distanceTransform((mask == 0).astype(np.uint8), cv2.DIST_L2, 5) / SCALE,
            1, 1, 1, 1, cv2.BORDER_CONSTANT, value=1.).ravel()
        result = []
        for c in out:
            path, lateral, angle, gap = anchor(c['path'], self.laneWidth)
            path = removeKinks(path)
            if len(path) < 5:
                continue
            arc = pathArc(path)
            s = np.arange(0, arc[-1], .01)
            dense = np.column_stack([np.interp(s, arc, path[:, j]) for j in (0, 1)])
            i = self.index(dense)
            close = np.flatnonzero((self.code[i] > 0) & (clearance[i] < .04))
            if len(close):
                cut = s[close[0]]
                if cut <= gap + STEP:
                    continue
                path = path[arc < cut]
                c['deadEnd'] = True
            if len(path) < 5:
                continue
            c.update(path=path, lateral=lateral, angle=angle, gap=gap, length=float(pathArc(path)[-1]))
            result.append(c)
        return result

    @staticmethod
    def same(a, b):
        d = np.linalg.norm(a[:, None] - b[None], axis=2)
        return np.median(d.min(axis=1)) < .04 and np.median(d.min(axis=0)) < .04

    def adaptWidth(self, width):
        if np.isfinite(width):
            self.laneWidth = float(np.clip(.95 * self.laneWidth + .05 * width,
                                           LANE_WIDTH_MIN, LANE_WIDTH_MAX))


def anchor(path, laneWidth):
    """Connect a path to the robot.

    Returns (path, lateral offset of the robot, path angle at the robot, unseen gap).
    A path that runs roughly along the robot (within 45 degrees) is extended
    backwards along its first direction. One that passes inside the lane just
    ahead but points sideways (the outgoing leg of a corner) is joined to the
    robot by a straight bridge to its nearest such point.
    """
    d = path[1] - path[0]
    d /= max(np.linalg.norm(d), 1e-9)
    gap = float(path[0] @ d)                     # path starts this far ahead of the robot
    extended = path
    if gap > STEP:
        extended = np.vstack((path[0] - np.arange(gap, 0, -STEP)[:, None] * d, path))
    i = int(np.argmin(np.linalg.norm(extended, axis=1)))
    t = extended[min(i + 1, len(extended) - 1)] - extended[max(i - 1, 0)]
    t /= max(np.linalg.norm(t), 1e-9)
    lateral = float(t[0] * extended[i, 1] - t[1] * extended[i, 0])
    angle = math.atan2(t[1], t[0])
    aligned = abs(lateral) <= laneWidth / 2 and abs(angle) <= math.radians(45)
    if aligned:
        return extended, lateral, angle, max(gap, 0.)
    ahead = np.flatnonzero((path[:, 0] > 0) & (path[:, 0] <= .25) &
                           (np.abs(path[:, 1]) <= laneWidth / 2 - .03))
    if len(ahead):
        j = ahead[np.argmin(np.linalg.norm(path[ahead], axis=1))]
        start = path[j]
        n = max(2, int(np.linalg.norm(start) / STEP))
        bridge = np.linspace([0., 0.], start, n + 1)[:-1]
        return np.vstack((bridge, path[j:])), 0., math.atan2(start[1], start[0]), float(np.linalg.norm(start))
    return extended, lateral, angle, max(gap, 0.)


# ---------------------------------------------------------------- route memory and control
class Route:
    """Stored lane centre line in world coordinates and the centre-line controller."""

    def __init__(self, profile):
        self.profile = profile
        self.laneWidth = LANE_WIDTH
        self.clear()

    def clear(self):
        self.path = None          # (N,2) world, 1 cm spacing, smoothed
        self.born = None          # travel when each point was observed
        self.arc = None
        self.kappa = None
        self.progress = 0.
        self.mode = 0
        self.confidence = 0.
        self.deadEnd = False
        self.detectTravel = None
        self.seenLast = False     # the newest processed frame confirmed the lane

    def setPath(self, path, born):
        self.path, self.born, self.kappa = smoothPath(path, born)
        self.arc = pathArc(self.path)

    def disagreement(self, world, worst=False):
        """Median (or largest) distance of a new path from the stored one, where they overlap."""
        if self.path is None or len(self.path) < 3:
            return 0.
        d = np.linalg.norm(world[:, None] - self.path[None], axis=2)
        j = d.argmin(axis=1)
        overlap = (j > 0) & (j < len(self.path) - 1)
        if overlap.sum() < 3:
            return 0.
        return float((np.max if worst else np.median)(d.min(axis=1)[overlap]))

    def update(self, world, gap, travel, mode, confidence, deadEnd=False):
        """Store a new measurement. world: candidate path in world coordinates whose
        first `gap` metres are an unmeasured link to the robot."""
        born = np.full(len(world), travel)
        if self.path is not None and len(self.path) > 2:
            # Under and just behind the robot, keep the route measured earlier
            # (when it was in view) instead of the unmeasured link.
            arc = pathArc(world)
            measured = world[arc >= gap - 1e-6]
            if len(measured) >= 3:
                d = np.linalg.norm(self.path - measured[0], axis=1)
                j = int(np.argmin(d))
                i0 = int(np.searchsorted(self.arc, self.progress - .10))
                if (d[j] < .04 and i0 < j < len(self.path) - 1 and
                        (self.path[j + 1] - self.path[j]) @ (measured[1] - measured[0]) > 0):
                    world = np.vstack((self.path[i0:j], measured))
                    born = np.r_[self.born[i0:j], np.full(len(measured), travel)]
            # Keep the part of the old route beyond the new view (the rest of a hairpin).
            end, tangent = world[-1], world[-1] - world[-2]
            d = np.linalg.norm(self.path - end, axis=1)
            j = int(np.argmin(d))
            if d[j] < .05 and j < len(self.path) - 2 and (self.path[j + 1] - self.path[j]) @ tangent > 0:
                world = np.vstack((world, self.path[j + 1:]))
                born = np.r_[born, self.born[j + 1:]]
        self.setPath(world, born)
        self.progress = 0.
        self.mode, self.confidence, self.deadEnd = mode, confidence, deadEnd
        self.detectTravel = travel
        self.seenLast = True

    def prune(self, travel):
        """Drop points measured too long ago; keep the valid stretch around the robot."""
        if self.path is None:
            return
        valid = travel - self.born <= MEMORY_DISTANCE
        i = min(int(np.searchsorted(self.arc, self.progress)), len(valid) - 1)
        if not valid[i]:
            self.clear()
            return
        bad = np.flatnonzero(~valid)
        a = int(bad[bad < i].max()) + 1 if np.any(bad < i) else 0
        b = int(bad[bad > i].min()) if np.any(bad > i) else len(valid)
        if b - a < 5:
            self.clear()
        elif a > 0 or b < len(valid):
            shift = self.arc[a]
            self.path, self.born, self.kappa = self.path[a:b], self.born[a:b], self.kappa[a:b]
            self.arc = self.arc[a:b] - shift
            self.progress -= shift

    def fresh(self, travel):
        """The lane is measured: the newest processed frame found it. Driving between
        two frames is not "stored route" driving, however slow the computer is."""
        return self.seenLast and self.detectTravel is not None and \
            travel - self.detectTravel < BLIND_DISTANCE

    def laneHalf(self):
        return self.laneWidth / 2 + .03

    def command(self, pose, travel, speedNow):
        """Returns (v, curvature, display target) or the reason for holding."""
        if self.path is None:
            return 'No lane'
        if travel - self.detectTravel > BLIND_DISTANCE:
            return self.lost('Lane lost - blind distance used up')
        local = localPoints(self.path, pose)
        arc, p = self.arc, self.profile
        a, d = local[:-1], np.diff(local, axis=0)
        length = np.maximum(np.linalg.norm(d, axis=1), 1e-9)
        raw = -np.sum(a * d, axis=1) / length**2
        f = np.clip(raw, 0, 1)
        q = a + f[:, None] * d
        dist = np.linalg.norm(q, axis=1)
        # Just behind the start of the route (a standing robot whose route was
        # re-smoothed, or a start the camera cannot see): only the sideways offset counts.
        if raw[0] < 0 and -raw[0] * length[0] < .30:
            dist[0] = abs(a[0, 0] * d[0, 1] - a[0, 1] * d[0, 0]) / length[0]
        s = arc[:-1] + f * length
        # Search only near the previous progress: never jump to the other leg of a U.
        window = (s >= self.progress - .05) & (s <= self.progress + .30)
        if not window.any():
            return self.lost('Lane lost - past end of route')
        i = np.flatnonzero(window)[np.argmin(dist[window])]
        if dist[i] > self.laneHalf():
            return self.lost('Lane lost - robot left the route')
        s0 = float(s[i])
        self.progress = max(self.progress, s0)
        remaining = arc[-1] - s0
        if remaining < .05:
            return self.lost('Lane lost - end of route')

        # Curvature of the centre line (feed-forward, slightly ahead to cover the
        # motor lag) plus correction of the lateral and heading error.
        t = d[i] / length[i]
        lateral = float(-(q[i] @ np.array([-t[1], t[0]])))       # robot left of centre > 0
        heading = math.atan2(t[1], t[0])                         # centre line vs robot
        preview = .02 + .12 * speedNow
        k = (float(np.interp(s0 + preview, arc, self.kappa))
             - K_LATERAL * lateral + K_HEADING * math.sin(heading))
        k = float(np.clip(k, -MAX_CURVATURE, MAX_CURVATURE))

        # Speed: the limit for each curve ahead, reachable with gentle braking.
        cap = p.straight if self.fresh(travel) and self.mode == 1 else \
            p.single if self.fresh(travel) else p.memory
        ahead = (arc >= s0) & (arc <= s0 + 1.)
        curve = np.sqrt(p.lateralAccel / np.maximum(np.abs(self.kappa[ahead]), 1e-3))
        curve = np.clip(curve, p.minimum, cap)
        v = float(np.min(np.sqrt(curve ** 2 + 2 * p.brake * (arc[ahead] - s0))))
        if self.deadEnd:                    # tape ahead, the way on is not seen yet: crawl up
            v = min(v, p.minimum + .6 * max(remaining - .12, 0.))
        v = min(v, max(.04, math.sqrt(2 * p.brake * max(remaining - .05, 0.))),
                max(p.minimum, math.sqrt(p.lateralAccel / max(abs(k), 1e-3))),
                max(p.minimum, cap * (1 - abs(lateral) / .10)))     # off centre: slow down
        v = min(v, p.maxRate / max(abs(k), 1e-6),                 # keep the curvature
                p.maxWheel / (1 + abs(k) * WHEEL_BASE / 2))       # outer wheel limit
        st = min(arc[-1], s0 + .15)
        target = [float(np.interp(st, arc, local[:, j])) for j in (0, 1)]
        return v, k, target

    def lost(self, reason):
        """An unusable route is dropped, so the next frame starts from what is seen."""
        self.clear()
        return reason

    def localPath(self, pose, count=40):
        if self.path is None:
            return []
        p = localPoints(self.path, pose)
        return p[::max(1, len(p) // count)].round(4).tolist()


def removeKinks(path):
    """Drop points where a path doubles back on itself (> 100 degree turn)."""
    keep = [path[0]]
    for p in path[1:]:
        d = p - keep[-1]
        if np.linalg.norm(d) < STEP / 3:
            continue
        if len(keep) >= 2:
            prev = keep[-1] - keep[-2]
            if d @ prev < math.cos(math.radians(100)) * np.linalg.norm(d) * np.linalg.norm(prev):
                continue
        keep.append(p)
    return np.asarray(keep)


def selectCandidate(candidates, route, capturePose, laneWidth):
    """Pick the detected lane that contains the robot and agrees with the route."""
    best = None
    for c in candidates:
        path, lateral, angle, gap = c['path'], c['lateral'], c['angle'], c['gap']
        if abs(lateral) > laneWidth / 2 + .02 or abs(angle) > math.radians(80) or gap > .40:
            continue
        world = worldPoints(path, capturePose)
        # A stored route that runs into tape must not block a lane that continues.
        off = 0. if route.deadEnd and not c['deadEnd'] else route.disagreement(world)
        # A lane that runs into tape must not replace a stored lane that turns away
        # before that tape (a corner seen earlier, now partly out of view).
        if c['deadEnd'] and route.path is not None and not route.deadEnd and \
                route.disagreement(world, worst=True) > .08:
            continue
        reanchor = c['mode'] == 1 and gap < .25 and abs(lateral) < laneWidth / 4
        if off > .07 and not reanchor:
            continue
        length = c['length']
        score = (abs(lateral) / laneWidth + .3 * abs(angle) + 4 * off + .3 * gap
                 - .3 * min(length, .6) + .15 * (c['mode'] == 2) + .5 * c['deadEnd'])
        if best is None or score < best[0]:
            best = (score, world, c)
    return best


# ---------------------------------------------------------------- vision (no ROS)
class Vision:
    """Camera image -> bird's-eye tape mask -> lane candidates.

    Runs in its own process on the robot (VisionProcess), so the image work does
    not share Python's interpreter lock with the ROS callbacks."""

    def __init__(self, mode, autoCorrect):
        cv2.setNumThreads(1)
        self.mode = mode
        self.neural = None
        if mode == 'neural':
            from .neural_segmentation import NeuralSegmentation
            self.neural = NeuralSegmentation()
        birdseye = Birdseye(resolvePath(CAMERA['calibration_file']))
        self.calibration = birdseye.H
        self.imageSize = tuple(int(a) for a in birdseye.image_size)
        self.size = (round((Y_MAX - Y_MIN) * SCALE) + 1, round((X_MAX - X_MIN) * SCALE) + 1)
        self.autoCorrect = autoCorrect
        self.cameraScale, self.cameraTilt = 1., 0.
        self.perception = None
        self.setWarp(1., 0.)

    def process(self, frame, hint, laneWidth, wantMask):
        """Returns (mask or None, candidates, camera warning or None)."""
        self.perception.laneWidth = laneWidth
        mask = self.birdseyeMask(frame)
        candidates = self.perception.candidates(mask, hint)
        warning = self.estimateCamera() if self.autoCorrect and candidates else None
        return (mask if wantMask else None), candidates, warning

    def setWarp(self, scale, tilt):
        """Bird's-eye warp with a correction for a camera moved since calibration:
        ground (x, y) -> (x, y) / (scale * (1 + tilt * x))."""
        self.cameraScale, self.cameraTilt = scale, tilt
        toImage = np.array([[0, -SCALE, Y_MAX * SCALE], [-SCALE, 0, X_MAX * SCALE], [0, 0, 1]], np.float64)
        correction = np.array([[1, 0, 0], [0, 1, 0], [scale * tilt, 0, scale]], np.float64)
        self.warpMatrix = toImage @ correction @ self.calibration
        w, h = self.imageSize
        full = self.warp(np.full((h, w), 255, np.uint8))
        self.valid = cv2.erode((full == 255).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        self.groundROI = cv2.warpPerspective(
            self.valid.astype(np.uint8) * 255, self.warpMatrix, (w, h),
            flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP) > 0
        if self.perception is None:
            self.perception = LanePerception(self.valid)
        else:
            self.perception.setValid(self.valid)

    def estimateCamera(self):
        """Two straight, parallel tapes are a known lane width apart at every distance.
        A different width means the camera height or tilt changed since calibration;
        a width that changes with distance means it tilted. Correct the warp slowly."""
        fits = []
        for line in self.perception.lines:
            if np.ptp(line[:, 0]) < .12:
                continue
            slope, offset = np.polyfit(line[:, 0], line[:, 1], 1)
            if np.max(np.abs(line[:, 1] - slope * line[:, 0] - offset)) <= .015 and abs(slope) < .6:
                fits.append((slope, offset, line[:, 0].min(), line[:, 0].max()))
        best = None
        for i, (mL, cL, a0, a1) in enumerate(fits):
            for j, (mR, cR, b0, b1) in enumerate(fits):
                x0, x1 = max(a0, b0), min(a1, b1)
                if i == j or x1 - x0 < .10 or abs(mL - mR) > .6:
                    continue
                gap = cL - cR + (mL - mR) * (x0 + x1) / 2 - TAPE_WIDTH   # left minus right tape
                if not .5 * LANE_WIDTH < gap < 2. * LANE_WIDTH:
                    continue
                if best is None or abs(gap - LANE_WIDTH) < abs(best[0] - LANE_WIDTH):
                    best = (gap, mL, cL, mR, cR)
        if best is None:
            return None
        _, mL, cL, mR, cR = best
        cos = math.cos(math.atan((mL + mR) / 2))
        width0 = (cL - cR) * cos - TAPE_WIDTH                  # inner width at x = 0
        growth = (mL - mR) * cos                                # width change per metre
        if width0 <= 0:
            return None
        scale = self.cameraScale * (width0 / LANE_WIDTH) ** .3
        tilt = self.cameraTilt + .3 * growth / width0 / self.cameraScale
        scale, tilt = float(np.clip(scale, .6, 1.6)), float(np.clip(tilt, -1.5, 1.5))
        if abs(scale - self.cameraScale) > .005 or abs(tilt - self.cameraTilt) > .01:
            moved = abs(scale - 1) > .08 or abs(tilt) > .15
            wasMoved = abs(self.cameraScale - 1) > .08 or abs(self.cameraTilt) > .15
            self.setWarp(scale, tilt)
            if moved and not wasMoved:
                return (f'Camera moved since calibration; correcting (scale {scale:.2f}, '
                        f'tilt {tilt:+.2f}/m). Recalibrate when convenient.')
        return None

    def warp(self, image):
        return cv2.warpPerspective(image, self.warpMatrix, self.size, flags=cv2.INTER_LINEAR)

    def segment(self, frame):
        if self.mode == 'neural':
            return self.neural.segment(frame)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        if self.mode == 'blue':
            return cv2.inRange(hsv, (90, 60, 40), (135, 255, 255)) | \
                cv2.inRange(hsv, (20, 60, 40), (35, 255, 255))
        # White tape: threshold from the visible floor only, not walls or lights.
        value = hsv[:, :, 2][self.groundROI][::7]
        if not len(value):
            return np.zeros(frame.shape[:2], np.uint8)
        floor, bright = np.percentile(value, (50, 99))
        cutoff = int(min(250, max(75, floor + max(30, .5 * (bright - floor)))))
        return cv2.inRange(hsv, (0, 0, cutoff), (179, 90, 255))

    def birdseyeMask(self, frame):
        mask = cv2.threshold(self.warp(self.segment(frame)), 127, 255, cv2.THRESH_BINARY)[1]
        return cleanMask(mask, self.valid)



def visionWorker(conn, mode, autoCorrect):
    """Child process: answer one request per camera image until told to stop."""
    vision = Vision(mode, autoCorrect)
    while True:
        request = conn.recv()
        if request is None:
            break
        try:
            conn.send(('ok', vision.process(*request)))
        except Exception as error:
            conn.send(('error', str(error)))


class VisionProcess:
    """Same interface as Vision, but the work is done in a separate process."""

    def __init__(self, mode, autoCorrect):
        import multiprocessing
        context = multiprocessing.get_context('spawn')     # no fork inside a ROS process
        self.conn, child = context.Pipe()
        self.process_ = context.Process(target=visionWorker, args=(child, mode, autoCorrect),
                                        name='birdseye_vision', daemon=True)
        self.process_.start()

    def process(self, frame, hint, laneWidth, wantMask):
        if not self.process_.is_alive():
            raise RuntimeError('vision process stopped')
        self.conn.send((frame, hint, laneWidth, wantMask))
        status, result = self.conn.recv()
        if status != 'ok':
            raise RuntimeError(result)
        return result

    def close(self):
        try:
            self.conn.send(None)
        except (BrokenPipeError, OSError):
            pass
        self.process_.join(1.)
        if self.process_.is_alive():
            self.process_.terminate()


# ---------------------------------------------------------------- ROS node
>>>>>>> Racetrack-Laboratory
class NavigationNode(Node):
    def __init__(self):
        super().__init__('birdseye_navigation')
        cv2.setNumThreads(1)
        self.bridge = CvBridge()
<<<<<<< HEAD
        self.birdseye = Birdseye(resolvePath(CAMERA['calibration_file']))
        self.declare_parameter('segmentation_mode','blue')
        mode = self.get_parameter('segmentation_mode').value
        if mode not in ('blue','neural'):
            raise ValueError('Invalid segmentation mode')
        self.neural = None
        if mode=='neural':
            from .neural_segmentation import NeuralSegmentation
            self.neural = NeuralSegmentation()
        self.lowerBlue = np.array([90,60,40],np.uint8)
        self.upperBlue = np.array([135,255,255],np.uint8)
        w,h = self.birdseye.image_size
        self.valid = self.warp(np.full((h,w),255,np.uint8))==255
        self.detector = FastLane()
        self.memory = RouteMemory()
        self.cornerPlan = None
        self.history = deque(maxlen=80)
        self.pose = np.zeros(3)
        self.travel = 0.
=======
        self.declare_parameter('segmentation_mode', 'blue')
        self.declare_parameter('preview_only', NAVIGATION['preview_only'])
        self.declare_parameter('speed_mode', NAVIGATION['speed_mode'])
        self.mode = self.get_parameter('segmentation_mode').value
        self.profile = SpeedProfile(self.get_parameter('speed_mode').value)
        self.previewOnly = self.get_parameter('preview_only').value
        if self.mode not in ('blue', 'white', 'neural'):
            raise ValueError('Invalid segmentation mode')
        self.autoCorrect = NAVIGATION['auto_camera_correction']
        self.imageSize = tuple(int(a) for a in
                               Birdseye(resolvePath(CAMERA['calibration_file'])).image_size)
        self.vision = None                       # created by startVision (or on first use)
        self.laneWidth = LANE_WIDTH              # inner edge to inner edge, slowly adapted
        self.route = Route(self.profile)
        self.noRoute = Route(self.profile)      # empty: lane detection for display only
        self.seenPath = []                       # lane seen in the last frame (robot frame)
        self.seenTime = -math.inf
        self.lock = threading.Lock()

        # Shared state (guarded by self.lock)
        self.pose = np.zeros(3)
        self.travel = 0.
        self.history = deque(maxlen=100)
>>>>>>> Racetrack-Laboratory
        self.wheel = None
        self.wheelStamp = 0
        self.wheelTime = -math.inf
        self.state = 'STOPPED'
        self.stateTime = -math.inf
<<<<<<< HEAD
        self.lastObserved = None
        self.lastLanePath = None
        self.lastLaneObservation = None
        self.straightStart = None
        self.recoveryBlocked = False
        self.recoveryClearFrames = 0
        self.pending = None
        self.processed = 0
        self.lastCommandTime = -math.inf
        self.lastFrameTime = time.monotonic()
        self.lastHoldTime = -math.inf
        self.processingStart = 0.
        self.lastReason = None
        self.declare_parameter('preview_only',NAVIGATION['preview_only'])
        self.previewOnly = self.get_parameter('preview_only').value
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image,'/camera_image',self.imageCallback,qos)
        self.create_subscription(JointState,'/race/wheel_feedback',self.wheelCallback,10)
        self.create_subscription(String,'/race/serial_status',self.stateCallback,10)
        self.create_subscription(Empty,'/race/odom_reset',self.reset,10)
        self.steeringPub = self.create_publisher(String,'/vision/steering',1)
        self.statusPub = self.create_publisher(String,'/birdseye/motion_preview',1)
        self.create_timer(NAVIGATION['update_interval_s'],self.update)

    def warp(self,image):
        return self.birdseye.transform(image,x_range=(X_MIN,X_MAX),
                                      y_range=(Y_MIN,Y_MAX),scale=SCALE)

    def fresh(self,stamp,limit=FRAME_AGE):
        return stamp>0 and 0<=(self.get_clock().now().nanoseconds-stamp)/1e9<=limit

    def publish(self,cmd,reason,**details):
        actual = dict(cmd,valid=False,mode=0) if self.previewOnly else cmd
        self.steeringPub.publish(String(data=json.dumps(actual,allow_nan=False)))
        self.lastCommandTime = time.monotonic()
        self.statusPub.publish(String(data=json.dumps(dict(cmd,reason=reason,**details),allow_nan=False)))
        if reason!=self.lastReason:
            self.get_logger().info(reason)
            self.lastReason = reason

    def clearRoute(self):
        self.cornerPlan = None
        self.memory.clear()
        self.detector.resetTracking()
        self.lastObserved = None
        self.lastLanePath = None
        self.lastLaneObservation = None
        self.straightStart = None
        self.recoveryBlocked = False
        self.recoveryClearFrames = 0

    def stop(self,reason,stamp=0,mode=0):
        if mode==0:
            self.clearRoute()
        self.publish(dict(valid=False,mode=mode,linear_velocity_mps=0.,
                          angular_velocity_deg_s=0.,source_stamp_ns=stamp),reason,
                     confidence=0.,curve_deg=0.)

    def reset(self,msg=None):
        self.history.clear()
        self.pose[:] = 0.
        self.travel = 0.
        self.wheel = None
        self.wheelStamp = 0
        self.wheelTime = -math.inf
        self.pending = None
        self.stop('Odometry reset')

    def stateCallback(self,msg):
        try:
            data = json.loads(msg.data)
            state = data['state']
            if state not in ('STOPPED','RUNNING','HOLD'):
                return
            if self.state!='STOPPED' and state=='STOPPED':
                self.clearRoute()
            self.state = state
            self.stateTime = time.monotonic()
        except (ValueError,TypeError,KeyError):
            return

    def wheelCallback(self,msg):
        try:
            stamp = stampNS(msg)
            w = np.array([ROBOT['encoder_sign_left']*msg.position[msg.name.index('left_wheel')],
                          ROBOT['encoder_sign_right']*msg.position[msg.name.index('right_wheel')]])
            if not stamp or not np.isfinite(w).all():
                return
            if self.wheel is not None:
                dt = (stamp-self.wheelStamp)/1e9
                dl,dr = (w-self.wheel)*WHEEL_DIAMETER/2
                if dt<=0:
                    return
                if dt>1.0 or max(abs(dl),abs(dr))>.015+.5*dt:
                    self.reset()
                    return
                ds = (dl+dr)/2
                angle = (dr-dl)/WHEEL_BASE
                mid = self.pose[2]+angle/2
                self.pose += [ds*math.cos(mid),ds*math.sin(mid),angle]
                self.travel += (abs(dl)+abs(dr))/2
            self.wheel,self.wheelStamp = w,stamp
            self.wheelTime = time.monotonic()
            self.history.append((stamp/1e9,self.pose.copy(),self.travel))
        except (ValueError,TypeError,IndexError):
            return

    def capturePose(self,stamp):
        if not self.history:
            return None
        t = stamp/1e9
        times = np.array([h[0] for h in self.history])
        # Use the nearest known pose for small camera/serial skew.
        if t<times[0]-.15 or t>times[-1]+.15:
            return None
        i = np.searchsorted(times,t)
        if 0<i<len(times) and times[i]-times[i-1]>.40:
            return None
        poses = np.array([h[1] for h in self.history])
        p = np.array([np.interp(t,times,poses[:,j]) for j in range(3)])
        return p,float(np.interp(t,times,[h[2] for h in self.history]))

    def imageCallback(self,msg):
        if stampNS(msg)>self.processed:
            self.pending = msg
            self.lastFrameTime = time.monotonic()

    def send(self,c,mode,confidence,stamp,path,reason,state):
        if not self.fresh(stamp):
            self.cameraGap()
            return
        cmd = dict(valid=True,mode=mode,source_stamp_ns=stamp,
                   linear_velocity_mps=c['linear_velocity_mps'],
                   angular_velocity_deg_s=c['angular_velocity_deg_s'],
                   frame_age_s=FRAME_AGE,
                   wheel_diameter_m=ROBOT['wheel_diameter_m'],
                   wheel_base_m=ROBOT['wheel_base_m'],
                   encoder_sign_left=ROBOT['encoder_sign_left'],
                   encoder_sign_right=ROBOT['encoder_sign_right'])
        self.publish(cmd,reason,confidence=float(confidence),curve_deg=c['curve_deg'],
                     state=state,probabilities=self.detector.bayes.probabilities.tolist(),
                     target_m=c['target_m'],path_m=path.tolist(),
                     pose=self.pose.tolist(),processing_ms=(time.perf_counter()-self.processingStart)*1000,
                     camera_age_ms=(self.get_clock().now().nanoseconds-stamp)/1e6,dead_area_points=int(np.sum((path[:,0]>=0)&(path[:,0]<X_MIN))))


    def followCorner(self,mask,pose,stamp):
        plan = self.cornerPlan
        if plan.expired(self.travel):
            self.cornerPlan = None
            self.lastObserved = None
            self.memory.clear()
            self.hold('Corner memory expired',stamp)
            return
        clearance = cv2.distanceTransform((mask==0).astype(np.uint8),cv2.DIST_L2,5)
        c = plan.command(self.pose)
        if not plan.clear(mask,self.valid,pose,clearance):
            self.hold('Corner path obstructed',stamp)
            return
        if plan.ready(self.pose):
            hint = localPoints(plan.path,pose)
            z = self.detector.detectLane(mask,self.valid,hint,lambda p: plan.accepts(p,pose))
            if z is not None:
                p,mode,confidence = z
                world = worldPoints(p,pose)
                # Re-anchor to the measured exit, not the old incoming lane.
                along = float(np.dot(world[0]-plan.path[-1],plan.exit))
                # Match on the untraversed outgoing segment, never behind
                # current progress. Check the bridge in the original mask.
                joinS = float(np.clip(plan.arc[-1]+along,
                                      max(plan.arcEnd,plan.progress),plan.arc[-1]))
                join = np.array([np.interp(joinS,plan.arc,plan.path[:,j]) for j in (0,1)])
                bridge = np.linspace(join,world[0],
                                     max(2,math.ceil(np.linalg.norm(world[0]-join)*SCALE)+1))
                if plan.clear(mask,self.valid,pose,clearance,bridge):
                    path = localPoints(world,self.pose)
                    state = self.detector.bayes.update(math.degrees(pathFeatures(p)[1]))
                    prob = float(self.detector.bayes.probabilities[1:].sum())
                    command = control(path,mode,prob)
                    if command is not None and self.fresh(stamp):
                        self.memory.clear()
                        self.memory.store(world,stamp/1e9,self.travel)
                        self.cornerPlan = None
                        self.rememberLane(world)
                        self.send(command,mode,confidence,stamp,path,'Corner completed - lane reacquired',state)
                        return
        if not self.fresh(stamp):
            self.cameraGap()
            return
        if c is None:
            self.hold('Corner endpoint - awaiting outgoing lane',stamp)
            return
        if plan.visible(mask,self.valid,pose,clearance):
            mode = 2
            self.lastObserved = (time.monotonic(),self.travel)
            reason = plan.reason+' - tracking'
        else:
            if self.state=='STOPPED' or now_stale(self.stateTime) or self.lastObserved is None:
                self.hold('Corner awaiting observation',stamp)
                return
            t,d = self.lastObserved
            if time.monotonic()-t>=RECOVERY_TIME or self.travel-d>=RECOVERY_DISTANCE:
                self.hold('Corner recovery limit',stamp)
                return
            mode = 3
            reason = plan.reason+' - odometry'
        state = self.detector.bayes.update(c['curve_deg'] if mode==2 else None)
        self.send(c,mode,.65 if mode==2 else 0.,stamp,localPoints(plan.path,self.pose),reason,state)

    def rememberLane(self,world):
        self.lastObserved = (time.monotonic(),self.travel)
        self.lastLaneObservation = self.lastObserved
        self.lastLanePath = world.copy()
        self.straightStart = None
        self.recoveryBlocked = False
        self.recoveryClearFrames = 0

    def reacquire(self,mask,pose,stamp):
        # Re-anchor only to a measured lane that leads from the current robot.
        clearance = cv2.distanceTransform((mask==0).astype(np.uint8),cv2.DIST_L2,5)
        h,w = mask.shape
        def accept(p,mode=1):
            local = localPoints(worldPoints(p,pose),self.pose)
            if len(local)<5 or not np.isfinite(local).all() or not 0<local[0,0]<=X_MIN+3*STEP:
                return False
            d = local[min(3,len(local)-1)]-local[0]
            norm = np.linalg.norm(d)
            if norm<STEP or d[0]<=0:
                return False
            if abs(math.atan2(d[1],d[0]))>math.radians(NAVIGATION['sharp_bend_deg']):
                return False
            margin = self.detector.laneWidth/2-WHEEL_BASE/2
            if abs(local[0,1]*d[0]-local[0,0]*d[1])/norm>margin:
                return False
            # A single measured boundary may imply a centreline in the near
            # blind area. Verify all observable points; do not require the
            # inferred centreline itself to be visible there.
            origin = localPoints(self.pose[:2][None,:],pose)[0]
            route = np.vstack((origin,p))
            arc = pathArc(route)
            a = np.linspace(0,arc[-1],max(2,math.ceil(arc[-1]*SCALE)+1))
            samples = np.column_stack([np.interp(a,arc,route[:,j]) for j in (0,1)])
            if np.any((samples[:,1]<Y_MIN)|(samples[:,1]>Y_MAX)):
                return False
            samples = samples[samples[:,0]>=X_MIN]
            if not len(samples):
                # Permit only a trace/arc inferred from current tape, close to
                # the visible area and a previously confirmed route.
                obs = self.lastObserved or self.lastLaneObservation
                if (mode!=2 or self.lastLanePath is None or obs is None or
                        time.monotonic()-obs[0]>=RECOVERY_TIME or
                        self.travel-obs[1]>=RECOVERY_DISTANCE or
                        np.max(p[:,0])<X_MIN-2*STEP):
                    return False
                previous = localPoints(self.lastLanePath,self.pose)
                if len(previous)<2:
                    return False
                end = previous[-1]
                tangent = end-previous[-2]
                size = np.linalg.norm(tangent)
                if size<.001:
                    return False
                tangent /= size
                offset = local[0]-end
                return (abs(offset[0]*tangent[1]-offset[1]*tangent[0])<=margin and
                        np.dot(d/norm,tangent)>=math.cos(math.radians(NAVIGATION['sharp_bend_deg'])))
            u,v = toPixel(samples).T
            if np.any((u<0)|(u>=w)|(v<0)|(v>=h)):
                return False
            return bool(np.all(self.valid[v,u] & (clearance[v,u]>=WHEEL_BASE*SCALE/2)))

        # First use the current frame's measured candidates, even when old
        # memory association rejected them. Only fit an arc if none is usable.
        options = [z for z in self.detector.frameCandidates
                   if accept(z[0],z[1]) and control(localPoints(worldPoints(z[0],pose),self.pose),z[1]) is not None]
        if not options and self.lastLanePath is not None and self.fresh(stamp):
            z = self.detector.circle(mask,lambda p: accept(p,2) and
                                     control(localPoints(worldPoints(p,pose),self.pose),2) is not None)
            if z is not None:
                options.append(z)
        if not self.fresh(stamp):
            self.cameraGap()
            return True
        if not options:
            return False
        p,mode,confidence = min(options,key=lambda z:(z[1],abs(z[0][0,1]),-z[2]))
        boundary = self.detector.transverseBoundary(p,mask,self.detector.frameLines)
        if boundary is not None:
            z = self.detector.transverseCorner(p,mask,self.valid,boundary,accept)
            if z is None:
                self.lastObserved = None
                self.hold('Transverse boundary unresolved: '+self.detector.cornerReason,stamp)
                return True
            p,mode,confidence = z
            if not self.fresh(stamp):
                self.cameraGap()
                return True
            try:
                self.cornerPlan = CornerPlan(self.detector.cornerGeometry,pose,self.travel,self.detector.laneWidth)
            except ValueError as error:
                self.lastObserved = None
                self.hold(str(error),stamp)
                return True
            self.lastLanePath = None
            self.lastLaneObservation = None
            self.straightStart = None
            self.recoveryBlocked = False
            self.recoveryClearFrames = 0
            self.lastObserved = (time.monotonic(),self.travel)
            self.followCorner(mask,pose,stamp)
            return True
        world = worldPoints(p,pose)
        path = localPoints(world,self.pose)
        state = self.detector.bayes.update(math.degrees(pathFeatures(p)[1]))
        prob = float(self.detector.bayes.probabilities[1:].sum())
        c = control(path,mode,prob)
        if c is None:
            return False
        self.memory.clear()
        self.memory.store(world,stamp/1e9,self.travel)
        self.rememberLane(world)
        self.send(c,mode,confidence,stamp,path,'Lane reacquired - route refreshed',state)
        return True

    def straightRecovery(self,mask,pose,stamp):
        if self.cornerPlan is not None or self.detector.blocked or self.lastLanePath is None:
            self.hold('No stored route',stamp)
            return
        observation = self.lastObserved or self.lastLaneObservation
        if observation is None:
            self.hold('No previous lane',stamp)
            return
        remaining = RECOVERY_DISTANCE-(self.travel-observation[1])
        if remaining<=.003 or time.monotonic()-observation[0]>=RECOVERY_TIME:
            self.hold('Straight recovery limit',stamp)
            return
        if self.straightStart is None:
            p = localPoints(self.lastLanePath,self.pose)
            d = p[-1]-p[max(0,len(p)-3)]
            norm = np.linalg.norm(d)
            margin = self.detector.laneWidth/2-WHEEL_BASE/2
            if (norm<STEP or d[0]<=0 or
                    abs(math.atan2(d[1],d[0]))>math.radians(NAVIGATION['sharp_heading_deg']) or
                    p[-1,0]<-STRAIGHT_CLEARANCE_DISTANCE or
                    np.min(np.linalg.norm(p,axis=1))>X_MIN+2*STEP or
                    abs(p[-1,1]*d[0]-p[-1,0]*d[1])/norm>margin):
                self.hold('No forward route for straight recovery',stamp)
                return
            self.straightStart = self.travel,self.pose[2]
        _,heading = self.straightStart
        if abs(wrapAngle(self.pose[2]-heading))>math.radians(NAVIGATION['sharp_heading_deg']):
            self.hold('Straight recovery heading changed',stamp)
            return
        # Check only the nearest observable strip, not a long rectangle
        # reaching across the next bend. 5 cm is a rolling check, not a
        # travel allowance. The blind region remains unobservable.
        reserve = WHEEL_BASE/2+TAPE_WIDTH
        start = X_MIN+STEP/2
        length = start+min(remaining,STRAIGHT_CLEARANCE_DISTANCE)
        xs = np.linspace(start,length,max(2,math.ceil((length-start)*SCALE)+1))
        ys = np.linspace(-reserve,reserve,max(3,math.ceil(2*reserve*SCALE)+1))
        xx,yy = np.meshgrid(xs,ys)
        ground = localPoints(worldPoints(np.column_stack((xx.ravel(),yy.ravel())),self.pose),pose)
        u,v = toPixel(ground).T
        h,w = mask.shape
        if (np.any((u<0)|(u>=w)|(v<0)|(v>=h)) or
                not np.all(self.valid[v,u])):
            self.recoveryBlocked = True
            self.recoveryClearFrames = 0
            self.hold('Straight recovery corridor not visible',stamp)
            return
        # Ignore tiny isolated components but preserve connected tape, even
        # when its segmentation is thin. Stop immediately for real tape.
        _,labels,stats,_ = cv2.connectedComponentsWithStats(mask,connectivity=8)
        minimumArea = max(3,round((TAPE_WIDTH*SCALE/2)**2))
        tape = stats[:,cv2.CC_STAT_AREA]>=minimumArea
        tape[0] = False
        if np.any(tape[labels[v,u]]):
            self.recoveryBlocked = True
            self.recoveryClearFrames = 0
            self.hold('Straight recovery blocked by tape',stamp)
            return
        # Require consecutive clear camera frames after a real block. A
        # one-frame segmentation dropout must not restart the robot.
        if self.recoveryBlocked:
            self.recoveryClearFrames += 1
            if self.recoveryClearFrames<RECOVERY_CLEAR_FRAMES:
                self.hold('Straight recovery waiting for clear corridor',stamp)
                return
            self.recoveryBlocked = False
            self.recoveryClearFrames = 0
        speed = min(NAVIGATION['memory_speed_mps'],remaining/FRAME_AGE)
        c = dict(linear_velocity_mps=float(speed),angular_velocity_deg_s=0.,
                 curve_deg=0.,target_m=[float(remaining),0.])
        path = np.array([[0.,0.],[remaining,0.]])
        self.detector.bayes.update(None)
        self.send(c,3,0.,stamp,path,'Straight recovery','UNKNOWN')

    def recover(self,stamp,mask,pose):
        if self.state=='STOPPED' or now_stale(self.stateTime):
            self.stop('Lane unavailable',stamp,4)
            return
        if self.detector.blocked:
            self.hold('Transverse boundary unresolved: '+self.detector.cornerReason,stamp)
            return
        observation = self.lastObserved or self.lastLaneObservation
        allowed = False
        if observation is not None:
            t,d = observation
            allowed = time.monotonic()-t<RECOVERY_TIME and self.travel-d<RECOVERY_DISTANCE
        # Measured lane evidence takes priority over stale memory. Normal
        # tracking and committed CornerPlan still run before this function.
        if self.reacquire(mask,pose,stamp):
            return
        if not allowed:
            self.hold('Recovery limit' if observation is not None else 'Lane unavailable',stamp)
            return
        path = localPoints(self.memory.points,self.pose)
        if self.lastObserved is not None and self.straightStart is None:
            c = control(path,3)
            if c is not None:
                self.detector.bayes.update(None)
                self.send(c,3,0.,stamp,path,'Track memory','UNKNOWN')
                return
        self.straightRecovery(mask,pose,stamp)

    def hold(self,reason,stamp=0):
        # A normal perception gap is HOLD, never a repeated hard disarm.
        if time.monotonic()-self.lastHoldTime>=.10 or reason!=self.lastReason:
            self.stop(reason,stamp,4)
            self.lastHoldTime = time.monotonic()

    def cameraGap(self):
        now = time.monotonic()
        if now-self.lastFrameTime>CAMERA_LOSS:
            if self.lastReason!='Stale camera':
                self.stop('Stale camera')
        elif now-self.lastCommandTime>=COMMAND_GAP:
            self.hold('Waiting for next camera frame')

    def update(self):
        now = time.monotonic()
        if now-self.wheelTime>FEEDBACK_TIMEOUT:
            self.hold('Waiting for encoder feedback')
            return
        msg = self.pending
        if msg is None:
            self.cameraGap()
            return
        stamp = stampNS(msg)
        if not self.fresh(stamp):
            self.pending = None
            self.cameraGap()
            return
        capture = self.capturePose(stamp)
        if capture is None:
            # Keep driving geometry independent of exact clock alignment;
            # do not store a path against a pose of unknown acquisition time.
            if self.fresh(stamp,.20):
                self.cameraGap()
                return
            self.pending = None
            self.processed = stamp
            self.hold('Waiting for camera pose',stamp)
            return
        self.pending = None
        self.processed = stamp
        pose,travel = capture
        self.processingStart = time.perf_counter()
        try:
            frame = self.bridge.imgmsg_to_cv2(msg,'bgr8')
            if self.neural is None:
                hsv = cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)
                blue = cv2.inRange(hsv,self.lowerBlue,self.upperBlue)
                yellow = cv2.inRange(hsv,np.array([20,60,40],np.uint8),np.array([35,255,255],np.uint8))
                mask = cv2.bitwise_or(blue,yellow)
            else:
                mask = self.neural.segment(frame)
            mask = cv2.threshold(self.warp(mask),127,255,cv2.THRESH_BINARY)[1]
            mask[~self.valid] = 0
            if self.cornerPlan is not None:
                self.followCorner(mask,pose,stamp)
                return
            self.memory.prune(stamp/1e9,travel)
            hint = localPoints(self.memory.points,pose) if len(self.memory.points)>1 else None
            z = self.detector.detect(mask,self.valid,hint,
                   lambda p: self.memory.joinIndex(worldPoints(p,pose)) is not None)
            if z is None and hint is not None and self.state=='STOPPED':
                # A new measured lane can re-anchor a drifted route.
                fresh = self.detector.detect(mask,self.valid,None,lambda p: True)
                if fresh is not None and fresh[1]==1:
                    p = fresh[0]
                    if abs(p[0,1])<.15:
                        self.memory.clear()
                        z = fresh
            if not self.fresh(stamp):
                self.cameraGap()
                return
            if z is not None:
                p,mode,confidence = z
                if self.detector.cornerDetected:
                    try:
                        self.cornerPlan = CornerPlan(self.detector.cornerGeometry,pose,travel,self.detector.laneWidth)
                    except ValueError as error:
                        self.lastObserved = None
                        self.hold(str(error),stamp)
                        return
                    self.lastLanePath = None
                    self.lastLaneObservation = None
                    self.straightStart = None
                    self.recoveryBlocked = False
                    self.recoveryClearFrames = 0
                    self.lastObserved = (time.monotonic(),self.travel)
                    self.followCorner(mask,pose,stamp)
                    return
                world = worldPoints(p,pose)
                if self.memory.store(world,stamp/1e9,travel):
                    path = localPoints(self.memory.points,self.pose)
                    state = self.detector.bayes.update(math.degrees(pathFeatures(p)[1]))
                    prob = float(self.detector.bayes.probabilities[1:].sum())
                    c = control(path,mode,prob)
                    if c is not None:
                        self.rememberLane(world)
                        reason = 'Both boundaries' if mode==1 else 'Single boundary'
                        self.send(c,mode,confidence,stamp,path,reason,state)
                        return
            if self.detector.blocked:
                self.lastObserved = None
                self.hold('Transverse boundary unresolved: '+self.detector.cornerReason,stamp)
                return
            self.recover(stamp,mask,pose)
        except Exception as error:
            self.stop('Processing error')
            self.get_logger().error(str(error))
=======
        self.pending = None
        self.processed = 0
        self.frameStamp = 0
        self.frameTime = -math.inf
        self.imageTime = -math.inf               # last image received (processed or not)
        self.arrivals = deque(maxlen=100)        # (arrival time, image delay)
        self.processing = deque(maxlen=50)       # seconds per processed frame
        self.lastReport = time.monotonic()

        # Command smoothing (control thread only)
        self.v = 0.
        self.omega = 0.
        self.lastReason = None
        self.lastPreview = -math.inf

        # Sensor and control callbacks are short and share one executor thread.
        # The image work runs in its own thread (startVision), woken per image.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, '/camera_image', self.imageCallback, qos)
        self.create_subscription(JointState, '/race/wheel_feedback', self.wheelCallback, 10)
        self.create_subscription(String, '/race/serial_status', self.stateCallback, 10)
        self.create_subscription(Empty, '/race/odom_reset', self.reset, 10)
        self.imageReady = threading.Event()
        self.visionRunning = False
        self.steeringPub = self.create_publisher(String, '/vision/steering', 1)
        self.previewPub = self.create_publisher(String, '/birdseye/motion_preview', 1)
        self.maskPub = self.create_publisher(Image, '/birdseye/nav_mask', 1)
        self.lastMask = -math.inf
        self.create_timer(CONTROL_PERIOD, self.control)
        self.get_logger().info(f'Navigation started, segmentation={self.mode}, speed={self.profile.name}')

    # ---- helpers
    def now(self):
        return self.get_clock().now().nanoseconds

    def fresh(self, stamp):
        return stamp > 0 and 0 <= (self.now() - stamp) / 1e9 <= FRAME_AGE

    # ---- sensor callbacks
    def imageCallback(self, msg):
        stamp = stampNS(msg)
        if not stamp:
            self.get_logger().error('Camera images have no time stamp (header.stamp is 0)',
                                    throttle_duration_sec=5.)
            return
        with self.lock:
            self.imageTime = time.monotonic()
            self.arrivals.append((self.imageTime, (self.now() - stamp) / 1e9))
            if stamp > max(self.processed, stampNS(self.pending) if self.pending else 0):
                self.pending = msg
                self.imageReady.set()

    def stateCallback(self, msg):
        try:
            state = json.loads(msg.data)['state']
        except (ValueError, TypeError, KeyError):
            return
        if state not in ('STOPPED', 'RUNNING', 'HOLD'):
            return
        with self.lock:
            if state == 'STOPPED' and self.state != 'STOPPED':
                self.route.clear()
            self.state = state
            self.stateTime = time.monotonic()

    def wheelCallback(self, msg):
        try:
            stamp = stampNS(msg)
            w = np.array([ROBOT['encoder_sign_left'] * msg.position[msg.name.index('left_wheel')],
                          ROBOT['encoder_sign_right'] * msg.position[msg.name.index('right_wheel')]])
        except (ValueError, IndexError, TypeError):
            return
        if not stamp or not np.isfinite(w).all():
            return
        with self.lock:
            if self.wheel is not None:
                dt = (stamp - self.wheelStamp) / 1e9
                if dt <= 0:
                    return
                dl, dr = (w - self.wheel) * WHEEL_DIAMETER / 2
                if dt > 1. or max(abs(dl), abs(dr)) > .015 + .5 * dt:
                    self.resetLocked()
                    self.wheel, self.wheelStamp = w, stamp
                    return
                angle = (dr - dl) / WHEEL_BASE
                mid = self.pose[2] + angle / 2
                ds = (dl + dr) / 2
                self.pose += [ds * math.cos(mid), ds * math.sin(mid), angle]
                self.travel += (abs(dl) + abs(dr)) / 2
            self.wheel, self.wheelStamp = w, stamp
            self.wheelTime = time.monotonic()
            self.history.append((stamp / 1e9, self.pose.copy(), self.travel))

    def resetLocked(self):
        self.pose[:] = 0.
        self.travel = 0.
        self.history.clear()
        self.wheel = None
        self.route.clear()

    def reset(self, msg=None):
        with self.lock:
            self.resetLocked()

    def capturePose(self, stamp):
        """Odometry pose at the camera time stamp (call with the lock held)."""
        if len(self.history) < 2:
            return None
        t = stamp / 1e9
        times = np.array([h[0] for h in self.history])
        if t < times[0] - .15 or t > times[-1] + .15:
            return None
        poses = np.array([h[1] for h in self.history])
        return np.array([np.interp(t, times, poses[:, j]) for j in range(3)])

    # ---- vision thread
    def startVision(self, separateProcess=True):
        self.vision = VisionProcess(self.mode, self.autoCorrect) if separateProcess else \
            Vision(self.mode, self.autoCorrect)
        self.visionRunning = True
        self.visionThread = threading.Thread(target=self.visionLoop, name='vision', daemon=True)
        self.visionThread.start()

    def visionLoop(self):
        """Process the newest image as soon as it arrives; older ones are skipped."""
        while self.visionRunning:
            if not self.imageReady.wait(.1):
                continue
            self.imageReady.clear()
            try:
                self.processFrame()
            except Exception as error:      # never let the perception thread die
                self.get_logger().error(f'Vision: {error}', throttle_duration_sec=2.)

    def processFrame(self):
        with self.lock:
            msg = self.pending
            self.pending = None
        if msg is None:
            return
        stamp = stampNS(msg)
        started = time.monotonic()
        with self.lock:
            self.processed = stamp
            # Without odometry (or with an old frame) the lane is still detected and
            # shown, but it cannot be stored as a route to drive.
            pose = self.capturePose(stamp) if self.fresh(stamp) else None
            travel = self.travel
            hint = None if self.route.path is None or pose is None else \
                localPoints(self.route.path, pose)
        if (msg.width, msg.height) != self.imageSize:
            self.get_logger().error(
                f'Camera image is {msg.width}x{msg.height}, calibration is '
                f'{self.imageSize[0]}x{self.imageSize[1]}', throttle_duration_sec=5.)
            return
        if self.vision is None:                  # tests: same work in this process
            self.vision = Vision(self.mode, self.autoCorrect)
        try:
            mask, candidates, warning = self.vision.process(
                self.bridge.imgmsg_to_cv2(msg, 'bgr8'), hint, self.laneWidth, self.wantMask())
            if mask is not None:
                self.publishMask(mask, msg.header)
            if warning:
                self.get_logger().warning(warning)
        except Exception as error:   # keep driving from memory on a bad frame
            self.get_logger().error(f'Perception: {error}', throttle_duration_sec=2.)
            candidates = []
        seen = selectCandidate(candidates, self.noRoute, np.zeros(3), self.laneWidth)
        with self.lock:
            self.frameStamp, self.frameTime = stamp, time.monotonic()
            self.seenPath = [] if seen is None else seen[1][::2].round(4).tolist()
            self.seenTime = time.monotonic()
            if pose is not None:
                best = selectCandidate(candidates, self.route, pose, self.laneWidth)
                if best is None:
                    self.route.seenLast = False
                else:
                    _, world, c = best
                    self.route.update(world, c['gap'], travel, c['mode'], c['confidence'], c['deadEnd'])
                    self.route.laneWidth = self.laneWidth
                    if c['mode'] == 1 and np.isfinite(c['width']):
                        self.laneWidth = float(np.clip(.95 * self.laneWidth + .05 * c['width'],
                                                       LANE_WIDTH_MIN, LANE_WIDTH_MAX))
        self.processing.append(time.monotonic() - started)
        self.reportTiming()

    def reportTiming(self):
        """Every 5 s: warn with measured numbers if camera or processing is too slow."""
        now = time.monotonic()
        if now - self.lastReport < 5.:
            return
        self.lastReport = now
        with self.lock:
            recent = [a for a in self.arrivals if now - a[0] <= 5.]
            work = list(self.processing)
        if len(recent) < 2 or not work:
            return
        fps = (len(recent) - 1) / max(recent[-1][0] - recent[0][0], 1e-3)
        delay = float(np.median([a[1] for a in recent]))
        busy, worst = float(np.median(work)), float(np.max(work))
        problems = []
        if fps < 5:
            problems.append('camera sends too few images')
        if delay > FRAME_AGE / 2 or delay < -.05:
            problems.append('image time stamps are late or from another clock')
        if busy > FRAME_AGE / 3:
            problems.append('frame processing too slow (close rqt / other programs)')
        if problems:
            self.get_logger().warning(
                f'Camera {fps:.1f} fps, image delay {delay * 1000:.0f} ms, processing '
                f'{busy * 1000:.0f} ms (max {worst * 1000:.0f} ms): ' + '; '.join(problems))

    def wantMask(self):
        """Send the mask to birdseye_debug_view at 5 Hz, only while someone watches."""
        return self.maskPub.get_subscription_count() > 0 and time.monotonic() - self.lastMask >= .2

    def publishMask(self, mask, header):
        """The mask the lane was found in, for birdseye_debug_view."""
        self.lastMask = time.monotonic()
        image = self.bridge.cv2_to_imgmsg(mask, 'mono8')
        image.header = header
        self.maskPub.publish(image)

    # ---- control
    def control(self):
        try:
            self.controlStep()
        except Exception as error:    # never leave the motors on an old command
            self.get_logger().error(f'Control: {error}', throttle_duration_sec=2.)
            self.stop('Control error')

    def controlStep(self):
        now = time.monotonic()
        with self.lock:
            pose, travel = self.pose.copy(), self.travel
            wheelAge = now - self.wheelTime
            state, stateAge = self.state, now - self.stateTime
            frameStamp, imageAge = self.frameStamp, now - self.imageTime
            self.route.prune(travel)
            result = self.route.command(pose, travel, self.v)
            path = self.route.localPath(pose)
            mode = 1 if self.route.fresh(travel) and self.route.mode == 1 else \
                2 if self.route.fresh(travel) else 3
            confidence = self.route.confidence

        if wheelAge > FEEDBACK_TIMEOUT:
            return self.stop('Waiting for encoder feedback')
        if imageAge > CAMERA_LOSS:
            return self.stop('Camera lost', 0)
        if stateAge > FEEDBACK_TIMEOUT * 3:
            return self.stop('Waiting for serial status')
        if not self.fresh(frameStamp):
            return self.stop('Waiting for camera frame')
        if isinstance(result, str):
            return self.stop(result)
        if state == 'STOPPED' and mode == 3:
            return self.stop('Waiting for a measured lane')

        target, k = result[2], result[1]
        dt = CONTROL_PERIOD
        vGoal = result[0]
        if state != 'RUNNING':          # start (or resume after HOLD) from a crawl
            self.v = self.omega = 0.
        self.v += float(np.clip(vGoal - self.v, -3 * self.profile.brake * dt, self.profile.accel * dt))
        self.v = max(self.v, .03)
        self.omega += float(np.clip(self.v * k - self.omega, -OMEGA_ACCEL * dt, OMEGA_ACCEL * dt))
        limit = MAX_CURVATURE * self.v
        self.omega = float(np.clip(self.omega, -limit, limit))
        reason = ('Lane tracking - both tapes' if mode == 1 else
                  'Lane tracking - one tape' if mode == 2 else 'Following stored route')
        self.send(dict(valid=True, mode=mode, source_stamp_ns=int(frameStamp),
                       linear_velocity_mps=float(self.v),
                       angular_velocity_deg_s=math.degrees(self.omega)),
                  reason, confidence=confidence, path=path, target=target)

    def stop(self, reason, mode=4):
        """Hold the robot; the debug view still shows the lane seen by the camera."""
        self.v = self.omega = 0.
        with self.lock:
            seen = self.seenPath if time.monotonic() - self.seenTime < .5 else []
        self.send(dict(valid=False, mode=mode, source_stamp_ns=0,
                       linear_velocity_mps=0., angular_velocity_deg_s=0.), reason, path=seen)

    def send(self, cmd, reason, confidence=0., path=(), target=None):
        cmd.update(frame_age_s=FRAME_AGE, wheel_diameter_m=WHEEL_DIAMETER,
                   wheel_base_m=WHEEL_BASE, encoder_sign_left=ROBOT['encoder_sign_left'],
                   encoder_sign_right=ROBOT['encoder_sign_right'])
        actual = dict(cmd, valid=False, mode=0) if self.previewOnly else cmd
        self.steeringPub.publish(String(data=json.dumps(actual, allow_nan=False)))
        if reason != self.lastReason:
            self.get_logger().info(reason)
            self.lastReason = reason
        now = time.monotonic()
        if now - self.lastPreview >= .1 and self.previewPub.get_subscription_count() > 0:
            self.lastPreview = now
            self.previewPub.publish(String(data=json.dumps(dict(
                cmd, reason=reason, state=self.state, confidence=float(confidence),
                path_m=list(path), target_m=target), allow_nan=False)))

>>>>>>> Racetrack-Laboratory

def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
<<<<<<< HEAD
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop('Shutdown')
=======
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    node.startVision()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.visionRunning = False
        if isinstance(node.vision, VisionProcess):
            node.vision.close()
        if rclpy.ok():
            node.stop('Shutdown', 0)
>>>>>>> Racetrack-Laboratory
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

<<<<<<< HEAD
if __name__=='__main__':
=======
if __name__ == '__main__':
>>>>>>> Racetrack-Laboratory
    main()
