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

class NavigationNode(Node):
    def __init__(self):
        super().__init__('birdseye_navigation')
        cv2.setNumThreads(1)
        self.bridge = CvBridge()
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
        self.wheel = None
        self.wheelStamp = 0
        self.wheelTime = -math.inf
        self.state = 'STOPPED'
        self.stateTime = -math.inf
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

def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop('Shutdown')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__=='__main__':
    main()
