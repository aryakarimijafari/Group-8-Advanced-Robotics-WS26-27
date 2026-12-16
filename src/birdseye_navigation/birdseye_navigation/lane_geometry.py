<<<<<<< HEAD
import math
import time
import cv2
import numpy as np

from .configuration import ROBOT, CAMERA, BIRDSEYE, TRACK, NAVIGATION
=======
"""Shared constants and frame conversions.

Robot frame: x forward, y left, metres, origin at the wheel axle.
Bird's-eye image: column u = (Y_MAX - y) * SCALE, row v = (X_MAX - x) * SCALE.
"""
import math

import numpy as np

from .configuration import BIRDSEYE, NAVIGATION, ROBOT, TRACK
>>>>>>> Racetrack-Laboratory

X_MIN, X_MAX = BIRDSEYE['x_min_m'], BIRDSEYE['x_max_m']
Y_MIN, Y_MAX = BIRDSEYE['y_min_m'], BIRDSEYE['y_max_m']
SCALE = BIRDSEYE['pixels_per_metre']
LANE_WIDTH = TRACK['lane_width_m']
LANE_WIDTH_MIN = TRACK['lane_width_min_m']
LANE_WIDTH_MAX = TRACK['lane_width_max_m']
TAPE_WIDTH = TRACK['tape_width_m']
WHEEL_DIAMETER = ROBOT['wheel_diameter_m']
WHEEL_BASE = ROBOT['wheel_base_m']
<<<<<<< HEAD
MAX_AGE = CAMERA['max_age_s']
=======
>>>>>>> Racetrack-Laboratory
STEP = NAVIGATION['path_step_m']


def toPixel(points):
<<<<<<< HEAD
    p = np.asarray(points, dtype=float)
    return np.stack(((Y_MAX-p[..., 1])*SCALE,
                     (X_MAX-p[..., 0])*SCALE), axis=-1).round().astype(np.int32)


def toGround(points):
    p = np.asarray(points, dtype=float)
    return np.stack((X_MAX-p[..., 1]/SCALE,
                     Y_MAX-p[..., 0]/SCALE), axis=-1)


def pathArc(path):
    return np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]


def pathLength(path):
    return float(pathArc(path)[-1]) if len(path) else 0.


def pathFeatures(path):
    arc = pathArc(path)
    if arc[-1] < 0.05:
        return 0., 0., 0.
    s = np.linspace(0, arc[-1], 8)
    p = np.column_stack([np.interp(s, arc, path[:, i]) for i in range(2)])
    d = np.diff(p, axis=0)
    a = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    bend = float(a[-1]-a[0])
    return float(a[0]), bend, bend/arc[-1]


=======
    """Robot frame (metres) -> bird's-eye pixel (u, v)."""
    p = np.asarray(points, dtype=float)
    return np.stack(((Y_MAX - p[..., 1]) * SCALE,
                     (X_MAX - p[..., 0]) * SCALE), axis=-1).round().astype(np.int32)


def toGround(points):
    """Bird's-eye pixel (u, v) -> robot frame (metres)."""
    p = np.asarray(points, dtype=float)
    return np.stack((X_MAX - p[..., 1] / SCALE,
                     Y_MAX - p[..., 0] / SCALE), axis=-1)


def pathArc(path):
    """Cumulative arc length along a polyline."""
    return np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]


>>>>>>> Racetrack-Laboratory
def wrapAngle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def worldPoints(points, pose):
<<<<<<< HEAD
=======
    """Robot frame at pose (x, y, yaw) -> world (odometry) frame."""
>>>>>>> Racetrack-Laboratory
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.asarray(points) @ np.array([[c, s], [-s, c]]) + pose[:2]


def localPoints(points, pose):
<<<<<<< HEAD
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (np.asarray(points)-pose[:2]) @ np.array([[c, -s], [s, c]])


class BayesianFilter:
    states = ('STRAIGHT', 'LEFT_CURVE', 'RIGHT_CURVE')
    def __init__(self):
        self.reset()
    def reset(self):
        self.probabilities = np.full(3, 1/3)
        self.last = None
    def update(self, bend):
        now = time.monotonic()
        dt = .1 if self.last is None else max(.001, now-self.last)
        self.last = now
        r = math.exp(-dt/.20)
        prior = r*self.probabilities+(1-r)/3
        if bend is None:
            self.probabilities = prior
            return 'UNKNOWN'
        means = np.array([0., 25., -25.])
        sigma = np.array([5., 22., 22.])
        ll = -.5*((np.clip(bend,-90,90)-means)/sigma)**2-np.log(sigma)
        p = prior*np.exp(ll-ll.max())
        self.probabilities = p/p.sum()
        return self.states[int(np.argmax(p))]


class LaneDetector:
    def __init__(self):
        self.contrast = 12
        self.saturation = 90
        self.threshold = None
        self.kernel = np.ones((3, 3), np.uint8)
        self.distances = np.arange(0.004, 0.216, 0.004)
        self.changes = np.radians([0, -15, 15, -30, 30, -45, 45])
        self.bayes = BayesianFilter()
        self.laneWidth = LANE_WIDTH

    def resetTracking(self):
        self.bayes.reset()

    def segment(self, frame, valid):
        gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (3, 3), 0)
        sat = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)[:, :, 1]
        t, _ = cv2.threshold(gray[valid].reshape(-1, 1), 0, 255,
                             cv2.THRESH_BINARY + cv2.THRESH_OTSU)
        t = float(np.clip(t, 100, 240))
        self.threshold = t if self.threshold is None else 0.8*self.threshold + 0.2*t
        local = cv2.GaussianBlur(gray, (21, 21), 0)
        contrast = gray.astype(np.int16)-local.astype(np.int16)
        mask = (((gray > self.threshold) | (contrast > self.contrast))
                & (gray >= 100) & (sat <= self.saturation) & valid).astype(np.uint8)*255
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        _, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        keep = (stats[:, cv2.CC_STAT_AREA] >= 15).astype(np.uint8)*255
        keep[0] = 0
        mask = keep[labels]
        mask[~valid] = 0
        return mask

    def sections(self, points, angles, mask, valid, side=None):
        points = np.asarray(points).reshape(-1, 2)
        normal = np.column_stack((-np.sin(angles), np.cos(angles)))
        rays = points[:, None, None, :] + normal[:, None, None, :] * np.array([1., -1.])[None, :, None, None] * self.distances[None, None, :, None]
        h, w = mask.shape
        u, v = np.moveaxis(toPixel(rays), -1, 0)
        inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        u, v = np.clip(u, 0, w-1), np.clip(v, 0, h-1)
        visible = np.logical_and.accumulate(inside & valid[v, u], axis=2)
        hits = visible & (mask[v, u] != 0)
        edges = hits[:, :, :-1] & hits[:, :, 1:]
        found = edges.any(axis=2)
        dl, dr = self.distances[edges.argmax(axis=2)].T
        pair = found.all(axis=1) & (dl+dr >= LANE_WIDTH_MIN-.012) & (dl+dr <= LANE_WIDTH_MAX+.012)
        if side is None:
            good = pair.copy()
        else:
            k = 0 if side == 'left' else 1
            observed = dl if k == 0 else dr
            good = found[:, k] & (~found.all(axis=1) | pair)
            good &= abs(observed-self.laneWidth/2) <= 0.06
            if k == 0:
                dr = np.where(pair, dr, self.laneWidth-dl)
            else:
                dl = np.where(pair, dl, self.laneWidth-dr)
        shift = (dl-dr)/2
        good &= abs(shift) <= 0.055
        left = points+dl[:, None]*normal
        right = points-dr[:, None]*normal
        center = (left+right)/2
        for p in (points, center):
            u, v = toPixel(p).T
            inside = (u >= 0) & (u < w) & (v >= 0) & (v < h)
            u, v = np.clip(u, 0, w-1), np.clip(v, 0, h-1)
            good &= inside & valid[v, u] & (mask[v, u] == 0)
        cost = abs(dl+dr-self.laneWidth)/self.laneWidth + 1.5*abs(shift)/self.laneWidth
        return center, left, right, dl+dr, good, cost, pair

    def seeds(self, mask, valid, side=None):
        # Candidate hypotheses are kept separate; navigation identifies the
        # corridor/side using odometry, rather than a stale local pixel path.
        h,w = mask.shape
        angles = np.radians([0,-20,20,-40,40,-60,60,-80,80])
        normal = np.column_stack((-np.sin(angles),np.cos(angles)))
        options = []
        for row in range(h-2,max(0,h-112),-8):
            white = np.count_nonzero(mask[row-1:row+2],axis=0)>=2
            d = np.diff(np.r_[False,white,False].astype(np.int8))
            strips = [(a,b) for a,b in zip(np.flatnonzero(d==1),np.flatnonzero(d==-1)-1)
                      if 3<=b-a+1<=70]
            if side is None:
                base = [toGround([(b+c)/2,row]) for (_,b),(c,_) in zip(strips[:-1],strips[1:])
                        if .65*self.laneWidth <= (c-b)/SCALE <= 3*self.laneWidth]
                if not base: continue
                p = np.repeat(base,len(angles),axis=0)
            else:
                base = [toGround([b if side=='left' else a,row]) for a,b in strips]
                if not base: continue
                sign = -1 if side=='left' else 1
                p = (np.asarray(base)[:,None,:]+sign*self.laneWidth/2*normal[None,:,:]).reshape(-1,2)
            a = np.tile(angles,len(base))
            c,l,r,width,good,cost,pair = self.sections(p,a,mask,valid,side)
            good &= abs(c[:,1]) <= .24
            if side is not None: good &= ~pair
            cost += .25*abs(c[:,1])/self.laneWidth+.12*abs(a)
            for i in np.argsort(cost):
                if not good[i]: continue
                if any(np.linalg.norm(c[i]-q[1][0])<.045 and abs(wrapAngle(a[i]-q[1][4]))<.60 for q in options):
                    continue
                options.append((float(cost[i]),(c[i],l[i],r[i],width[i],a[i])))
                if len(options)>=3: break
            if options:
                # Prefer the nearest valid section, but scan one more row
                # to avoid a single pixel row determining the whole path.
                break
        return [v for _,v in sorted(options,key=lambda q:q[0])]

    def transverseLines(self,mask):
        # Hough operates on the same small ground-plane mask as the tracer.
        lines = cv2.HoughLinesP(mask,1,np.pi/180,
                               threshold=max(8,round(self.laneWidth*SCALE/3)),
                               minLineLength=max(8,round(self.laneWidth*SCALE/2)),
                               maxLineGap=max(1,round(TAPE_WIDTH*SCALE)))
        out = []
        if lines is not None:
            for line in lines.reshape(-1,4):
                a,b = toGround(line.reshape(2,2))
                d = b-a
                if abs(d[0])<=math.tan(math.radians(15))*abs(d[1]):
                    out.append((a,b))
        return out

    def transverseBoundary(self,p,mask,lines):
        # Test the incoming corridor, not an unrelated line beside it.
        if len(p)<5 or not lines:
            return None
        direction = p[-1]-p[max(0,len(p)-5)]
        norm = np.linalg.norm(direction)
        if norm<STEP or direction[0]<=0:
            return None
        direction /= norm
        if abs(direction[1])>=abs(direction[0]):
            return None
        candidates = []
        for a,b in lines:
            tangent = (b-a)/np.linalg.norm(b-a)
            if abs(np.dot(direction,tangent))>math.sin(math.radians(20)):
                continue
            normal = np.array([tangent[1],-tangent[0]])
            if np.dot(normal,direction)<0:
                normal = -normal
            # Intersection with the extrapolated incoming centreline.
            distance = np.dot(a-p[-1],normal)/np.dot(direction,normal)
            if distance>NAVIGATION['sharp_lookahead_m']:
                continue
            hit = p[-1]+distance*direction
            if np.dot(hit-p[0],direction)<=0:
                continue
            if distance<-TAPE_WIDTH and np.min(np.linalg.norm(p-hit,axis=1))>2*TAPE_WIDTH:
                continue
            along = np.dot(hit-a,tangent)
            if along<-TAPE_WIDTH or along>np.linalg.norm(b-a)+TAPE_WIDTH:
                continue
            u,v = toPixel(hit)
            r = max(1,round(TAPE_WIDTH*SCALE))
            h,w = mask.shape
            if not (0<=u<w and 0<=v<h and np.any(mask[max(0,v-r):v+r+1,max(0,u-r):u+r+1])):
                continue
            candidates.append((np.dot(hit,normal),hit,normal,direction))
        if not candidates:
            return None
        _,hit,normal,direction = min(candidates,key=lambda z:z[0])
        return hit,normal,direction

    def transverseCorner(self,p,mask,valid,boundary,accept,hint=None):
        self.cornerReason = 'No verified continuation'
        self.cornerGeometry = None
        hit,normal,incoming = boundary
        tangent = np.array([-normal[1],normal[0]])
        offset = self.laneWidth/2+TAPE_WIDTH/2
        corner = hit-offset/np.dot(incoming,normal)*incoming
        if corner[0]<=0:
            self.cornerReason = 'Corner is behind axle'
            return None
        h,w = mask.shape
        clearance = cv2.distanceTransform((mask==0).astype(np.uint8),cv2.DIST_L2,5)

        def scan(sign):
            last = 0.
            for d in np.arange(STEP/2,Y_MAX-Y_MIN,STEP/2):
                u,v = toPixel(hit+sign*d*tangent)
                if not (0<=u<w and 0<=v<h and valid[v,u]):
                    return last,False
                if clearance[v,u]<=TAPE_WIDTH*SCALE:
                    last = d
                elif d-last>2*TAPE_WIDTH:
                    return last,True
            return last,False

        left,leftEnd = scan(1)
        right,rightEnd = scan(-1)
        self.cornerReason = f'Horizontal extent L={left:.3f}, R={right:.3f}, Ends={leftEnd}/{rightEnd}'
        # When both ends are clipped, the outer incoming edge can still
        # establish the direction: the outside edge reaches the end tape.
        leftNormal = np.array([-incoming[1],incoming[0]])
        distances = np.arange(2*TAPE_WIDTH,offset+STEP/2,STEP/2)
        offsets = np.linspace((LANE_WIDTH_MIN+TAPE_WIDTH)/2,
                              (LANE_WIDTH_MAX+TAPE_WIDTH)/2,3)

        # Bridge small tape seams for connectivity only, as in the alternative
        # detector. Never use the closed mask for collision clearance.
        radius = max(1,round(.005*SCALE))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(2*radius+1,2*radius+1))
        connected = cv2.morphologyEx(mask,cv2.MORPH_CLOSE,kernel)
        connected[~valid] = 0
        _,labels = cv2.connectedComponents(connected,connectivity=8)
        u,v = toPixel(hit)
        r = max(1,round(TAPE_WIDTH*SCALE))
        rows = slice(max(0,v-r),min(h,v+r+1))
        cols = slice(max(0,u-r),min(w,u+r+1))
        crossing = np.unique(labels[rows,cols][mask[rows,cols]!=0])
        crossing = crossing[crossing!=0]
        # Count only original tape pixels belonging to the same component.
        component = (np.isin(labels,crossing)&(mask!=0)).astype(np.uint8)
        supportKernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(2*r+1,2*r+1))
        joined = cv2.dilate(component,supportKernel)!=0

        def outerSupport(sign):
            points = (hit+sign*offsets[:,None,None]*tangent/
                      np.dot(tangent,leftNormal)-
                      distances[None,:,None]*incoming)
            u,v = toPixel(points).reshape(-1,2).T
            inside = (u>=0)&(u<w)&(v>=0)&(v<h)
            u,v = np.clip(u,0,w-1),np.clip(v,0,h-1)
            seen = inside & valid[v,u] & (clearance[v,u]<=TAPE_WIDTH*SCALE)
            def count(s):
                return np.count_nonzero(np.any(s.reshape(len(offsets),-1),axis=0))
            return count(seen),count(seen & joined[v,u])

        outsideLeft,connectedLeft = outerSupport(1)
        outsideRight,connectedRight = outerSupport(-1)
        # Prefer an outer incoming edge connected to the transverse tape.
        # If connectivity is inconclusive, retain V5's geometric evidence.
        if connectedRight>=2 and connectedRight-connectedLeft>=2:
            sign = 1
        elif connectedLeft>=2 and connectedLeft-connectedRight>=2:
            sign = -1
        elif outsideRight>=2 and outsideRight-outsideLeft>=2:
            sign = 1
        elif outsideLeft>=2 and outsideLeft-outsideRight>=2:
            sign = -1
        elif left-right>TAPE_WIDTH:
            sign = 1
        elif right-left>TAPE_WIDTH:
            sign = -1
        else:
            self.cornerReason += (f', Outer={outsideLeft}/{outsideRight}'
                                  f', Connected={connectedLeft}/{connectedRight}')
            return None
        outgoing = sign*tangent
        extent,extentEnd = (left,leftEnd) if sign>0 else (right,rightEnd)

        def clear(point):
            if not Y_MIN<=point[1]<=Y_MAX:
                return False
            if point[0]<X_MIN:
                return True
            u,v = toPixel(point)
            return (0<=u<w and 0<=v<h and valid[v,u] and
                    clearance[v,u]>=WHEEL_BASE*SCALE/2)

        # Keep wheel-track clearance at a visible endpoint; do not subtract
        # half a lane width or require a fixed number of lateral samples.
        reserve = WHEEL_BASE/2+TAPE_WIDTH/2
        limit = extent-reserve if extentEnd else extent
        if limit<=0:
            self.cornerReason = 'No outgoing clearance'
            return None
        suffix = []
        for d in np.r_[np.arange(STEP,limit-1e-9,STEP),limit]:
            point = corner+d*outgoing
            if not clear(point):
                break
            suffix.append(point)
        if not suffix:
            self.cornerReason = 'No clear outgoing path'
            return None

        paths = [p]
        if hint is not None:
            paths.append(hint)
        self.cornerReason = 'No usable incoming prefix'
        for path in paths:
            ids = np.flatnonzero((path-corner)@incoming<-STEP/2)
            if len(ids)<2:
                continue
            runs = np.split(ids,np.flatnonzero(np.diff(ids)!=1)+1)
            prefix = path[runs[-1]]
            if len(prefix)<2:
                continue
            if np.dot(prefix[-1]-prefix[-2],incoming)<=0:
                continue
            # Keep the actual corner and endpoint. Global resampling and
            # smoothing can erase a short, valid lateral segment.
            n = max(1,5-len(prefix)-len(suffix),
                    math.ceil(np.linalg.norm(corner-prefix[-1])/STEP))
            connection = np.linspace(prefix[-1],corner,n+1)[1:]
            route = np.vstack((prefix,connection,suffix))
            # p is already associated by FastLane; hint is its stored route.
            # Do not require the newly inferred lateral section to match an
            # old straight path. The committed corner has independent memory.
            # Verify the full new segment, including between sampled points.
            new = np.vstack((prefix[-1],connection,suffix))
            arc = pathArc(new)
            samples = np.linspace(0,arc[-1],max(2,math.ceil(arc[-1]*SCALE)+1))
            samples = np.column_stack([np.interp(samples,arc,new[:,j]) for j in (0,1)])
            if not all(clear(point) for point in samples):
                self.cornerReason = 'Corner crosses tape or invalid ground'
                continue
            confidence = .45+.25*min(1.,pathLength(route)/.20)
            self.cornerReason = 'Horizontal left turn' if outgoing[1]>0 else 'Horizontal right turn'
            self.cornerGeometry = (corner.copy(),incoming.copy(),outgoing.copy(),
                                   hit.copy(),float(extent),np.asarray(suffix[-1]).copy())
            return route,2,confidence
        return None

    def hintSeeds(self,mask,valid,hint,side=None):
        if hint is None or len(hint)<5: return []
        tangent=np.gradient(hint,axis=0); headings=np.arctan2(tangent[:,1],tangent[:,0])
        ids=np.flatnonzero((hint[:,0]>=X_MIN)&(hint[:,0]<=X_MAX)&(abs(hint[:,1])<.28)&(np.linalg.norm(tangent,axis=1)>.002))
        if not len(ids): return []
        # Sample only a few points of the odometry-corrected previous route.
        ids=ids[:7:2]
        changes=np.radians([0,-15,15])
        points=np.repeat(hint[ids],len(changes),axis=0)
        angles=(headings[ids,None]+changes).ravel()
        c,l,r,w,good,cost,pair=self.sections(points,angles,mask,valid,side)
        if side is not None: good &= ~pair
        cost+=2*np.linalg.norm(c-points,axis=1)+.10*np.abs(np.tile(changes,len(ids)))+.12*(points[:,0]-X_MIN)
        out=[]
        for k in np.argsort(cost):
            if not good[k]: continue
            if any(np.linalg.norm(c[k]-v[0])<.06 and abs(wrapAngle(angles[k]-v[4]))<.6 for v in out): continue
            out.append((c[k],l[k],r[k],w[k],angles[k]))
            if len(out)>=2: break
        return out

    def gridSeeds(self,mask,valid,side=None,allowHorizontal=False,horizontalOnly=False,near=None):
        # Handles clipped tape and near-horizontal portions of a U-turn.
        angles=np.radians(np.arange(-80,81,20))
        if horizontalOnly:
            angles=np.radians([-90,90])
        elif allowHorizontal:
            angles=np.r_[angles,-math.pi/2,math.pi/2]
        ys=np.arange(-.24,.241,.04)
        options=[]
        xs=np.arange(X_MIN+.005,X_MAX if horizontalOnly else X_MIN+.186,.025)
        if near is not None:
            xs=xs[abs(xs-near[0])<=self.laneWidth/2+STEP]
            xs=xs[np.argsort(abs(xs-near[0]))]
        for x in xs:
            base=np.column_stack((np.full(len(ys),x),ys))
            points=np.repeat(base,len(angles),axis=0); headings=np.tile(angles,len(base))
            c,l,r,w,good,cost,pair=self.sections(points,headings,mask,valid,side)
            if side is not None: good &= ~pair
            cost+=.25*abs(c[:,1])/self.laneWidth+.12*abs(headings)
            for k in np.argsort(cost):
                if not good[k]: continue
                if any(np.linalg.norm(c[k]-v[0])<.075 and abs(wrapAngle(headings[k]-v[4]))<.75 for v in options): continue
                options.append((c[k],l[k],r[k],w[k],headings[k]))
                if near is None and len(options)>=4: return options
            if near is None and options and x>options[0][0][0]+.05: break
        if near is not None:
            options.sort(key=lambda seed:np.linalg.norm(seed[0]-near))
        return options

    def trace(self, seed, mask, valid, side=None):
        c, l, r, w, heading = seed
        path, left, right, widths = [c], [l], [r], [w]
        for _ in range(18):
            for changes in (self.changes,np.radians([-60,60,-75,75,-90,90])):
                angles = heading+changes
                directions = np.column_stack((np.cos(angles), np.sin(angles)))
                points = path[-1]+STEP*directions
                c, l, r, w, good, cost, pair = self.sections(points, angles, mask, valid, side)
                move = c-path[-1]
                length = np.linalg.norm(move, axis=1)
                good &= (length >= STEP*0.5) & (length <= STEP*2)
                good &= np.sum(move*directions, axis=1) > 0
                if len(path) > 5:
                    good &= np.min(np.linalg.norm(c[:, None, :]-np.asarray(path[:-4])[None, :, :], axis=2), axis=1) > STEP
                cost += 0.15*abs(changes)
                if side is not None:
                    edgeMove = l-left[-1] if side=='left' else r-right[-1]
                    edgeLength = np.linalg.norm(edgeMove,axis=1)
                    forward = np.sum(edgeMove*directions,axis=1)
                    good &= (forward>.002)&(edgeLength<.085)
                    cost += .25*(1-forward/np.maximum(edgeLength,1e-8))+.08*(~pair)
                ids = np.flatnonzero(good)
                if len(ids):
                    break
            if not len(ids):
                break
            i = ids[np.argmin(cost[ids])]
            path.append(c[i]); left.append(l[i]); right.append(r[i]); widths.append(w[i])
            heading = angles[i]
        return tuple(np.asarray(x) for x in (path, left, right, widths))

    def candidate(self, result, side):
        path,left,right,widths = result
        if len(path)<5 or pathLength(path)<.08: return None
        path = path.copy()
        if side is not None:
            edge=(left if side=='left' else right).copy()
            edge[1:-1]=(edge[:-2]+2*edge[1:-1]+edge[2:])/4
            tangent=np.gradient(edge,axis=0); norm=np.linalg.norm(tangent,axis=1)
            if np.any(norm<.002): return None
            tangent/=norm[:,None]
            normal=np.column_stack((-tangent[:,1],tangent[:,0]))
            if np.any(np.sum(np.diff(edge,axis=0)*np.diff(path,axis=0),axis=1)<=0): return None
            inferred=edge+(-1 if side=='left' else 1)*self.laneWidth*normal
            path=(edge+inferred)/2
            left,right=(edge,inferred) if side=='left' else (inferred,edge)
        path[1:-1] = (path[:-2]+2*path[1:-1]+path[2:])/4
        length = pathLength(path)
        support = min(1.,length/.20)
        measured = side is None
        if measured:
            error = float(np.median(abs(widths-self.laneWidth)))
            confidence = .65*max(0.,1-error/.06)+.35*support
            if confidence<NAVIGATION['pair_confidence']: return None
        else:
            confidence = .45+.25*support
            if confidence<NAVIGATION['single_confidence']: return None
        heading,bend,curvature = pathFeatures(path)
        # Inferred edge is explicit and never advertised as observed.
        return dict(width_source='measured' if measured else 'inferred',
                    observed_side=side, confidence=float(confidence),
                    path_m=path.tolist(),left_m=left.tolist(),right_m=right.tolist(),
                    lane_width_m=float(np.median(widths)),path_length_m=length,
                    heading_deg=math.degrees(heading),curve_deg=math.degrees(bend),
                    curvature_per_m=float(curvature))

    def lost(self,reason):
        self.bayes.update(None)
        return dict(valid=False,measurement=False,predicted=False,state='UNKNOWN',
                    confidence=0.,reason=reason,width_source='none',path_m=[],left_m=[],right_m=[],
                    candidates=[],probabilities=self.bayes.probabilities.tolist())

    def process(self,frame,validMask,hint=None,neuralMask=None):
        valid = validMask==255
        if not valid.any(): return self.lost('No visible ground')
        if neuralMask is None:
            mask = self.segment(frame,valid)  # synthetic tests only in neural runtime
        else:
            if neuralMask.shape != valid.shape: raise ValueError('Mask/calibration shape mismatch')
            mask = (neuralMask >= 128).astype(np.uint8)*255
            mask[~valid] = 0
            # Remove isolated noise without bridging nearby lanes.
            _,labels,stats,_ = cv2.connectedComponentsWithStats(mask, connectivity=8)
            keep = (stats[:,cv2.CC_STAT_AREA] >= 15).astype(np.uint8)*255
            keep[0] = 0
            mask = keep[labels]
        whiteCount=np.count_nonzero(mask)
        if whiteCount<15: return self.lost('Lane unavailable')
        if whiteCount>.60*np.count_nonzero(valid):
            return self.lost('Excessive white area')
        candidates=[]
        for seed in self.hintSeeds(mask,valid,hint):
            c=self.candidate(self.trace(seed,mask,valid),None)
            if c is not None: candidates.append(c)
        if not candidates:
            for seed in self.seeds(mask,valid):
                c=self.candidate(self.trace(seed,mask,valid),None)
                if c is not None: candidates.append(c)
        if not candidates:
            for seed in self.gridSeeds(mask,valid):
                c=self.candidate(self.trace(seed,mask,valid),None)
                if c is not None: candidates.append(c)
        if not candidates or (hint is not None and all(c['path_m'][0][0]>X_MIN+.05 or c['path_length_m']<.18 for c in candidates)):
            for side in ('left','right'):
                for seed in self.hintSeeds(mask,valid,hint,side):
                    c=self.candidate(self.trace(seed,mask,valid,side),side)
                    if c is not None: candidates.append(c)
        if not candidates:
            for side in ('left','right'):
                for seed in self.seeds(mask,valid,side)+self.gridSeeds(mask,valid,side):
                    c=self.candidate(self.trace(seed,mask,valid,side),side)
                    if c is not None: candidates.append(c)
        if not candidates: return self.lost('Lane unavailable')
        # Collapse near-identical traces, but preserve distinct corridors.
        unique=[]
        for c in sorted(candidates,key=lambda x:(-x['confidence'],-x['path_length_m'])):
            p=np.asarray(c['path_m']); direction=p[1]-p[0]
            duplicate=False
            for u in unique:
                q=np.asarray(u['path_m']); dq=q[1]-q[0]
                if c['observed_side']==u['observed_side'] and np.linalg.norm(p[0]-q[0])<.05 and np.dot(direction,dq)>.7*np.linalg.norm(direction)*np.linalg.norm(dq) and np.linalg.norm(p[-1]-q[-1])<.10:
                    duplicate=True; break
            if not duplicate: unique.append(c)
        best=unique[0]
        if len(unique)==1 and best['width_source']=='measured' and best['confidence']>=.85:
            self.laneWidth=float(np.clip(.98*self.laneWidth+.02*best['lane_width_m'],LANE_WIDTH_MIN,LANE_WIDTH_MAX))
        state=self.bayes.update(best['curve_deg'] if len(unique)==1 else None)
        return dict(best,valid=True,measurement=True,predicted=False,state=state,
                    reason='Candidate paths' if len(unique)>1 else best['width_source'],
                    candidates=unique,probabilities=self.bayes.probabilities.tolist())
=======
    """World (odometry) frame -> robot frame at pose (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (np.asarray(points) - pose[:2]) @ np.array([[c, -s], [s, c]])
>>>>>>> Racetrack-Laboratory
