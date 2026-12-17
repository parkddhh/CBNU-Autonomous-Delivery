"""Measure rigid translation separately from partial visibility of map surfaces."""
from collections import deque
from dataclasses import dataclass
import math
import cv2
import numpy as np


@dataclass
class Observation:
    t: float
    center: np.ndarray
    axis: np.ndarray
    length: float
    width: float
    points: int
    pavement: bool

    @classmethod
    def from_box(cls,t,p,world,b):
        yaw=b.get('yaw',0.)
        axis=world[:2,:2]@[math.cos(yaw),math.sin(yaw)]
        norm=math.hypot(*axis)
        if not norm>.7:
            raise ValueError('invalid orientation')
        return cls(t,p[:2].copy(),axis/norm,b['size'][0],b['size'][1],b.get('points',0),b.get('pavement',False))

    def rect(self,origin,pad):
        return (tuple(self.center-origin),(self.length+2*pad,self.width+2*pad),
                math.degrees(math.atan2(self.axis[1],self.axis[0])))


def overlap(a,b,pad=0.):
    # Clip the second box to the first in the latter's local frame. This
    # avoids OpenCV degeneracy for nearly coincident parallel long edges.
    normal=np.array([-a.axis[1],a.axis[0]])
    corners=cv2.boxPoints(b.rect(a.center,pad))@np.stack((a.axis,normal),axis=1)
    polygon=corners.tolist()
    for i,r in enumerate((a.length/2+pad,a.width/2+pad)):
        for sign in (-1,1):
            out=[]
            for p,q in zip(polygon,polygon[1:]+polygon[:1]):
                u,v=sign*p[i]-r,sign*q[i]-r
                if u<=0:out.append(p)
                if (u<=0)!=(v<=0):
                    out.append([p[k]+(q[k]-p[k])*u/(u-v) for k in (0,1)])
            polygon=out
    if len(polygon)<3:return 0.
    area=cv2.contourArea(np.asarray(polygon,np.float32))
    return min(1.,area/min((r.length+2*pad)*(r.width+2*pad) for r in (a,b)))


class Motion:
    def __init__(self,a):
        self.history=deque([a],maxlen=9)
        self.anchor=a
        self.motion_origin=a
        self.span=[a.length,a.length]
        self.label='tentative'
        self.speed=0.
        self.cover=0.
        self.suspect=False
        self.fixed_side=None
        self.fixed_reference=None
        self.edge_fragment=None
        self.confirmed_fragment=None
        self.basis=np.array([a.axis,[-a.axis[1],a.axis[0]]])
        self.upper=np.array([a.length,a.width])*.5
        self.lower=-self.upper

    def envelope(self,track):
        # Current and all previously observed corners in a fixed map basis.
        # Leave cones, potential vehicles and unresolved motion conservative.
        if (track.kind=='obstacle' and not track.moving and not track.uncertain
                and len(self.history)>=3 and track.height>=2.9
                and self.upper[0]-self.lower[0]<2):
            center=self.anchor.center+self.basis.T@((self.upper+self.lower)/2)
            length,width=self.upper-self.lower+.6
            return center,math.degrees(math.atan2(*self.anchor.axis[::-1])),length,width
        if (track.kind!='obstacle' or track.moving or track.uncertain
                or len(self.history)<3 or self.upper[0]-self.lower[0]<2):
            return track.xyz[:2],0.,track.size,track.size
        center=self.anchor.center+self.basis.T@((self.upper+self.lower)/2)
        length,width=self.upper-self.lower+.6
        return center,math.degrees(math.atan2(*self.anchor.axis[::-1])),length,max(1.4,width)

    def fixed_edge(self,kind):
        """Track one physical end of an increasingly occluded narrow edge."""
        a=self.anchor
        h=self.history
        b=h[-1]
        if (kind!='obstacle' or a.length<2 or a.width>.20 or len(h)<5
                or b.t-h[0].t<.35):
            return False
        if any(r.width>.20 or r.length<4*r.width or abs(r.axis@a.axis)<.99 for r in h):
            return False
        # Align the undirected rectangle axes before comparing the ends.
        # Test both the recent window and the first observation to prevent
        # gradual rigid translation from being absorbed into the reference.
        def endpoints(r):
            half=r.axis*(r.length/2 if r.axis@a.axis>=0 else -r.length/2)
            return np.array([r.center-half,r.center+half])
        ends=np.array([endpoints(r) for r in h])
        total=np.linalg.norm(ends[-1]-endpoints(a),axis=1)
        side=int(np.argmin(total))
        if self.fixed_side is not None and self.fixed_side!=side:
            return False
        # The first visible tip can be clipped. Freeze a reference only
        # after observing asymmetric edge motion. Never slide it with the car.
        reference=endpoints(a)[side] if self.fixed_reference is None else self.fixed_reference
        if (total[1-side]<.5 or total[side]>.08+.15*total[1-side]
                or math.dist(ends[-1,side],reference)>.60 or abs(a.length-b.length)<.4):
            return False
        # A short remnant must remain on the same line with strong
        # adjacent-frame overlap. Do not infer new anchors from short boxes.
        if any(overlap(u,v,.08)<.60 for u,v in zip(h,list(h)[1:])):
            return False
        spread=np.linalg.norm(ends[:,side]-ends[-1,side],axis=1)
        drift=math.dist(ends[0,1-side],ends[-1,1-side])
        if max(spread)>.12+.10*drift:
            return False
        if self.fixed_side is None and (drift<.4 or b.length<2):
            return False
        if self.fixed_side is None:
            self.fixed_reference=np.median(ends[:,side],axis=0)
        self.fixed_side=side
        return True

    def stationary_fragment(self,kind):
        """Reconfirm only a previously verified fixed edge, never a new target."""
        ref=self.edge_fragment
        h=self.history
        if (kind!='obstacle' or ref is None or self.fixed_side is None
                or len(h)<7 or h[-1].t-h[0].t<.6):
            return False
        current=h[-1]
        # A stopped or passing car cannot qualify on low velocity alone.
        # Match the last trusted narrow fragment, not the accumulated hull.
        return all(r.width<=.20 and r.length>=4*r.width
                   and abs(r.axis@ref.axis)>.99
                   and math.dist(r.center,ref.center)<.25
                   and abs(r.length-ref.length)<.55
                   and overlap(ref,r,.16)>.65
                   and math.dist(r.center,current.center)<.08
                   and overlap(current,r)>.85 for r in h)

    def update(self,b,kind):
        h=self.history
        prev=h[-1]
        if b.t-prev.t>.25:
            h.clear()
            # Keep only the previously trusted reference during the existing
            # occlusion hold. Reconfirmation still needs a fresh full window.
            if b.t-prev.t>.55:
                self.fixed_side=None
                self.fixed_reference=None
                self.edge_fragment=None
                self.confirmed_fragment=None
        h.append(b)
        a=self.anchor
        delta=b.center-a.center
        distance=math.hypot(*delta)
        local=self.basis@delta
        half=(abs(self.basis@b.axis)*b.length+abs(self.basis@[-b.axis[1],b.axis[0]])*b.width)/2
        self.lower=np.minimum(self.lower,local-half)
        self.upper=np.maximum(self.upper,local+half)
        self.cover=overlap(prev,b)
        coherent=False
        if len(h)>=4 and b.t-h[0].t>=.25:
            v=np.diff([r.center for r in h],axis=0)/np.diff([r.t for r in h])[:,None]
            median=np.median(v,axis=0)
            self.speed=math.hypot(*median)
            error=np.linalg.norm(v-median,axis=1)
            # Reject apparent motion concentrated in a single visibility jump.
            steps=np.linalg.norm(np.diff([r.center for r in h],axis=0),axis=1)
            coherent=(max(steps)<.5*sum(steps) and self.speed>.28 and np.mean((v@median>.45*self.speed**2)&
                      (error<.65*self.speed+.08))>=.75)
        self.span=[min(self.span[0],b.length),max(self.span[1],b.length)]
        if self.label=='moving' or self.suspect:
            # Reconfirm a stationary patch after clipping. Test the entire
            # window, not just the median speed. Never forget the original
            # collision envelope. A rigid translation alone cannot qualify.
            ref=self.motion_origin
            clipped=(self.span[1]-self.span[0]>.5 and max(ref.width,b.width)<.4
                     and abs(ref.axis@b.axis)>.94 and overlap(ref,b,.16)>0)
            stationary=(kind=='obstacle' and not coherent and len(h)==9
                        and .7<=b.t-h[0].t<1.3
                        and all(math.dist(r.center,b.center)<.05
                                and overlap(r,b)>.9 for r in h))
            contained=(abs(ref.length-b.length)>.5 and abs(ref.axis@b.axis)>.94
                       and overlap(ref,b)>.9)
            if stationary and (contained or clipped or self.stationary_fragment(kind)):
                self.motion_origin=b
                self.span=[b.length,b.length]
                self.suspect=False
                self.label='observed'
            elif self.label=='moving':
                return
        # A changing visible length can move the centroid coherently.
        # Demand common displacement of both ends for rigid translation.
        rigid=coherent
        if coherent and kind=='obstacle' and max(b.width,h[0].width)<.4 and abs(b.axis@h[0].axis)>.98:
            shift=b.center-h[0].center
            along_window=abs(float(shift@b.axis))
            normal_window=abs(float(shift@[-b.axis[1],b.axis[0]]))
            if (normal_window<.20 and abs(b.length-h[0].length)>.20
                    and along_window<=abs(b.length-h[0].length)/2+.15
                    and overlap(h[0],b,.12)>.5):
                rigid=False
        # Keep the collision hull in its original basis. Reacquire the
        # motion reference only on a stationary, overlapping linear surface.
        a=self.motion_origin
        delta=b.center-a.center
        distance=math.hypot(*delta)
        # A rigid translation moves both ends together. A partial view can
        # instead lose one end, or change width with a stable longitudinal edge.
        along=abs(float(delta@a.axis))
        across=abs(float(delta@[-a.axis[1],a.axis[0]]))
        fixed_end=abs(along-abs(a.length-b.length)/2)
        changed=(abs(a.length-b.length)>.25 or abs(a.width-b.width)>.15 or
                 abs(a.points-b.points)>.18*max(a.points,b.points))
        surface=(kind=='obstacle' and min(a.length,b.length)>2 and
                 min(a.length/a.width,b.length/b.width)>3 and
                 abs(a.axis@b.axis)>.98 and across<.24 and fixed_end<.15+max(a.width,b.width) and
                 changed and self.cover>.53 and overlap(a,b)>.55)
        # A fixed endpoint with the other edge retreating can produce a
        # very consistent *centroid* velocity. Account for the 8 cm grid.
        # Compare displacement of both ends, preserving endpoint identity.
        # A receding return moves one edge much more than its opposite.
        # Allow one grid cell of sampling noise and at most 10% common drift.
        sign=1 if (delta@a.axis)*(a.length-b.length)>=0 else -1
        errors=[]
        for r in list(h)[-5:]:
            shift=(r.center-a.center)@a.axis
            extent=sign*(r.length-a.length)/2
            errors.append(abs(shift+extent)-.10*abs(shift-extent))
        anchored=(kind=='obstacle' and b.t-a.t>.35 and len(h)>=2 and
                  min(a.length,b.length)>2 and min(a.length/a.width,b.length/b.width)>3
                  and abs(a.axis@b.axis)>.99 and errors[-1]<.16 and np.median(errors)<.08
                  and across<.10 and abs(a.length-b.length)>.4
                  and overlap(a,b,.08)>.5 and overlap(prev,b,.08)>.6
                  and np.median([overlap(a,r,.08) for r in list(h)[-5:]])>.6)
        # Low connected roadside samples changing with the visible footprint.
        # Keep the full swept envelope for Lattice. Ambiguous motion remains
        # inhibited unless repeated scans agree on the pavement and footprint.
        pavement=(kind=='obstacle' and a.pavement and len(h)>=4
                  and all(r.pavement for r in list(h)[-4:])
                  and self.cover>.65 and overlap(a,b)>.55 and abs(a.axis@b.axis)>.97)
        # A scan may alternate between a short tip and the whole edge.
        # Verify that the centre shift is explained by the length change
        # and that one physical end stays fixed in map coordinates.
        tip=False
        if (kind=='obstacle' and max(a.width,b.width)<=.20 and
                min(a.length,b.length)>.45 and abs(a.axis@b.axis)>.99
                and abs(a.length-b.length)>.5 and overlap(a,b,.10)>.60):
            va=a.axis*a.length/2
            vb=b.axis*math.copysign(b.length/2,b.axis@a.axis)
            tip=min(np.linalg.norm(delta+v) for v in (vb-va,va-vb))<.25
        if (self.suspect and kind=='obstacle' and not coherent and len(h)>=7
                and b.t-h[0].t>=.6 and all(math.dist(r.center,a.center)<.16
                and overlap(a,r,.08)>.65 and abs(r.length-a.length)<.30
                and abs(r.axis@a.axis)>.99 for r in h)):
            self.suspect=False
        fixed=self.fixed_edge(kind)
        if fixed and not coherent and (not self.suspect or self.edge_fragment is None):
            self.edge_fragment=b
        # Match the same end of a clipped line even when the visible span
        # changes abruptly, using the original frozen endpoint, never a
        # running centroid. Rigid motion still takes precedence.
        if (self.fixed_side is not None and self.fixed_reference is not None
                and kind=='obstacle' and not rigid and b.width<=.20
                and abs(b.axis@self.anchor.axis)>.99 and b.length>=4*b.width):
            half=b.axis*math.copysign(b.length/2,b.axis@self.anchor.axis)
            end=b.center+(2*self.fixed_side-1)*half
            if math.dist(end,self.fixed_reference)<.25:
                fixed=True
                if len(h)==9 and all(math.dist(r.center,b.center)<.06
                        and overlap(r,b)>.85 for r in h):
                    self.suspect=False
        recovered=not coherent and self.stationary_fragment(kind)
        if recovered:
            self.suspect=False
            if self.confirmed_fragment is None:
                self.confirmed_fragment=b
        # Keep a frozen map reference after reacquisition. The original
        # anchor still defines the full swept collision envelope.
        ref=self.confirmed_fragment
        if ref is not None and not coherent and kind=='obstacle':
            if (b.width<=.20 and abs(b.axis@ref.axis)>.99
                    and math.dist(b.center,ref.center)<.16
                    and abs(b.length-ref.length)<.30 and overlap(ref,b,.08)>.65):
                anchored=True
        anchored=fixed or recovered or anchored or tip
        surface=surface or anchored or pavement
        # A single split/merge used to latch an uncertain pavement track
        # forever. Require independent road support and a stationary footprint
        # across a continuous window before clearing that ambiguity.
        if (self.suspect and pavement and not coherent and len(h)>=7
                and b.t-h[0].t>=.6 and all(r.pavement for r in h)
                and all(math.dist(r.center,b.center)<.08 and overlap(r,b)>.85 for r in h)):
            self.suspect=False
        if (rigid and self.fixed_side is not None and kind=="obstacle"
                and abs(a.axis@b.axis)>.98 and max(a.width,b.width)<.4
                and abs(a.length-b.length)>.5 and across<.25 and fixed_end<.25
                and overlap(a,b,.20)>.45):
            rigid=False
        if rigid and distance>.65 and not anchored:
            self.label='moving'
        elif distance>.65 and b.t-a.t>.25 and not surface:
            self.suspect=True
            self.label='uncertain'
        elif self.suspect:
            self.label='uncertain'
        elif surface:
            self.label='partial surface'
        elif len(h)>=4:
            self.label='observed'


def outside_trial_corridor(track,route,ego_speed):
    """Keep distant stationary returns in collision checks in the static trial."""
    if (route is None or track.kind not in ('cone?','obstacle') or track.moving or not track.uncertain
            or not 0<=ego_speed<=5/3.6):
        return False
    h=track.motion.history
    if len(h)<6 or h[-1].t-h[-6].t<.4:return False
    recent=list(h)[-6:]
    if any(math.dist(r.center,h[-1].center)>.20 for r in recent):return False
    # Distance to every segment, including route endpoints and hairpins.
    starts,vectors,norm2=route
    def clearance(xy):
        delta=xy-starts
        u=np.clip(np.sum(delta*vectors,axis=1)/norm2,0,1)
        return np.min(np.linalg.norm(delta-vectors*u[:,None],axis=1))
    if track.kind=='obstacle':
        # Only a continuously observed, map-stationary narrow patch. The
        # caller still inhibits any missed scan and any confirmed motion.
        if (len(h)!=9 or not .7<=h[-1].t-h[0].t<1.3 or track.size>2
                or not all(r.width<=.20 and r.length>=4*r.width
                           and math.dist(r.center,h[-1].center)<.05
                           and overlap(r,h[-1])>.90 for r in h)):
            return False
        # Cover all lateral candidates and the inflated vehicle corner.
        # The same box is still published and the braking check still runs.
        bound=3.5+.02+math.hypot(2.178+5.23/2+.645,.125+1.9/2+.645)
        return min(clearance(track.xyz[:2]),*(clearance(r.center) for r in h))>bound+track.size/math.sqrt(2)+.5
    # GNSS reference to furthest inflated corner, plus all +/-3.5m candidates.
    body=math.hypot(2.178+5.23/2+.645,.125+1.9/2+.645)
    # Existing stopping model. Allow even a 20 km/h approach during the
    # reaction and braking interval. Only for the isolated static-cone scene.
    reach=(20/3.6)*(.7+max(ego_speed,0.)/.8)
    radius=3.5+.02+body+reach+track.size/math.sqrt(2)+.5
    return min(clearance(track.xyz[:2]),*(clearance(r.center) for r in recent))>radius


def route_segments(points):
    path=np.asarray(points,dtype=float)
    if path.ndim!=2 or path.shape[1]!=2 or len(path)<2 or not np.isfinite(path).all():
        return None
    vectors=np.diff(path,axis=0)
    norm2=np.sum(vectors*vectors,axis=1)
    return path[:-1],vectors,np.maximum(norm2,1e-12)
