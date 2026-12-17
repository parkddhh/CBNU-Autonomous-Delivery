"""Measurement-time pose interpolation and static map tracks. SI units."""
from dataclasses import dataclass
import math
from motion import Observation, Motion, overlap, outside_trial_corridor
import numpy as np
from scipy.spatial.transform import Rotation,Slerp
from scipy.optimize import linear_sum_assignment

def interpolate(entries,t):
    before=[v for v in entries if v[0]<=t]
    after=[v for v in entries if v[0]>=t]
    if not before or not after:
        raise ValueError('No bracketing TF')
    a,A=before[-1]; b,B=after[0]
    if a==b:return A.copy()
    if b-a>100_000_000:raise ValueError('TF gap')
    u=(t-a)/(b-a)
    pose=np.eye(4)
    pose[:3,3]=(1-u)*A[:3,3]+u*B[:3,3]
    pose[:3,:3]=Slerp([0,1],Rotation.from_matrix([A[:3,:3],B[:3,:3]]))(u).as_matrix()
    return pose

@dataclass
class Track:
    uid:int
    kind:str
    xyz:np.ndarray
    size:float
    height:float
    stamp:float
    first:float
    origin:np.ndarray
    hits:int=1
    moving:bool=False
    uncertain:bool=False
    motion:Motion=None
    surface_streak:int=0

def clearance_size(b):
    length,width,height=b['size']
    if b['kind']=='cone?':return 1.4
    if b['kind']=='vehicle?':return max(7.,math.hypot(length,width)+2.5)
    return math.hypot(length,width)+.6

class Tracker:
    def __init__(self):
        self.items=[]
        self.tiles={}
        self.next_id=1
        self.last=None
        self.previous_pose=None
        self.streak=0

    def update(self,stamp,world,boxes,route=None,*,entry=False):
        if self.last is not None and stamp<=self.last:
            raise ValueError('Duplicate or reversed cloud timestamp')
        dt=stamp-self.last if self.last is not None else math.inf
        self.streak=self.streak+1 if dt<.25 else 1
        velocity=np.zeros(2)
        if self.previous_pose is not None and dt>=.02:
            velocity=(world[:2,3]-self.previous_pose[:2,3])/dt
        self.previous_pose=world.copy()
        previous_stamp=self.last
        self.last=stamp
        ordinary=[]
        surfaces=[]
        for b in boxes:
            if 'surface_xyz' not in b:
                ordinary.append(b)
                continue
            xyz=np.asarray(b['surface_xyz'])@world[:3,:3].T+world[:3,3]
            if not len(xyz) or not np.isfinite(xyz).all():raise ValueError('Invalid surface')
            if entry:surfaces.append(xyz[:,:2])
            keys=np.unique(np.floor(xyz[:,:2]*2).astype(int),axis=0)
            for i,j in keys:
                key=(i,j)
                if key not in self.tiles:
                    p=np.array([i*.5+.25,j*.5+.25,np.mean(xyz[:,2])])
                    obs=Observation(stamp,p[:2],np.array([1.,0.]),.5,.5,1,True)
                    self.tiles[key]=Track(self.next_id,'obstacle',p,1.34,b['size'][2],
                                          stamp,stamp,p.copy(),hits=2,motion=Motion(obs))
                    self.next_id+=1
                tile=self.tiles[key]
                if tile.stamp!=stamp or not tile.surface_streak:
                    continuous=tile.stamp==previous_stamp and dt<.25
                    tile.surface_streak=tile.surface_streak+1 if continuous else 1
                tile.stamp=stamp
        self.tiles={k:o for k,o in self.tiles.items() if stamp-o.stamp<=.55}
        surface_xy=np.concatenate(surfaces) if surfaces else None
        boxes=ordinary
        available={o.uid for o in self.items}
        # Reserve the best one-to-one cone matches before updating any
        # track. Scan order must not let a nearby fragment steal a cone.
        centers=[world[:3,:3]@np.asarray(b['xyz'])+world[:3,3] for b in boxes]
        indices=[i for i,b in enumerate(boxes) if b['kind']=='cone?']
        cones=[o for o in self.items if o.kind=='cone?']
        matches={}
        if indices and cones:
            delta=np.array([centers[i][:2] for i in indices])[:,None]-np.array([o.xyz[:2] for o in cones])
            costs=np.linalg.norm(delta,axis=2)
            if not np.isfinite(costs).all():raise ValueError('Invalid cone position')
            rows,cols=linear_sum_assignment(np.where(costs<=.8,costs,len(indices)+1.))
            matches={indices[i]:(costs[i,j],cones[j]) for i,j in zip(rows,cols) if costs[i,j]<=.8}
        for index,(b,p) in enumerate(zip(boxes,centers)):
            if not np.isfinite(p).all() or not all(math.isfinite(s) and s>0 for s in b['size']):
                raise ValueError('Invalid geometry')
            kind=b['kind']
            observed=Observation.from_box(stamp,p,world,b)
            radius=.8 if kind=='cone?' else 1.5
            dist,o=matches.get(index,(math.inf,None)) if kind=='cone?' else min(((float(np.linalg.norm(q.xyz[:2]-p[:2])),q) for q in self.items
                        if q.uid in available and q.kind==kind),key=lambda v:v[0],default=(math.inf,None))
            size=clearance_size(b)
            # A small pavement fragment can merge into a much larger
            # connected patch. Do not transfer its centroid history. The
            # earlier footprint stays in the ordinary occlusion hold.
            merged=False
            if o is not None and kind=='obstacle' and observed.pavement and o.motion.anchor.pavement:
                prior=o.motion.anchor
                ratio=(observed.length*observed.width)/(prior.length*prior.width)
                merged=(ratio>4 or ratio<.25) and abs(observed.axis@prior.axis)<.85
            if o is not None and kind=='obstacle' and dist<=radius:
                # A split can expose a different, parallel surface. Reject
                # a non-rigid association with no common map support. The
                # previous track stays in the normal occlusion hold.
                last=o.motion.history[-1]
                if (max(last.width,observed.width)<.4
                        and abs(last.length-observed.length)>.5
                        and overlap(last,observed,.16)==0):
                    merged=True
            if dist>radius or merged:
                self.items.append(Track(self.next_id,kind,p,size,b['size'][2],stamp,stamp,p.copy(),motion=Motion(observed)))
                self.next_id+=1
                continue
            available.remove(o.uid)
            if stamp-o.stamp>.35 and o.hits<2:
                o.hits=0
            o.hits+=1
            o.motion.update(observed,kind)
            o.moving=o.motion.label=='moving'
            o.uncertain=o.motion.label=='uncertain'
            # Anchor confirmed cones to avoid path jitter from changing returns.
            if o.kind!='cone?' or o.hits<=3:
                o.xyz=.6*o.xyz+.4*p
            o.stamp=stamp
            o.size=max(o.size,size)
            o.height=max(o.height,b['size'][2])
        keep=[]; publish=[]; stop=[]
        if self.streak<3:stop.append('waiting for stable sensor timestamps')
        tile_ids={o.uid for o in self.tiles.values()}
        for o in [*self.items,*self.tiles.values()]:
            x,y,_=world[:3,:3].T@(o.xyz-world[:3,3])
            age=stamp-o.stamp
            cone=o.kind=='cone?'
            # A 50 cm cell centre can be 35 cm from the actual return.
            # Match the original map points across cell boundaries instead.
            if cone:
                if dt>=.25:o.surface_streak=0
                matched=(surface_xy is not None and age>0 and
                         np.any(np.sum((surface_xy-o.xyz[:2])**2,axis=1)<.20**2))
                o.surface_streak=o.surface_streak+1 if matched else 0
            # Keep occluded cones through the truck's near-field blind zone.
            if x < -6-o.size/2 or (age>.55 and not (cone and o.hits>=2 and abs(y)<6 and x<28)):
                continue
            if o.uid not in tile_ids:keep.append(o)
            if (abs(y)>7+o.size/2 and not cone) or x>32:continue
            # Preserve both collision boxes when the same map cell is
            # continuously occupied but the cone label has disappeared.
            remote=False
            observed=False
            if route is not None and cone and not o.moving and age>0:
                tile=self.tiles.get(tuple(np.floor(o.xyz[:2]*2).astype(int)))
                observed=(tile is not None and tile.stamp==stamp and tile.surface_streak>=9
                          and math.dist(tile.xyz[:2],o.xyz[:2])<.20)
                if not o.uncertain or observed:
                    starts,vectors,norm2=route
                    delta=o.xyz[:2]-starts
                    u=np.clip(np.sum(delta*vectors,axis=1)/norm2,0,1)
                    lateral=np.min(np.linalg.norm(delta-vectors*u[:,None],axis=1))
                    speed=math.hypot(*velocity)
                    reach=.7*speed+speed**2/1.6
                    remote=(lateral>3.5+1.9/2+.645+.125+o.size/math.sqrt(2)+.5
                            and math.hypot(x,y)>reach+3.5+o.size/math.sqrt(2)+.5)
            # Common entry follows the GNSS reference. Keep every box
            # in Lattice's candidate checks. Only suppress the independent
            # classification stop for returns clear of the driven corridor.
            if (entry and route is not None and not remote and o.hits>=2
                    and o.kind in ('cone?','obstacle') and (o.uncertain or o.moving)
                    and math.hypot(*velocity)<=5/3.6):
                same_surface=cone and age>0 and o.surface_streak>=9
                h=o.motion.history
                stationary=(age==0 and not o.moving and len(h)==9
                            and h[-1].t-h[0].t>=.7
                            and all(math.dist(r.center,h[-1].center)<.08 for r in h))
                if not o.moving or same_surface:
                    starts,vectors,norm2=route
                    speed=math.hypot(*velocity)
                    radius=o.size/math.sqrt(2)
                    # The path uses the GPS point. Include the furthest
                    # inflated truck corner, plus route tracking tolerance.
                    body=math.hypot(2.178+5.23/2+.645,.125+1.9/2+.645)
                    limit=body+.5+radius
                    # A roadside box can be clear laterally even inside
                    # the corner radius. Use the oriented corridor for
                    # every eligible return after the reach check.
                    # Test the padded truck at each segment heading.
                    tangents=vectors/np.sqrt(norm2)[:,None]
                    normals=np.column_stack((-tangents[:,1],tangents[:,0]))
                    centers=starts+.5*vectors-2.178*tangents+.125*normals
                    valid=norm2>1e-10
                    reach=4+radius+.7*speed+speed**2/1.6
                    if not (stationary or same_surface):
                        reach+=(20/3.6)*(.7+speed/.8+.2+(0. if cone else age))
                    def clear(point):
                        if math.dist(point,world[:2,3])<=reach:return False
                        delta=point-starts
                        u=np.clip(np.sum(delta*vectors,axis=1)/norm2,0,1)
                        if np.min(np.linalg.norm(delta-vectors*u[:,None],axis=1))>limit:
                            return True
                        if not np.any(valid):return False
                        rel=point-centers
                        longitudinal=np.abs(np.sum(rel*tangents,axis=1))
                        lateral=np.abs(np.sum(rel*normals,axis=1))
                        padding=.645+.5+radius
                        outside=((longitudinal>5.23/2+padding+.5*np.sqrt(norm2))
                                 | (lateral>1.9/2+padding))
                        return bool(np.all(outside[valid]))
                    remote=clear(o.xyz[:2]) and all(clear(r.center) for r in h)
            if o.kind=='vehicle?' or ((o.moving or o.uncertain) and not remote):
                if age>0 or not outside_trial_corridor(o,route,math.hypot(*velocity)):
                    stop.append('unverified dynamic target')
            # Static-only assumption. Use radial closing speed for a final
            # straight-ahead braking check; dynamic objects always inhibit motion.
            delta=o.xyz[:2]-world[:2,3]
            closing=max(0.,float(velocity@delta)/max(.1,np.linalg.norm(delta)))
            # Project the same padded map envelope used by Lattice onto
            # both truck axes. A long curb need not span its length sideways.
            cx,cy=x,y
            hx=hy=o.size/2
            if o.kind=='obstacle' and not (o.moving or o.uncertain) and len(o.motion.history)>=3:
                center,deg,length,width=o.motion.envelope(o)
                if length!=width:
                    rel=math.radians(deg)-math.atan2(world[1,0],world[0,0])
                    c,s=abs(math.cos(rel)),abs(math.sin(rel))
                    hx=(length*c+width*s)/2
                    hy=(length*s+width*c)/2
                    cx,cy=world[:2,:2].T@(center-world[:2,3])
            free=cx-1.15-hx
            if abs(cy)<1.19+hy and (x>0 or cx>0) and free<.7*closing+closing**2/1.6:
                stop.append('inside braking reserve')
            if o.hits<2:
                if abs(y)<2.5 and -3<x<12:stop.append('close tentative target')
                continue
            # A well-established static cone remains a solid collision box
            # between scan rings. Never suppress a stale *input stream* here.
            hold=2.0 if cone and o.hits>=5 and not o.moving else .55
            if age>hold and x>4 and abs(y)<6 and not remote:
                stop.append('lost forward cone')
            publish.append(o)
        self.items=keep
        return publish,stop
