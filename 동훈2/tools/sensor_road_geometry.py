"""Conservative metric camera/LiDAR corridor. Unknown space stays unknown.

This classical estimator is not a trained road segmenter and cannot infer lane
change permission. Camera markings constrain the current observed lane.
"""
from dataclasses import dataclass
import math
import cv2
import numpy as np
from scipy.spatial import cKDTree
from road_corridor import DrivableArea
from left_lattice import Obstacle


@dataclass
class FusionConfig:
    rear_m: float = 4.
    front_m: float = 35.
    step_m: float = 1.
    uncertainty_m: float = .2
    ground_z: float = 0.
    min_plane_points: int = 120
    min_ground_per_slice: int = 8
    minimum_forward_m: float = 12.
    curb_height_m: float = .08
    max_ground_residual_m: float = .05
    camera_marks_bound_road: bool = True

    def __post_init__(self):
        if not all(math.isfinite(v) for v in vars(self).values()):raise ValueError('Non-finite fusion setting')
        if min(self.rear_m,self.front_m,self.step_m,self.minimum_forward_m,self.curb_height_m,self.max_ground_residual_m)<=0 or self.uncertainty_m<0:
            raise ValueError('Invalid metric fusion setting')
        if self.front_m<self.minimum_forward_m or self.min_plane_points<20 or self.min_ground_per_slice<3:
            raise ValueError('Insufficient fusion observation limits')


def transform_points(points,transform):
    return np.asarray(points)@transform[:3,:3].T+transform[:3,3]


def fit_ground(points,cfg):
    points=np.asarray(points,dtype=float)
    if points.ndim!=2 or points.shape[1]!=3 or not np.isfinite(points).all():
        raise ValueError('Ground point array must be finite Nx3')
    selected=points[(points[:,0]>-3)&(points[:,0]<25)&(abs(points[:,1])<3)&
                    (abs(points[:,2]-cfg.ground_z)<.3)]
    if len(selected)<cfg.min_plane_points:raise ValueError('Insufficient observed ground points')
    rng=np.random.default_rng(0);best=None
    for _ in range(80):
        a,b,c=selected[rng.choice(len(selected),3,replace=False)]
        normal=np.cross(b-a,c-a);norm=np.linalg.norm(normal)
        if norm<1e-8:continue
        normal/=norm
        if normal[2]<0:normal=-normal
        offset=-float(normal@a)
        if normal[2]<math.cos(math.radians(15)) or abs(-offset/normal[2]-cfg.ground_z)>.15:continue
        inliers=abs(selected@normal+offset)<cfg.max_ground_residual_m
        if best is None or inliers.sum()>best[0]:best=int(inliers.sum()),inliers
    if best is None or best[0]<cfg.min_plane_points:raise ValueError('Ground plane not established')
    support=selected[best[1]]
    center=support.mean(axis=0);_,_,vectors=np.linalg.svd(support-center,full_matrices=False)
    normal=vectors[-1]
    if normal[2]<0:normal=-normal
    offset=-float(normal@center)
    if normal[2]<math.cos(math.radians(15)) or abs(-offset/normal[2]-cfg.ground_z)>.15:
        raise ValueError('Implausible ground calibration/slope')
    if np.ptp(support[:,0])<8. or np.ptp(support[:,1])<2.:
        raise ValueError('Ground support has inadequate spatial coverage')
    return normal,offset


def project_pixels(pixels,K,D,T_map_optical,plane_map):
    rays=cv2.undistortPoints(np.asarray(pixels,dtype=float).reshape(-1,1,2),
                             np.asarray(K,dtype=float),np.asarray(D,dtype=float)).reshape(-1,2)
    rays=np.column_stack((rays,np.ones(len(rays))))@T_map_optical[:3,:3].T
    normal,offset=plane_map;origin=T_map_optical[:3,3]
    denominator=rays@normal
    distance=np.full(len(rays),np.nan)
    good=abs(denominator)>1e-6
    distance[good]=-(normal@origin+offset)/denominator[good]
    good&=(distance>0)&(distance<80.)
    return origin+rays[good]*distance[good,None]


def lane_points(curves,height,K,D,T_map_optical,T_base_map,plane_map,allow_partial=False):
    if not allow_partial and set(curves)!= {'left','right'}:raise ValueError('Both camera lane boundaries are required')
    result={}
    for side in ('left','right'):
        if side not in curves:continue
        curve=curves[side];ys=np.linspace(curve['low'],curve['high'],60)
        pixels=np.column_stack((np.polyval(curve['coeff'],ys),ys*height))
        world=project_pixels(pixels,K,D,T_map_optical,plane_map)
        base=transform_points(world,T_base_map)
        base=base[np.isfinite(base).all(axis=1)&(base[:,0]>0)&(base[:,0]<60)]
        if len(base)<8 or np.ptp(base[:,0])<5.:
            if allow_partial:continue
            raise ValueError('Camera metric projection has insufficient support; check optical TF/intrinsics')
        result[side]=base[np.argsort(base[:,0])]
    return result


class ObservedArea:
    """Fresh observed polygon plus point-cloud occupancy, not a default lane width."""
    def __init__(self,polygon,occupied,source):
        self.outer=DrivableArea([dict(outer=polygon)],source)
        self.source=source;self.polygons=self.outer.polygons
        self.occupied=np.asarray(occupied,dtype=float).reshape(-1,2)
        self.tree=cKDTree(self.occupied) if len(self.occupied) else None

    def lateral_limits(self,*args):return self.outer.lateral_limits(*args)

    def footprint_observed(self,*args):return self.outer.covers_vehicle(*args)

    def covers_vehicle(self,x,y,heading,length,width,margin):
        if not self.footprint_observed(x,y,heading,length,width,margin):return False
        if self.tree is None:return True
        hl,hw=length/2+margin+.1,width/2+margin+.1
        ids=self.tree.query_ball_point([x,y],math.hypot(hl,hw))
        if not ids:return True
        p=self.occupied[ids]-[x,y];cs,sn=math.cos(heading),math.sin(heading)
        return not np.any((abs(p[:,0]*cs+p[:,1]*sn)<=hl)&(abs(-p[:,0]*sn+p[:,1]*cs)<=hw))

    def observed_end(self,ref,station,length,width,margin):
        end=station
        for s in np.arange(station,min(ref.length,station+70.)+.001,.5):
            p,theta=ref.at(float(s))
            if not self.footprint_observed(p[0],p[1],theta,length,width,margin):break
            end=float(s)
        return end


def fuse_corridor(points_base,curves_base,T_map_base,cfg=None,ground_plane=None,occupancy_points=None):
    cfg=cfg or FusionConfig();points=np.asarray(points_base,dtype=float)
    normal,offset=fit_ground(points,cfg) if ground_plane is None else ground_plane
    elevation=points@normal+offset
    ground=points[abs(elevation)<cfg.max_ground_residual_m]
    raised=points[(elevation>cfg.curb_height_m)&(elevation<2.5)]
    # Reject vehicle returns, not a user-defined lateral driving envelope.
    raised=raised[~((abs(raised[:,0])<2.5)&(abs(raised[:,1])<1.05))]
    rows=[]
    for x in np.arange(-cfg.rear_m,cfg.front_m+.01,cfg.step_m):
        local_ground=ground[abs(ground[:,0]-x)<=cfg.step_m/2]
        if len(local_ground)<cfg.min_ground_per_slice:
            if x<=3.:raise ValueError('Near-field ground is unobserved')
            break
        camera=[]
        for side in ('left','right'):
            p=curves_base.get(side,np.empty((0,3)))
            camera.append(float(np.interp(x,p[:,0],p[:,1])) if len(p) and p[0,0]<=x<=p[-1,0] else None)
        center=sum(camera)/2 if None not in camera else 0.
        local=raised[abs(raised[:,0]-x)<=cfg.step_m/2]
        left=local[local[:,1]>center+.5];right=local[local[:,1]<center-.5]
        def edge(candidates,left_side):
            # Isolated cones are occupancy, not continuous kerb boundaries.
            for y in sorted(candidates[:,1],reverse=not left_side):
                support=raised[(abs(raised[:,0]-x)<2.)&(abs(raised[:,1]-y)<.5)]
                if len(support)>=6 and np.ptp(support[:,0])>=1.5:return float(y)
            return None
        yl,yr=edge(left,True),edge(right,False)
        if cfg.camera_marks_bound_road and camera[0] is not None:yl=camera[0] if yl is None else min(yl,camera[0])
        if cfg.camera_marks_bound_road and camera[1] is not None:yr=camera[1] if yr is None else max(yr,camera[1])
        if yl is None or yr is None or yl-yr<1.:
            if x<=3.:raise ValueError('Near-field left/right boundaries unavailable')
            break
        # Do not label unseen gaps inside the apparent width as road.
        strip=local_ground[(local_ground[:,1]>yr)&(local_ground[:,1]<yl)]
        if len(strip)<cfg.min_ground_per_slice or np.ptp(strip[:,1])<min(1.5,(yl-yr)*.6):
            if x<=3.:raise ValueError('Near-field lateral ground coverage unavailable')
            break
        support_y=np.concatenate((strip[:,1],local[:,1]))
        cross_section=np.linspace(yr+.2,yl-.2,max(2,math.ceil((yl-yr)/.5)+1))
        if np.any(np.min(abs(cross_section[:,None]-support_y[None,:]),axis=1)>.35):
            if x<=3.:raise ValueError(f'Unobserved lateral gap at x={x:.1f}m, width={yl-yr:.2f}m; static road history required')
            break
        rows.append((float(x),yr+cfg.uncertainty_m,yl-cfg.uncertainty_m))
    if not rows or rows[-1][0]<cfg.minimum_forward_m:raise ValueError('Insufficient forward observed corridor')
    right=np.array([[x,lo,0.] for x,lo,hi in rows]);left=np.array([[x,hi,0.] for x,lo,hi in rows])
    for edge in (right,left):edge[:,2]=-(edge[:,:2]@normal[:2]+offset)/normal[2]
    polygon=transform_points(np.vstack((right,left[::-1])),T_map_base)[:,:2].tolist()
    if occupancy_points is not None:raised=raised_points(np.asarray(occupancy_points), (normal,offset))
    occupied=transform_points(raised,T_map_base)[:,:2]
    area=ObservedArea(polygon,occupied,'camera lane markings + LiDAR observed ground/kerbs')
    obstacles=cluster_raised(raised,T_map_base,normal,offset)
    return area,obstacles,dict(front_m=rows[-1][0],min_width_m=min(hi-lo for _,lo,hi in rows),
                               max_width_m=max(hi-lo for _,lo,hi in rows),ground_points=len(ground))


def cluster_raised(raised,T_map_base,normal,offset):
    """Compact LiDAR obstacles, independent of lane/road-width estimation."""
    obstacles=[]
    if len(raised):
        voxel=np.unique(np.floor(raised[:,:2]/.25).astype(int),axis=0)*.25+.125
        tree=cKDTree(voxel);seen=set()
        for i in range(len(voxel)):
            if i in seen:continue
            pending=[i];seen.add(i);group=[]
            while pending:
                j=pending.pop();group.append(j)
                for k in tree.query_ball_point(voxel[j],.55):
                    if k not in seen:seen.add(k);pending.append(k)
            p=voxel[group]
            if len(p)<2:continue
            lo,hi=p.min(axis=0)-.2,p.max(axis=0)+.2
            if max(hi-lo)>5.:continue
            center=(lo+hi)/2
            z=-(normal[:2]@center+offset)/normal[2]
            world=transform_points(np.array([[*center,z]]),T_map_base)[0]
            yaw=math.atan2(T_map_base[1,0],T_map_base[0,0])
            obstacles.append(Obstacle(float(world[0]),float(world[1]),float(hi[0]-lo[0]),
                                      float(hi[1]-lo[1]),yaw,id=-1000-len(obstacles)))
    return obstacles


def raised_points(points,plane):
    normal,offset=plane;elevation=points@normal+offset
    raised=points[(elevation>.08)&(elevation<2.5)]
    raised=raised[~((abs(raised[:,0])<2.5)&(abs(raised[:,1])<1.05))]
    return raised


def lidar_obstacles(points,T_map_base,plane):
    return cluster_raised(raised_points(points,plane),T_map_base,*plane)


def cloud_path_conflict(planner,samples,points,T_map_base,plane):
    """Watch raw raised returns too, including barriers too long to be cones."""
    occupied=transform_points(raised_points(points,plane),T_map_base)[:,:2]
    if not len(occupied):return False
    tree=cKDTree(occupied);cfg=planner.cfg
    hl,hw=cfg.ego_length/2+cfg.margin,cfg.ego_width/2+cfg.margin
    for i,(_,_,p) in enumerate(samples):
        a,b=(p,samples[i+1][2]) if i+1<len(samples) else (samples[max(0,i-1)][2],p)
        heading=math.atan2(b[1]-a[1],b[0]-a[0]);cs,sn=math.cos(heading),math.sin(heading)
        x,y=planner.body_center(p[0],p[1],heading)
        indices=tree.query_ball_point([x,y],math.hypot(hl,hw))
        if not indices:continue
        delta=occupied[indices]-[x,y]
        if np.any((abs(delta[:,0]*cs+delta[:,1]*sn)<=hl)&(abs(-delta[:,0]*sn+delta[:,1]*cs)<=hw)):return True
    return False
