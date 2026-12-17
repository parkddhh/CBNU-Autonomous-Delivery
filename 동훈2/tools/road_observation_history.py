"""Short-lived measured static road surface/continuous kerbs in world voxels.

No assumed road width and no historic obstacle occupancy. Current raised returns
remain the collision source; history supplies previously observed geometry only.
"""
import numpy as np
from scipy.spatial import cKDTree
from sensor_road_geometry import transform_points


class RoadObservationHistory:
    def __init__(self,max_age=15.,cell=.15):
        self.max_age=max_age;self.cell=cell;self.voxels={};self.last_stamp=None;self.last_pose=None

    def update(self,points,T_map_base,plane,stamp):
        pose=T_map_base[:3,3]
        if self.last_stamp is not None and stamp<self.last_stamp:return
        if self.last_stamp is not None and (stamp-self.last_stamp>self.max_age or np.linalg.norm(pose-self.last_pose)>5.):self.voxels.clear()
        self.last_stamp=stamp;self.last_pose=pose.copy()
        normal,offset=plane;height=points@normal+offset
        ground=points[abs(height)<.05]
        low=points[(height>.08)&(height<.4)]
        # A cone/isolated bump cannot supply a historic road edge: require a
        # continuous longitudinal strip, as in the current-scan edge estimator.
        curb=[]
        if len(low):
            tree=cKDTree(low[:,:2])
            for i,p in enumerate(low):
                near=low[tree.query_ball_point(p[:2],2.)]
                near=near[abs(near[:,1]-p[1])<.35]
                if len(near)>=6 and np.ptp(near[:,0])>=1.5:curb.append(i)
        samples=np.vstack((ground,low[curb])) if curb else ground
        kinds=np.r_[np.zeros(len(ground),dtype=int),np.ones(len(curb),dtype=int)]
        world=transform_points(samples,T_map_base)
        if len(world):
            keys=np.floor(world/self.cell).astype(int)
            _,indices=np.unique(keys,axis=0,return_index=True)
            for i in indices:self.voxels[tuple(keys[i])]=(stamp,*world[i],int(kinds[i]))
        # Bounded age and spatial extent; stationary cars cannot grow history.
        limit=50.
        self.voxels={key:value for key,value in self.voxels.items()
                     if stamp-value[0]<=self.max_age and abs(value[1]-pose[0])<limit and abs(value[2]-pose[1])<limit}

    def geometry(self,current,T_map_base,plane,stamp):
        old=[v for v in self.voxels.values() if .02<stamp-v[0]<=self.max_age]
        if not old:return current
        values=np.array(old);base=transform_points(values[:,1:4],np.linalg.inv(T_map_base))
        height=base@plane[0]+plane[1]
        valid=(base[:,0]>=-5)&(base[:,0]<=36)&(abs(base[:,1])<12)
        valid&=((values[:,4]==0)&(abs(height)<.05))|((values[:,4]==1)&(height>.08)&(height<.4))
        merged=np.vstack((current,base[valid]))
        # Repeated observations must not inflate the support-count threshold.
        _,indices=np.unique(np.floor(merged/.1).astype(int),axis=0,return_index=True)
        return merged[np.sort(indices)]
