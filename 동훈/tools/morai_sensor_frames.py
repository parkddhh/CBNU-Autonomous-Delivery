"""Explicit MORAI wire calibration. Does not insert the cyclic raw TF into tf2."""
from collections import deque
import math
import threading
import numpy as np
from scipy.spatial.transform import Rotation,Slerp


def transform_matrix(transform):
    q=transform.rotation;t=transform.translation
    quat=np.array([q.x,q.y,q.z,q.w]);norm=np.linalg.norm(quat)
    if not np.isfinite(quat).all() or abs(norm-1)>.01:raise ValueError('Invalid MORAI TF quaternion')
    result=np.eye(4);result[:3,:3]=Rotation.from_quat(quat/norm).as_matrix()
    result[:3,3]=[t.x,t.y,t.z]
    if not np.isfinite(result).all():raise ValueError('Invalid MORAI TF translation')
    return result


def stamp_seconds(stamp):return stamp.sec+stamp.nanosec*1e-9


class MoraiSensorFrames:
    def __init__(self,profile):
        self.lock=threading.RLock()
        self.profile=profile;self.poses=deque(maxlen=400);self.error='Waiting for recorded-profile MORAI /tf'
        self.base_lidar=np.eye(4);self.base_lidar[:3,3]=profile['lidar_xyz']
        self.base_camera=np.eye(4);self.base_camera[:3,3]=profile['camera_xyz']
        self.camera_optical=np.eye(4);self.camera_optical[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]

    def ingest(self,message):
        with self.lock:self._ingest(message)

    def _ingest(self,message):
        try:
            pairs={}
            for t in message.transforms:
                key=(t.header.frame_id.strip('/'),t.child_frame_id.strip('/'))
                if key in pairs:raise ValueError('Duplicate MORAI transform pair')
                pairs[key]=t
            if ('map','base_link') not in pairs:return
            # /base_link -> /map in this simulator is the mislabeled laser mount.
            # Accept it only under this explicit, measured wire contract.
            laser=pairs['base_link',self.profile['lidar_wire_frame'].strip('/')]
            camera=pairs['base_link',self.profile['camera_wire_frame'].strip('/')]
            for actual,expected in ((transform_matrix(laser.transform),self.base_lidar),
                                    (transform_matrix(camera.transform),self.base_camera)):
                if np.linalg.norm(actual[:3,3]-expected[:3,3])>.005 or np.max(abs(actual[:3,:3]-expected[:3,:3]))>.001:
                    raise ValueError('Sensor mount differs from calibrated MORAI profile')
            pose=pairs['map','base_link'];ts=stamp_seconds(pose.header.stamp)
            if ts<=0:raise ValueError('Missing MORAI pose acquisition timestamp')
            if any(abs(stamp_seconds(t.header.stamp)-ts)>.001 for t in (laser,camera)):
                raise ValueError('MORAI mount/pose timestamps differ')
            value=transform_matrix(pose.transform)
            if self.poses and ts<self.poses[-1][0]:return
            if not self.poses or ts>self.poses[-1][0]:self.poses.append((ts,value))
            self.error=None
        except (KeyError,ValueError) as exc:
            self.error='MORAI frame calibration rejected: '+str(exc);self.poses.clear()

    def pose(self,stamp):
        with self.lock:return self._pose(stamp)

    def _pose(self,stamp):
        if self.error is not None:raise ValueError(self.error)
        ts=stamp_seconds(stamp);entries=list(self.poses)
        nearest=min(entries,key=lambda v:abs(v[0]-ts))
        if abs(nearest[0]-ts)>.06:raise ValueError('MORAI acquisition pose missing/stale')
        before=[v for v in entries if v[0]<=ts];after=[v for v in entries if v[0]>=ts]
        if not before or not after:return nearest[1].copy()
        a,b=before[-1],after[0]
        if a[0]==b[0]:return a[1].copy()
        if b[0]-a[0]>.12:
            # Do not interpolate across a packet-loss gap. The independently
            # checked nearest pose is still within the existing 60ms bound.
            return nearest[1].copy()
        factor=(ts-a[0])/(b[0]-a[0]);out=np.eye(4)
        out[:3,3]=a[1][:3,3]*(1-factor)+b[1][:3,3]*factor
        out[:3,:3]=Slerp([a[0],b[0]],Rotation.from_matrix(np.array([a[1][:3,:3],b[1][:3,:3]])))(ts).as_matrix()
        return out

    def lookup(self,target,source,stamp):
        target=target.strip('/');source=source.strip('/')
        if (target,source)==('base_link','Lidar3D-2'):return self.base_lidar.copy()
        world=self.pose(stamp)
        if (target,source)==('map','base_link'):return world
        if (target,source)==('map','camera_optical'):return world@self.base_camera@self.camera_optical
        raise ValueError('Unsupported calibrated MORAI frame request')
