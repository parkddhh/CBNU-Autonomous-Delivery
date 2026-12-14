"""Camera-supported cone candidates and measured LiDAR clearance, in base metres.

A candidate requires orange pixels and a compact raised LiDAR cluster. It is a
geometric cone candidate, not a trained semantic classifier. Missing road edges
return unknown rather than an assumed road width.
"""
import math
import cv2
import numpy as np
from scipy.spatial import cKDTree
from sensor_road_geometry import transform_points


def camera_candidates(image):
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    mask=cv2.inRange(hsv,np.array([0,100,70]),np.array([25,255,255]))
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    result=[]
    for contour in contours:
        x,y,w,h=cv2.boundingRect(contour)
        if cv2.contourArea(contour)<8 or h<5 or not .15<=w/h<=2.0:continue
        if w>image.shape[1]*.25 or h>image.shape[0]*.6:continue
        result.append((x,y,w,h))
    return result


def measured_edges(points,plane,station,half_span=1.):
    normal,offset=plane;heights=points@normal+offset
    ground=points[(abs(heights)<.05)&(abs(points[:,0]-station)<=half_span)]
    raised=points[(heights>.08)&(heights<.5)&(abs(points[:,0]-station)<=2.)]
    edges=[]
    for sign in (-1,1):
        candidates=raised[sign*raised[:,1]>.5]
        edge=None
        for y in sorted(candidates[:,1],reverse=sign<0):
            support=candidates[abs(candidates[:,1]-y)<.25]
            if len(support)>=6 and np.ptp(support[:,0])>=1.5:edge=float(y);break
        edges.append(edge)
    right,left=edges
    if right is None or left is None:return None
    strip=ground[(ground[:,1]>right)&(ground[:,1]<left)]
    if len(strip)<8:return None
    query=np.linspace(right+.2,left-.2,max(2,math.ceil((left-right)/.5)))
    # Every lateral part needs ground support; a hidden gap is not free road.
    if np.any(np.min(abs(query[:,None]-strip[:,1]),axis=1)>.35):return None
    return right,left


def measure_cones(image,points_base,T_optical_base,K,D,plane,vehicle_width=1.9,margin=.5):
    if vehicle_width<=0 or margin<0:raise ValueError('Invalid vehicle clearance dimensions')
    points=np.asarray(points_base,dtype=float)
    normal,offset=plane;heights=points@normal+offset
    raised=points[(heights>.08)&(heights<1.2)]
    optical=transform_points(raised,T_optical_base)
    keep=optical[:,2]>.1;optical=optical[keep];raised=raised[keep]
    if not len(raised):return []
    uv=cv2.projectPoints(optical,np.zeros(3),np.zeros(3),np.asarray(K,dtype=float),np.asarray(D,dtype=float))[0][:,0,:]
    detections=[]
    for x,y,w,h in camera_candidates(image):
        # Permit a few pixels for sparse laser returns, not a fixed metric offset.
        inside=(uv[:,0]>=x-3)&(uv[:,0]<=x+w+3)&(uv[:,1]>=y-3)&(uv[:,1]<=y+h+3)
        support=raised[inside]
        if len(support)<3:continue
        tree=cKDTree(support);seen=set()
        for i in range(len(support)):
            if i in seen:continue
            pending=[i];seen.add(i);cluster=[]
            while pending:
                j=pending.pop();cluster.append(j)
                for k in tree.query_ball_point(support[j],.35):
                    if k not in seen:seen.add(k);pending.append(k)
            p=support[cluster]
            if len(p)<3:continue
            lo=p.min(axis=0);hi=p.max(axis=0);extent=hi-lo
            if max(extent[:2])>1. or extent[2]<.12:continue
            center=(lo+hi)/2
            if any(np.linalg.norm(center-np.array(d['center_base_m']))<.5 for d in detections):continue
            edges=measured_edges(points,plane,float(center[0]))
            d=dict(classification='camera_orange_lidar_compact_candidate',bbox_px=[x,y,w,h],
                   center_base_m=center.tolist(),extent_m=extent.tolist(),lidar_support=len(p),
                   road_width_m=None,left_clearance_m=None,right_clearance_m=None,
                   required_vehicle_gap_m=vehicle_width+2*margin)
            if edges is not None:
                right,left=edges
                d.update(road_width_m=left-right,left_clearance_m=left-hi[1],right_clearance_m=lo[1]-right,
                         left_edge_m=left,right_edge_m=right)
            detections.append(d)
    return detections


def lattice_obstacles(detections,T_map_base,padding=.15):
    """Convert observed cone extents into the same map/SI contract as lattice."""
    from left_lattice import Obstacle
    result=[]
    yaw=math.atan2(T_map_base[1,0],T_map_base[0,0])
    for i,d in enumerate(detections):
        center=transform_points(np.array([d['center_base_m']]),T_map_base)[0]
        length,width=d['extent_m'][:2]
        result.append(Obstacle(float(center[0]),float(center[1]),float(length+2*padding),
                               float(width+2*padding),yaw,id=-20000-i))
    return result
