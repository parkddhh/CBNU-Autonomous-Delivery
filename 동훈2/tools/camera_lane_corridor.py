"""Measured two-lane marking envelope, separate from kerb/ground extraction.

Yellow denotes the centre marking only under an explicit two-way-lane contract.
Both white bounds must be observed: one lane is never mirrored into another.
The envelope is an inward bound on lane space, not a detected pavement edge.
"""
from dataclasses import dataclass
import math
import cv2
import numpy as np
from curve_lane_detector import trace_curves
from sensor_road_geometry import project_pixels,transform_points,ObservedArea


@dataclass
class LaneConfig:
    history_s: float = 15.
    uncertainty_m: float = .2
    minimum_span_m: float = 8.
    max_sample_gap_m: float = 3.
    max_projection_m: float = 35.
    max_lateral_gradient: float = .25


class LaneObservedArea(ObservedArea):
    def minimum_lane_offset(self,stations,width,margin,tracking_left):
        # At the hold section the body centre crosses the centre marking by
        # the configured margin. Entry/return may straddle the traversable paint;
        # outer bounds still check the entire rotated body plus safety margin.
        sample,center=self.center_profile
        if min(stations)<sample[0] or max(stations)>sample[-1]:
            raise ValueError('Opposing lane position unobserved at obstacle group')
        return float(np.max(np.interp(stations,sample,center)))+margin+tracking_left


def calibrated_ipm_plane(config):
    """Independent IPM uses a separately verified camera-to-road calibration.

    A failed live ground fit is never itself evidence that this prior is valid.
    """
    if config.get('verified') is not True or not config.get('evidence'):
        raise ValueError('Independent camera IPM calibration is unverified')
    normal=np.asarray(config.get('normal_base'),dtype=float)
    offset=float(config.get('offset_m',float('nan')))
    height_error=float(config.get('height_uncertainty_m',float('nan')))
    angle_error=float(config.get('angle_uncertainty_deg',float('nan')))
    if normal.shape!=(3,) or not np.isfinite(normal).all() or not math.isfinite(offset) or abs(np.linalg.norm(normal)-1)>.001:
        raise ValueError('Invalid independent IPM plane')
    if not 0<=height_error<=.1 or not 0<=angle_error<=1. or normal[2]<.98:
        raise ValueError('Independent IPM calibration uncertainty exceeds trial limits')
    return (normal,offset),height_error,math.radians(angle_error)


def marking_observations(frame,K,D,T_base_optical,plane,max_range=35.):
    """Keep multiple colour-specific curves, including the opposing-lane bound."""
    height,width=frame.shape[:2];hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV)
    top,bottom=int(height*.53),int(height*.84)
    roi=np.zeros((height,width),np.uint8)
    cv2.fillPoly(roi,[np.array([[0,bottom],[int(width*.18),top],[int(width*.82),top],[width-1,bottom]],np.int32)],255)
    masks={'yellow':cv2.inRange(hsv,(15,70,80),(40,255,255)),
           'white':cv2.inRange(hsv,(0,0,200),(179,65,255))}
    result=[]
    for color,mask in masks.items():
        mask=cv2.bitwise_and(cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8)),roi)
        for curve in trace_curves(mask,top,bottom,require_measurement=False):
            # The tracker samples every few image rows. At the horizon that
            # sampling alone can look like metre-scale observation holes.
            # Recover actual mask hits at EACH row; never densify a polynomial
            # across missing paint or extrapolate past its measured support.
            pixels=[]
            for yy in range(math.ceil(curve['low']*height),math.floor(curve['high']*height)+1):
                xx=int(round(np.polyval(curve['coeff'],yy/height)))
                lo,hi=max(0,xx-3),min(width,xx+4)
                if lo>=hi:continue
                hits=np.flatnonzero(mask[yy,lo:hi])+lo
                if len(hits):pixels.append((float(hits[np.argmin(abs(hits-xx))]),float(yy)))
            if len(pixels)<5:continue
            points=project_pixels(pixels,K,D,T_base_optical,plane)
            points=points[np.isfinite(points).all(axis=1)&(points[:,0]>0)&(points[:,0]<=max_range)]
            if len(points)>=5 and np.ptp(points[:,0])>=3.:
                result.append(dict(color=color,points=points[np.argsort(points[:,0])],score=curve['score']))
    distinct=[]
    for candidate in sorted(result,key=lambda row:np.ptp(row['points'][:,0]),reverse=True):
        duplicate=False
        for other in distinct:
            if candidate['color']!=other['color']:continue
            p,q=candidate['points'],other['points']
            lo,hi=max(p[0,0],q[0,0]),min(p[-1,0],q[-1,0])
            if hi-lo<2.:continue
            xx=np.linspace(lo,hi,10)
            if np.max(abs(np.interp(xx,p[:,0],p[:,1])-np.interp(xx,q[:,0],q[:,1])))<.4:
                duplicate=True;break
        if not duplicate:distinct.append(candidate)
    return distinct


class LaneCorridorEstimator:
    def __init__(self,config=None):
        self.cfg=config or LaneConfig();self.history=[];self.last_pose=None;self.last_stamp=None;self.reference=None

    def observe(self,observations,T_map_base,reference,stamp,projection_error=None):
        """History stores actual marking observations in world coordinates only."""
        pose=T_map_base[:2,3]
        if self.reference is not reference or (self.last_stamp is not None and (stamp<self.last_stamp or stamp-self.last_stamp>self.cfg.history_s)) or (self.last_pose is not None and np.linalg.norm(pose-self.last_pose)>5.):
            self.history=[]
        self.reference=reference;self.last_pose=pose.copy();self.last_stamp=stamp
        self.history=[row for row in self.history if 0<=stamp-row[0]<=self.cfg.history_s]
        for observation in observations:
            points=observation['points'];world=transform_points(points,T_map_base)
            errors=np.zeros(len(points)) if projection_error is None else projection_error(points)
            rows=np.array([(reference.project(*point[:2],None)[0:2]+(float(error),)) for point,error in zip(world,errors)])
            self.history.append((stamp,observation['color'],world,np.asarray(errors),rows))
        # Bounded memory even with stationary cameras and duplicate arrivals.
        self.history=self.history[-300:]

    def profiles(self,reference,station):
        profiles={'yellow':[],'white':[]}
        for _,color,_,_,cached in self.history:
            rows=cached[(cached[:,0]>=station-10)&(cached[:,0]<=station+70)&(abs(cached[:,1])<12)]
            if len(rows)>=5:profiles[color].append(rows)
        # Merge repeated frames and double-painted lines by their lateral track.
        tracks={'yellow':[],'white':[]}
        for color,items in profiles.items():
            for rows in sorted(items,key=lambda p:float(np.median(p[:,1]))):
                key=float(np.median(rows[:,1]))
                # Keep chunks and a fixed track anchor. Recomputing medians of
                # ever-growing arrays at every merge was quadratic in history.
                match=next((track for track in tracks[color] if abs(track['anchor']-key)<.45),None)
                if match is None:tracks[color].append(dict(anchor=key,parts=[rows]))
                else:match['parts'].append(rows)
        result={'yellow':[],'white':[]}
        for color,items in tracks.items():
            for track in items:
                rows=np.vstack(track['parts'])
                bins=np.floor(rows[:,0]/.5).astype(int)
                binned=np.array([[np.median(rows[bins==b,0]),np.median(rows[bins==b,1]),np.max(rows[bins==b,2])] for b in np.unique(bins)])
                binned=binned[np.argsort(binned[:,0])]
                if len(binned)<5 or np.ptp(binned[:,0])<self.cfg.minimum_span_m:continue
                # Double centre paint and transverse bump markings can share
                # pixels near the horizon. Fit only a well-supported metric
                # track and discard outliers before evaluating its continuity.
                u=binned[:,0]-binned[0,0];good=np.ones(len(binned),dtype=bool)
                for _ in range(3):
                    if good.sum()<5:break
                    coeff=np.polyfit(u[good],binned[good,1],2)
                    good=abs(np.polyval(coeff,u)-binned[:,1])<.2
                if good.sum()<5 or good.mean()<.75:continue
                binned=binned[good];u=u[good]
                if np.ptp(binned[:,0])<self.cfg.minimum_span_m:continue
                binned[:,1]=np.polyval(np.polyfit(u,binned[:,1],2),u)
                gradient=np.diff(binned[:,1])/np.maximum(.01,np.diff(binned[:,0]))
                if np.max(abs(gradient))>self.cfg.max_lateral_gradient:continue
                result[color].append(binned)
        return result

    def corridor(self,reference,station,occupied_world,contract,required_right_clearance=0.):
        if contract.get('two_way_single_lane_each_direction') is not True or contract.get('centerline_crossing_authorized') is not True:
            raise ValueError('Two-way lane topology / centreline crossing contract unavailable')
        profiles=self.profiles(reference,station)
        centers=[p for p in profiles['yellow'] if np.median(p[:,1])>.3]
        right=[p for p in profiles['white'] if np.median(p[:,1])<-max(.3,required_right_clearance)]
        if not centers or not right:raise ValueError('Camera current-lane right bound / centre marking unavailable')
        # Nearest yellow above the Global Path and nearest white below it.
        center=min(centers,key=lambda p:np.median(p[:,1]));r=max(right,key=lambda p:np.median(p[:,1]))
        opposing=[p for p in profiles['white'] if np.median(p[:,1])>np.median(center[:,1])+.5]
        if not opposing:raise ValueError('Opposing lane outer marking unobserved; lane width is not mirrored')
        left=min(opposing,key=lambda p:np.median(p[:,1]))
        start=max(p[0,0] for p in (r,center,left));end=min(p[-1,0] for p in (r,center,left))
        if end-start<self.cfg.minimum_span_m:raise ValueError('Three lane markings have insufficient common observed span')
        sample=np.arange(start,end+.001,.5)
        # No interpolation through a long dashed/occluded gap or beyond history.
        for profile in (r,center,left):
            relevant=profile[(profile[:,0]>=start-.5)&(profile[:,0]<=end+.5)]
            if len(relevant)<2 or np.max(np.diff(relevant[:,0]))>self.cfg.max_sample_gap_m:
                raise ValueError('Lane marking longitudinal observation gap')
        rd,cd,ld=[np.interp(sample,p[:,0],p[:,1]) for p in (r,center,left)]
        for width in (cd-rd,ld-cd):
            if np.any(width<2.) or np.any(width>6.) or np.ptp(width)>1.2:
                raise ValueError('Observed lane widths / topology inconsistent')
        re=np.interp(sample,r[:,0],r[:,2])+self.cfg.uncertainty_m
        le=np.interp(sample,left[:,0],left[:,2])+self.cfg.uncertainty_m
        def boundary(offsets):
            result=[]
            for s,d in zip(sample,offsets):
                p,yaw=reference.at(float(s));result.append((p[0]-math.sin(yaw)*d,p[1]+math.cos(yaw)*d))
            return result
        rb,lb=boundary(rd+re),boundary(ld-le)
        area=LaneObservedArea(rb+lb[::-1],occupied_world,'camera/IPM observed current + opposing lane marking envelope (not pavement edge)')
        # The centre marking's projection error also raises the crossing target;
        # eroding only the two outer bounds would overstate crossing clearance.
        ce=np.interp(sample,center[:,0],center[:,2])+self.cfg.uncertainty_m
        area.center_profile=(sample,cd+ce)
        metrics=dict(road_model='camera_lane_ipm',observed_start_s=float(start),observed_end_s=float(end),
                     min_width_m=float(np.min(ld-le-rd-re)),max_width_m=float(np.max(ld-le-rd-re)),
                     current_lane_width_m=float(np.median(cd-rd)),opposing_lane_width_m=float(np.median(ld-cd)),
                     centerline_crossing_authorized=True,marking_history_frames=len(self.history),
                     centerline_points=boundary(cd),boundary_semantics='lane marking envelope; not detected pavement edge')
        return area,metrics
