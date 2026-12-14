"""Flat, vehicle-local RViz diagnostics. Display only; never supplies control."""
import math,textwrap
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker,MarkerArray


def debug_markers(stamp,x,y,heading,cfg,result,objects,area,metrics,reference=None):
    out=MarkerArray();clear=Marker();clear.action=Marker.DELETEALL;out.markers.append(clear)
    def marker(ns,kind):
        m=Marker();m.header.frame_id='map';m.header.stamp=stamp;m.ns=ns;m.id=len(out.markers)
        m.type=kind;m.pose.orientation.w=1.;m.color.a=1.;out.markers.append(m);return m
    def line(ns,points,color,width=.12):
        m=marker(ns,Marker.LINE_STRIP);m.scale.x=width;m.color.r,m.color.g,m.color.b=color
        m.points=[Point(x=float(p[0]),y=float(p[1]),z=.05) for p in points];return m
    def label(ns,xx,yy,text,color=(1.,1.,1.)):
        m=marker(ns,Marker.TEXT_VIEW_FACING);m.pose.position.x=float(xx);m.pose.position.y=float(yy)
        m.pose.position.z=.6;m.scale.z=.65;m.color.r,m.color.g,m.color.b=color;m.text=text;return m
    if reference is not None:
        station=reference.project(x,y,heading)[0]
        pts=[reference.at(min(reference.length,station-5+i*.5))[0] for i in range(161) if station-5+i*.5>=0]
        line('gps_reference',pts,(1.,.85,.15),.10)
    car=marker('actual_vehicle',Marker.CUBE);car.pose.position.x=float(x);car.pose.position.y=float(y);car.pose.position.z=.15
    car.pose.orientation.z=math.sin(heading/2);car.pose.orientation.w=math.cos(heading/2)
    car.scale.x=cfg.ego_length;car.scale.y=cfg.ego_width;car.scale.z=.2
    car.color.r=.15;car.color.g=.9;car.color.b=.45
    for o in objects:
        m=marker('obstacle',Marker.CUBE);m.pose.position.x=float(o.x);m.pose.position.y=float(o.y);m.pose.position.z=.2
        m.pose.orientation.z=math.sin(o.heading/2);m.pose.orientation.w=math.cos(o.heading/2)
        m.scale.x=o.length;m.scale.y=o.width;m.scale.z=.3;m.color.r=1.;m.color.g=.25
        label('obstacle_id',o.x,o.y+1.,f'Obstacle {o.id}',(1.,.4,.2))
    for i,c in enumerate(result.candidates):
        color=(.1,.8,1.) if c['valid'] else (1.,.15,.15)
        if not c.get('eligible',True):color=(.6,.6,.6)
        if c.get('selected') and c['valid']:color=(.1,1.,.2)
        line('candidate',c['points'],color,.22 if c.get('selected') else .10)
        if c['points']:
            p=c['points'][min(len(c['points'])-1,12+i*3)]
            label('candidate_reason',p[0],p[1],f'{i+1}: {c["offset"]:.2f}m {c["reason"]}',color)
    if result.points:
        line('selected_path',result.points,(.1,1.,.2),.28)
        # Show the body envelope along the path as well as its centreline.
        # These rectangles use the planner's GPS-to-body offset and margins.
        for i in range(0,len(result.points)-1,max(1,int(3./cfg.step))):
            p,q=result.points[i:i+2];yaw=math.atan2(q[1]-p[1],q[0]-p[0])
            cs,sn=math.cos(yaw),math.sin(yaw)
            bx=p[0]-cs*cfg.tracking_forward_m+sn*cfg.tracking_left_m
            by=p[1]-sn*cfg.tracking_forward_m-cs*cfg.tracking_left_m
            hl,hw=cfg.ego_length/2+cfg.margin,cfg.ego_width/2+cfg.margin
            corners=[(bx+cs*u-sn*v,by+sn*u+cs*v) for u,v in ((hl,hw),(-hl,hw),(-hl,-hw),(hl,-hw),(hl,hw))]
            envelope=line('selected_body_envelope',corners,(.1,1.,.2),.04);envelope.color.a=.4
    if area is not None:
        for poly in area.polygons:
            for ring in [poly['outer']]+poly.get('holes',[]):line('measured_road',list(ring)+[ring[0]],(.2,.6,1.),.16)
    if metrics and metrics.get('centerline_points'):
        line('crossable_center_marking',metrics['centerline_points'],(.9,.3,1.),.10)
    width='unavailable'
    if metrics and 'min_width_m' in metrics:width=f'{metrics["min_width_m"]:.2f}..{metrics["max_width_m"]:.2f}m'
    text=f'{result.state} | offset {result.offset:.2f}m | speed {result.speed_mps*3.6:.1f}km/h\nRoad width: {width}\n'
    text+=f'Candidates: {len(result.candidates)} | feasible: {sum(bool(c["valid"]) for c in result.candidates)}\n'
    if metrics and metrics.get('road_model')=='camera_lane_ipm':
        text+='Camera lane envelope (NOT pavement edge)\nIPM: '+metrics.get('ipm_plane_source','unknown')+'\n'
    selected=next((c for c in result.candidates if c.get('selected')),None)
    if selected and 'minimum_required_offset_m' in selected:
        text+=f'Minimum offset {selected["minimum_required_offset_m"]:.2f}m / available {selected["available_left_offset_m"]:.2f}m\n'
    text+='\n'.join(textwrap.wrap(result.reason,65))
    if not result.candidates and result.stop:text+='\nNO AVOIDANCE CANDIDATES GENERATED'
    label('planning_status',x+3.,y+6.,text)
    label('legend',x-5.,y-7.,'GREEN: selected path + body margin\nCYAN: feasible / RED: rejected / GREY: excluded\nYELLOW: GPS / BLUE: verified envelope\nPURPLE: crossable centre marking',(.8,.85,.9))
    return out
