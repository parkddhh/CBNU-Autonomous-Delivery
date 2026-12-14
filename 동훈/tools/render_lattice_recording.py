#!/usr/bin/env python3
"""Render actual retained route/vehicle/objects; never fabricate avoidance paths."""
import argparse,json,math,os
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon

p=argparse.ArgumentParser(description=__doc__);p.add_argument('events');p.add_argument('--output',required=True);a=p.parse_args()
latest={};deferred={}
with open(a.events,'rb') as f:
    f.seek(max(0,os.fstat(f.fileno()).st_size-32*1024*1024))
    if f.tell():f.readline()
    for line in f:
        if b'"topic": "/global_path"' in line:deferred['/global_path']=line;continue
        if b'"topic": "/local_path"' in line:deferred['/local_path']=line;continue
        if not any(t in line[:180] for t in (b'"/gps/map_pose"',b'"/ego_vehicle_status"',b'"/object_status"',b'"/lattice/status"',b'"/sensor_road/status"')):continue
        d=json.loads(line);latest[d['topic']]=d['msg']
for k,line in deferred.items():latest[k]=json.loads(line)['msg']
gps=latest['/gps/map_pose']['pose']['position'];ego=latest['/ego_vehicle_status'];yaw=math.radians(ego['heading']);x,y=gps['x'],gps['y']
fig,ax=plt.subplots(figsize=(10,7));fig.patch.set_facecolor('#141e28');ax.set_facecolor('#141e28')
for topic,color,label in (('/global_path','#ffe366','Actual GPS reference'),('/local_path','#30ed85','Actual published local path')):
    points=[p['pose']['position'] for p in latest.get(topic,{}).get('poses',[])]
    if points:ax.plot([p['x'] for p in points],[p['y'] for p in points],color=color,lw=2,label=label)
cs,sn=math.cos(yaw),math.sin(yaw);corners=[(x+cs*u-sn*v,y+sn*u+cs*v) for u,v in ((2.4,.95),(-2.4,.95),(-2.4,-.95),(2.4,-.95))]
ax.add_patch(Polygon(corners,color='#30ed85',alpha=.8,label='Vehicle (GPS-centred display)'))
for o in latest['/object_status']['obstacle_list']:
    ox,oy=o['position']['x'],o['position']['y'];ax.scatter(ox,oy,c='#ff7547',marker='^',s=130)
    ax.annotate(f'{o["name"]} ID {o["unique_id"]}',(ox,oy),xytext=(5,8),textcoords='offset points',color='white')
state=latest['/lattice/status']['data'];ax.set_title('ACTUAL RECORDED STATE: '+state.split(':')[0],color='white')
local=latest.get('/local_path',{}).get('poses',[])
if not local:ax.text(.02,.03,'No avoidance path was generated.\nMeasured road geometry was rejected.',transform=ax.transAxes,color='#ff8a80',fontsize=12)
ax.set_xlim(x-18,x+22);ax.set_ylim(y-20,y+20);ax.set_aspect('equal');ax.grid(alpha=.2);ax.tick_params(colors='white');ax.set_xlabel('Map x (m)',color='white');ax.set_ylabel('Map y (m)',color='white')
ax.legend(loc='upper right');fig.tight_layout();fig.savefig(a.output,dpi=150);plt.close(fig)
print(json.dumps(dict(gps=[x,y],state=state,local_path_points=len(local),image=a.output)))
