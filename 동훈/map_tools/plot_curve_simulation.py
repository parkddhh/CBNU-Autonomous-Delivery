#!/usr/bin/env python3
"""Render the saved model traces; does not depict verified pavement or terrain."""
import json
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

ROOT=Path(__file__).resolve().parents[1]


def main():
    current=json.loads((ROOT/'routes/junction_connections.json').read_text())
    old=json.loads((ROOT/'backups/library_stop_fix/junction_connections.json').read_text())
    report=json.loads((ROOT/'validation/curve_simulation.json').read_text())
    assert report['complete'], 'Wait for the full simulation sweep'
    plots=[(j['name'],j['center'],j['radius_m']+10) for j in current['junctions']]
    for key in ['CAMPUS_RETURN_north','CAMPUS_RETURN_south','CUSTOM_LEFT']:
        points=np.array([p[:2] for r in current['links'] if r['idx'].startswith(key) for p in r['points']])
        lower,upper=points.min(axis=0),points.max(axis=0)
        plots.append((key,(lower+upper)/2,float((upper-lower).max()/2+8)))
    fig,axes=plt.subplots(2,4,figsize=(20,10))
    for ax,(name,center,radius) in zip(axes.flat,plots):
        for record,color,width,style in [(current,'#bbbbbb',1.,'-'),(old,'#e7963a',1.2,'--'),(current,'#286cc4',1.4,'-')]:
            for road in record['links']:
                is_curve=bool(road.get('custom_connection'))
                if (color=='#bbbbbb')==is_curve:continue
                p=np.array(road['points'])[:,:2]
                if (abs(p[:,0]-center[0]).min()>radius or abs(p[:,1]-center[1]).min()>radius):continue
                ax.plot(p[:,0],p[:,1],color=color,lw=width,ls=style)
        for result in report['results']:
            if result['profile']['name']!='nominal':continue
            trace=json.loads(Path(result['trace_file']).read_text())['trace']
            xy=np.array([[v['gps_x'],v['gps_y']] for v in trace])
            if len(xy):ax.plot(xy[:,0],xy[:,1],color='#20844c',lw=.9,alpha=.8)
        ax.set_title(name)
        ax.set_xlim(center[0]-radius,center[0]+radius)
        ax.set_ylim(center[1]-radius,center[1]+radius)
        ax.set_aspect('equal');ax.grid(alpha=.2)
        ax.set_xlabel('map x (m)');ax.set_ylabel('map y (m)')
    fig.suptitle('Gray: original roads | Orange dashed: previous curves | Blue: retained additions | Green: model GPS traces\n'
                 'Uncalibrated bicycle model; road surface, kerbs and Unity collision meshes are not validated',fontsize=12)
    fig.tight_layout(rect=(0,0,1,.94))
    path=ROOT/'validation/curve_simulation_overview.png'
    fig.savefig(path,dpi=150);print(path)


if __name__=='__main__':main()
