#!/usr/bin/env python3
"""Check actual route geometry, directed reachability, and all saved goals offline."""
import json
import math
from pathlib import Path
from unittest.mock import patch
from collections import Counter
import numpy as np
from mgeo_routing import Router, load_links, nearest_road

ROOT=Path(__file__).resolve().parents[1]
MAP=ROOT/'map_data/chungbuk_uni'


def validate():
    links=load_links(MAP);router=Router(links)
    places=json.loads((ROOT/'recordings/saved_places.json').read_text())['places']
    goals=[nearest_road(links,p['x'],p['y']) for p in places]
    limit=math.tan(.45)/2.7
    curves=[l for l in links if not l.get('lazy_init') and (l.get('junction') or l.get('campus_return'))]
    for l in curves:
        pts=np.array(l['points'])[:,:2];u=np.diff(pts,axis=0)
        ab=np.linalg.norm(u,axis=1)
        assert min(ab)>1e-8 and max(ab)<.25,(l['idx'],'spacing')
        k=2*abs(u[:-1,0]*u[1:,1]-u[:-1,1]*u[1:,0])/(ab[:-1]*ab[1:]*np.linalg.norm(pts[2:]-pts[:-2],axis=1))
        assert k.max()<=limit,(l['idx'],'curvature',k.max())
        assert l['max_curvature']<=limit
        # All endpoints are connected exactly to retained directed road pieces.
        for key,endpoint,other in [('from_node_idx',pts[0],'to_node_idx'),('to_node_idx',pts[-1],'from_node_idx')]:
            adjacent=[a for a in links if a['idx']!=l['idx'] and a[other]==l[key]]
            assert adjacent
            assert any(math.dist(endpoint,(a['points'][-1] if key=='from_node_idx' else a['points'][0])[:2])<1e-7 for a in adjacent)
    failures=[];success=0;by_goal=Counter();tested_origins=0
    overlay=json.loads((MAP/'junction_connections.json').read_text())
    outside=set(overlay['campus_contract']['outside_links'])
    for road in links:
        if road.get('lazy_init'):continue
        if road['idx'] in outside:continue
        if len(road['points'])<2:continue
        for index in sorted(set([0,(len(road['points'])-2)//2,len(road['points'])-2])):
            a,b=road['points'][index:index+2]
            xy=[(a[k]+b[k])/2 for k in range(2)]
            start=nearest_road(links,*xy)
            tested_origins+=1
            # Use the real nearest-road result once per origin rather than 15 times.
            with patch('mgeo_routing.nearest_road',return_value=start):
                for place,goal in zip(places,goals):
                    try:
                        route=router.plan(xy,goal)
                        assert route['status']=='ok' and route['points']
                        assert math.dist(route['points'][0][:2],xy)<1e-6
                        assert math.dist(route['points'][-1][:2],[goal['x'],goal['y']])<1e-6
                        selected=[router.links[key] for key in route['link_ids']]
                        for first,last in zip(selected,selected[1:]):
                            assert first['to_node_idx']==last['from_node_idx']
                            assert math.dist(first['points'][-1][:2],last['points'][0][:2])<1e-6
                        success+=1;by_goal[place['name']]+=1
                    except ValueError as error:
                        failures.append(dict(origin_link=road['idx'],segment_index=index,goal=place['name'],reason=str(error)))
    # Reproduce the operator's precise screen location and target.
    tennis=goals[next(i for i,p in enumerate(places) if p['name']=='테니스장')]
    screen_route=router.plan((88.9,392.1),tennis)
    assert any(key.startswith('JUNCTION_') for key in screen_route['link_ids'])
    from common_entry_routing import EntryRouter
    entry=EntryRouter(router,ROOT/'routes/common_entry_prepared.json',MAP)
    for goal in goals:
        start=entry.entry['start']
        route=entry.plan([start['x'],start['y']],goal,heading_deg=start['heading_deg'],speed_mps=0.)
        assert route['entry_included']
    report=dict(curves=len(curves),junctions=sorted(set(l['junction'] for l in curves if l.get('junction'))),
                scope='Campus roads before internal returns; outside road pieces excluded',outside_links=sorted(outside),
                tested_origins=tested_origins,tested_routes=success+len(failures),success=success,
                all_15_from_all_origins=not failures,success_by_goal=dict(by_goal),failures=failures,
                screen_regression=dict(start=[88.9,392.1],goal='테니스장',link_ids=screen_route['link_ids'],length_m=screen_route['length_m']),
                common_entry_all_15=True,
                live_driving_validated=False)
    (ROOT/'validation/reachability.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ['failures','success_by_goal']},ensure_ascii=False,indent=2))
    print('Failure origin roads:',sorted(set(f['origin_link'] for f in failures)))
    print('Failures by goal:',dict(Counter(f['goal'] for f in failures)))
    return report


if __name__=='__main__':validate()
