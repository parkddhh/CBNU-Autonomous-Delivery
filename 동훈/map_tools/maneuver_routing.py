"""Directed routing through an explicit stop/gear itinerary, never a flat reverse edge."""
from pathlib import Path
import hashlib
import sys
sys.path.append(str(Path(__file__).resolve().parents[1]/'tools'))
from mgeo_routing import Router,length
from maneuver_geometry import load_preview

class ManeuverRouter(Router):
    def __init__(self,links,artifact):
        super().__init__(links);self.artifact=Path(artifact)
        self.maneuver=load_preview(self.artifact,links)
    def plan_from_match(self,start,goal):
        # Keep the heading-selected origin used by the return planner.
        result=self.plan((start['x'],start['y']),goal)
        if result['start']['link_id']!=start['link_id']:
            raise ValueError('Origin lane changed during signed routing')
        return result

    def plan(self,start_xy,goal,max_snap=20.):
        try:return super().plan(start_xy,goal,max_snap)
        except ValueError as error:
            if 'No directed route' not in str(error):raise
            original=error
        m=self.maneuver
        if m is None:raise original
        prefix=super().plan(start_xy,m['source_match'],max_snap)
        target=m['target_match']
        suffix=super().plan((target['x'],target['y']),goal,max_snap)
        legs=[]
        if prefix['length_m']>.2:legs.append(dict(kind='road',direction='forward',points=prefix['points'],link_ids=prefix['link_ids']))
        artifact_hash=hashlib.sha256(self.artifact.read_bytes()).hexdigest()
        for i,s in enumerate(m['segments']):
            legs.append(dict(kind='maneuver',direction=s['direction'],points=s['points'],
                             maneuver_index=i,maneuver_artifact_sha256=artifact_hash,
                             link_ids=['SIGNED_MANEUVER_'+str(i)]))
        if suffix['length_m']>.2:legs.append(dict(kind='road',direction='forward',points=suffix['points'],link_ids=suffix['link_ids']))
        display=[]
        for leg in legs:display.extend(leg['points'])
        result=dict(prefix)
        result.update(goal=goal,points=legs[0]['points'],legs=legs,
                      display_points=display,link_ids=[key for l in legs for key in l['link_ids']],
                      length_m=sum(length(l['points']) for l in legs),requires_maneuver=True,
                      maneuver_artifact_sha256=artifact_hash)
        return result
