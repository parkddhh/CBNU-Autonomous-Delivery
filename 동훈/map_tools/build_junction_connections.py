#!/usr/bin/env python3
"""Build explicit directed, tangent-matched junction curves over the campus map.

Existing road geometry is split at junction perimeters and at two internal
return areas. Directed curves connect both campus lanes without outside exits.
"""
import hashlib
import json
import math
from pathlib import Path
import sys
import numpy as np
from scipy.optimize import differential_evolution

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from mgeo_routing import Router, load_links, length
from junction_geometry import bounded_turn

MAP = HERE.parent/'map_data/chungbuk_uni'
JUNCTIONS = [('practice', (-45., 493.), 24.),
             ('business', (45., 600.), 24.),
             ('library', (175., 339.), 25.),
             ('medical', (280., 270.), 35.),
             ('rotc', (385., 385.), 35.)]
LIMIT = math.tan(.45)/2.7
# Operator photo 2, GPS (35.672596,42.955702), projected onto southbound LINK87.
SOUTH_RETURN_Y = 42.87692132268157


def fingerprint(links):
    return hashlib.sha256(json.dumps(links, sort_keys=True).encode()).hexdigest()


def partition(link, center, radius, junction):
    """Split exactly at circle crossings; preserve all original samples."""
    points = link['points']
    parts, entries, exits = [], [], []
    current = [points[0]]
    source = link['from_node_idx']
    crossing = 0
    for a, b in zip(points, points[1:]):
        a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
        v, w = b[:2]-a[:2], a[:2]-center
        aa, bb, cc = v@v, 2*(w@v), w@w-radius**2
        roots = []
        if aa > 1e-12 and bb*bb-4*aa*cc > 1e-10:
            disc = math.sqrt(bb*bb-4*aa*cc)
            roots = sorted(t for t in [(-bb-disc)/(2*aa), (-bb+disc)/(2*aa)] if 1e-8 < t <= 1.+1e-8)
        for t in roots:
            t = min(t, 1.)
            point = (a+t*(b-a)).tolist()
            node = f'J_{junction}_{link["idx"]}_{crossing}'
            crossing += 1
            if math.dist(current[-1], point) > 1e-8:
                current.append(point)
            part = dict(link, idx=link['idx'] if not parts else f'{link["idx"]}__{junction}_{len(parts)}',
                        from_node_idx=source, to_node_idx=node, points=current)
            parts.append(part)
            tangent = v / np.linalg.norm(v)
            record = dict(node=node, point=point, tangent=tangent.tolist(), road=link['idx'])
            (entries if (np.asarray(point[:2])-center)@v < 0 else exits).append(record)
            source, current = node, [point]
        if math.dist(current[-1], b) > 1e-8:
            current.append(b.tolist())
    if not parts:
        return [link], [], []
    if len(current) < 2:
        # A boundary exactly on an original endpoint keeps that endpoint's ID.
        last = parts[-1]
        old = last['to_node_idx']
        last['to_node_idx'] = link['to_node_idx']
        for record in entries+exits:
            if record['node'] == old:
                record['node'] = link['to_node_idx']
    else:
        parts.append(dict(link, idx=f'{link["idx"]}__{junction}_{len(parts)}',
                          from_node_idx=source, points=current))
    return parts, entries, exits


def curve(a, b, center, radius):
    p, q = np.array(a['point'][:2]), np.array(b['point'][:2])
    u, v = np.array(a['tangent']), np.array(b['tangent'])
    if u@v < math.cos(math.radians(150)) or np.linalg.norm(p-q) < 5:
        return None
    t = np.linspace(0., 1., 301)[:, None]
    def evaluate(handles, detail=False):
        h0, h1 = handles
        c = np.array([p, p+h0*u, p+2*h0*u, q-2*h1*v, q-h1*v, q])
        pts = sum(math.comb(5,i)*(1-t)**(5-i)*t**i*c[i] for i in range(6))
        dc, ddc = 5*np.diff(c, axis=0), 20*np.diff(c, n=2, axis=0)
        d1 = sum(math.comb(4,i)*(1-t)**(4-i)*t**i*dc[i] for i in range(5))
        d2 = sum(math.comb(3,i)*(1-t)**(3-i)*t**i*ddc[i] for i in range(4))
        speeds = np.linalg.norm(d1, axis=1)
        k = abs(d1[:,0]*d2[:,1]-d1[:,1]*d2[:,0])/np.maximum(speeds**3,1e-12)
        overflow = max(0., float(np.linalg.norm(pts-center,axis=1).max())-radius-.02)
        cost = float(k.max()) + overflow*100 + max(0., .1-float(speeds.min()))*100
        if detail:
            return c, float(k.max()), overflow, float(speeds.min())
        return cost
    distance = np.linalg.norm(q-p)
    fit = differential_evolution(evaluate,[(distance*.08,distance*.5)]*2,seed=3,popsize=8,maxiter=90,tol=1e-6)
    controls, peak, overflow, speed = evaluate(fit.x, True)
    if peak > LIMIT*.98 or overflow > 1e-6 or speed < .1:
        raise ValueError(f'Curve outside geometric bounds: {a["road"]} -> {b["road"]}, k={peak:.4f}')
    # Samples are comfortably below the planner's 0.25 m reference spacing.
    t = np.linspace(0.,1.,max(401,math.ceil(5*np.linalg.norm(np.diff(controls,axis=0),axis=1).max()/.20)+1))[:,None]
    pts = sum(math.comb(5,i)*(1-t)**(5-i)*t**i*controls[i] for i in range(6))
    zs = np.linspace(a['point'][2], b['point'][2],len(pts))
    points = [[float(x),float(y),float(z)] for (x,y),z in zip(pts,zs)]
    points[0],points[-1] = a['point'],b['point']
    return points, peak, controls.tolist()


def front_axle_gate(point,tangent,node):
    u=np.asarray(tangent,dtype=float);u=u/np.linalg.norm(u)
    # 기존 주행 모형의 GNSS 전방.942m/축간2.7m를 사용한다. 앞축 대칭/윤거는 모형 가정이다.
    return dict(point=list(point[:2]),tangent=u.tolist(),node=node,
                gps_to_front_axle_m=2.7/2-.942,half_track_m=.8,clearance_m=.5,
                source='MGeo_on_stop_line_node',paint_position_verified=False,
                axle_geometry_verified=False)


def practice_stopline_turn(links,a,b):
    # 큰 조기 회전 곡선 대신 실제 차로의 정지선 끝 노드까지 접근하고 그 지점부터 회전한다.
    nodes={n['idx']:n for n in json.loads((MAP/'node_set.json').read_text())}
    incoming=next(l for l in links if l['idx'].startswith('LINK106') and
                  nodes.get(l['to_node_idx'],{}).get('on_stop_line'))
    p=incoming['points'][-1];previous=incoming['points'][-2]
    u=np.asarray(p[:2])-previous[:2];u=u/np.linalg.norm(u)
    # 앞바퀴 통과 후에도 짧은 직진 여유를 두어 회전 선행 추종이 흰선 앞으로 당겨지지 않게 한다.
    start=[p[0]+1.5*u[0],p[1]+1.5*u[1],p[2]]
    begin=dict(point=start,tangent=u.tolist(),road=incoming['idx'])
    center=(np.asarray(p[:2])+b['point'][:2])/2
    points,peak,details=bounded_turn(begin,b,center,25.)
    prefix=[[p[0]+1.5*u[0]*i/10,p[1]+1.5*u[1]*i/10,p[2]] for i in range(11)]
    points=prefix+points[1:]
    if details['method']!='CSC' or length(points)>30.:
        raise ValueError('정지선 이후에 정상적인 교차로 회전 곡선을 생성하지 못했습니다.')
    return dict(idx='JUNCTION_practice_stopline_00',from_node_idx=incoming['to_node_idx'],to_node_idx=b['node'],
        points=points,custom_connection=True,junction='practice',incoming_road=a['road'],outgoing_road=b['road'],
        max_curvature=peak,geometry=details,stopline_node=incoming['to_node_idx'],
        turn_start_xy=start[:2],straight_after_stopline_m=1.5,
        front_axle_gate=front_axle_gate(p,u,incoming['to_node_idx']),speed_limit_kmh=6.5,slow_approach_m=10.,
        status='geometry_checked_surface_and_cone_clearance_pending')


def business_inside_turn(links,a,b):
    # 정지선 부근에서 바로 반대 차로를 가로지르는 곡선 대신 진입 차로를10m 더 따라간다.
    # 실제 노란선 끝/연석 경계는 지도에 없어 현장 좌표 확인 전까지 물리적 여유는 미검증이다.
    nodes={n['idx']:n for n in json.loads((MAP/'node_set.json').read_text())}
    source=next(r for r in links if r['idx']=='LINK70__business_1')
    stop=nodes['NODE138']['point']
    remaining=max(1.,10.-math.dist(stop[:2],source['points'][0][:2]))
    consumed=0.
    for i,(p,q) in enumerate(zip(source['points'],source['points'][1:])):
        d=math.dist(p[:2],q[:2])
        if consumed+d>=remaining:
            f=(remaining-consumed)/d;join=[p[k]+(q[k]-p[k])*f for k in range(3)]
            node='J_business_inside_left_turn'
            head=dict(source,to_node_idx=node,points=source['points'][:i+1]+[join])
            tail=dict(source,idx='LINK70__business_inside_continue',from_node_idx=node,points=[join]+source['points'][i+1:])
            at=links.index(source);links[at:at+1]=[head,tail]
            u=(np.asarray(q[:2])-p[:2])/d
            break
        consumed+=d
    else:raise ValueError('정지선 이후 직진 진입 구간이 부족합니다.')
    outgoing=next(r for r in links if r['idx']=='LINK104')
    end=outgoing['points'][0];next_point=outgoing['points'][1]
    v=np.asarray(next_point[:2])-end[:2];v=v/np.linalg.norm(v)
    origin=dict(point=join,tangent=u.tolist(),road='LINK70')
    target=dict(point=end,tangent=v.tolist(),road='LINK104')
    center=(np.asarray(join[:2])+end[:2])/2
    points,peak,details=bounded_turn(origin,target,center,24.)
    if details['method']!='CSC' or length(points)>45.:raise ValueError('교차로 안쪽 좌회전 생성 실패')
    return dict(idx='JUNCTION_business_inside_00',from_node_idx=node,to_node_idx=outgoing['from_node_idx'],
        points=points,custom_connection=True,junction='business',incoming_road='LINK70',outgoing_road='LINK104',
        max_curvature=peak,geometry=details,stopline_node='NODE138',straight_after_stopline_m=10.,
        front_axle_gate=front_axle_gate(stop,np.asarray(head['points'][1][:2])-np.asarray(head['points'][0][:2]),'NODE138'),
        speed_limit_kmh=6.5,slow_approach_m=15.,
        status='geometry_checked_yellow_line_and_surface_clearance_pending')


def cut_at_y(links, link_id, y, area):
    """Insert an exact shared node without moving or reversing a road sample."""
    road = next(l for l in links if l['idx'] == link_id)
    for i, (a, b) in enumerate(zip(road['points'], road['points'][1:])):
        if min(a[1], b[1]) < y < max(a[1], b[1]):
            fraction = (y-a[1])/(b[1]-a[1])
            point = [a[k]+fraction*(b[k]-a[k]) for k in range(3)]
            tangent = np.array(b[:2])-a[:2]
            tangent /= np.linalg.norm(tangent)
            node = f'RETURN_{area}_{link_id}'
            prefix = dict(road, to_node_idx=node, points=road['points'][:i+1]+[point])
            suffix = dict(road, idx=f'{link_id}__return_{area}', from_node_idx=node,
                          points=[point]+road['points'][i+1:])
            at = links.index(road)
            links[at:at+1] = [prefix, suffix]
            return dict(node=node, point=point, tangent=tangent.tolist(), road=link_id)
    raise ValueError(f'No interior crossing of y={y} on {link_id}')


def add_campus_returns(links):
    """Return before campus road boundaries, beyond all saved building fronts.

    Both northern outgoing lanes return to an incoming lane at y=740. The
    southern roads retain their split IDs for the saved manual return join,
    but have no turnaround: the operator confirmed no physical turning space.
    """
    records = []
    for area, sources, target, y in [
            ('north', ['LINK74', 'LN000009'], 'LINK110', 740.),
            ('south', ['LINK87'], 'LINK94', SOUTH_RETURN_Y)]:
        incoming = [cut_at_y(links, source, y, area) for source in sources]
        outgoing = cut_at_y(links, target, y, area)
        curve_ids = []
        if area=='south':
            # Operator confirmed this turnaround is physically impossible.
            # Keep the road split IDs used by the saved manual return join.
            records.append(dict(area=area,y=y,curve_ids=[],enabled=False,
                                note='Removed: operator confirmed no physical U-turn space; reversing is not implemented'))
            continue
        for index, entry in enumerate(incoming):
            center = (np.array(entry['point'][:2])+outgoing['point'][:2])/2
            points, peak, details = bounded_turn(entry, outgoing, center, 30.)
            if peak > LIMIT:
                raise ValueError('Campus return exceeds controller steering limit')
            idx = f'CAMPUS_RETURN_{area}_{index}'
            links.append(dict(idx=idx, from_node_idx=entry['node'], to_node_idx=outgoing['node'],
                              points=points, custom_connection=True, campus_return=True,
                              lazy_init=area=='north',
                              disabled_reason='Observed kerb collision on narrow northern return; use junction detour' if area=='north' else None,
                              incoming_road=entry['road'], outgoing_road=target,
                              area=area, max_curvature=peak, geometry=details,
                              status='disabled_after_kerb_collision' if area=='north' else 'geometry_checked_not_drive_validated'))
            curve_ids.append(idx)
        records.append(dict(area=area, y=y, curve_ids=curve_ids,
                            note='Interior return; road surface clearance requires simulator validation'))
    return records


def build(base):
    links = base
    records = []
    for name, center, radius in JUNCTIONS:
        result, entries, exits = [], [], []
        for road in links:
            parts, incoming, outgoing = partition(road,np.array(center),radius,name)
            result.extend(parts);entries.extend(incoming);exits.extend(outgoing)
        router = Router(result)
        count = 0
        native_turns = []
        for a in entries:
            for b in exits:
                try:
                    existing = router.node_route(a['node'],b['node'])
                    if sum(length(router.links[key]['points']) for key in existing) < radius*3:
                        # Prefer native directed turns at every intersection.
                        # Lower-curvature shortcuts can leave the real roadway;
                        # a turning angle is no justification for replacing it.
                        if np.dot(a['tangent'], b['tangent']) <= math.cos(math.radians(15)):
                            native_turns.append(dict(incoming_road=a['road'],outgoing_road=b['road'],
                                                     from_node_idx=a['node'],to_node_idx=b['node'],
                                                     link_ids=existing))
                        continue
                except ValueError:
                    pass
                if name=='business' and a['road']=='LINK70' and b['road']=='LINK104':
                    result.append(business_inside_turn(result,a,b));count+=1
                    continue
                if name=='practice' and a['road']=='LINK106' and b['road']=='LINK49':
                    result.append(practice_stopline_turn(result,a,b));count+=1
                    continue
                fitted = curve(a,b,np.array(center),radius)
                if fitted is None:
                    continue
                points, peak, controls = fitted
                idx = f'JUNCTION_{name}_{count:02d}'
                result.append(dict(idx=idx,from_node_idx=a['node'],to_node_idx=b['node'],points=points,
                                   custom_connection=True,junction=name,incoming_road=a['road'],outgoing_road=b['road'],
                                   max_curvature=peak,control_points=controls,
                                   status='geometry_checked_not_drive_validated'))
                count += 1
        links = result
        records.append(dict(name=name,center=center,radius_m=radius,curves=count,
                            incoming=[p['road'] for p in entries],outgoing=[p['road'] for p in exits],
                            retained_native_turns=native_turns))
        print(name,count,'curves',flush=True)
    returns = add_campus_returns(links)
    return dict(version=1,base_sha256=fingerprint(base),junctions=records,links=links,
                campus_returns=returns,
                campus_contract=dict(goal_count=15, building_neighborhood_m=35.,
                    outside_links=['LINK74__return_north','LINK75','LN000009__return_north',
                                   'LN000013','LINK87__return_south','LINK74','LN000009','CUSTOM_LINK73_CONTINUE']),
                note='Five junctions plus internal campus returns. No outside boundary turnarounds. Road edges and live driving not validated.')


if __name__ == '__main__':
    # Read the original+custom map, never use a previously generated overlay.
    base = json.loads((MAP/'link_set.json').read_text())
    custom = json.loads((MAP/'custom_link_set.json').read_text())
    replaced = {x['replaces_link_id'] for x in custom if x.get('replaces_link_id')}
    base = [x for x in base if x['idx'] not in replaced]+custom
    record = build(base)
    output = HERE.parent/'routes/junction_connections.json'
    output.write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    print('SAVED', output)
