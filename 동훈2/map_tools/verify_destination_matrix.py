#!/usr/bin/env python3
"""Independently verify full 225-case coverage, continuity, limits and provenance."""
import argparse
import csv
import gzip
import hashlib
import json
import math
from pathlib import Path
from mgeo_routing import Router,load_links,nearest_road
from common_entry_routing import EntryRouter

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--folder',type=Path,default=ROOT/'validation/matrix225')
    args=parser.parse_args();folder=args.folder
    summary=json.loads((folder/'summary.json').read_text())
    assert summary['complete'] and summary['completed']==225 and summary['passed']==225
    assert summary['failed']==0
    for name,digest in summary['source_sha256'].items():
        assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==digest,('Source changed',name)
    results=summary['results'];by_id={r['case_id']:r for r in results}
    map_dir=Path('/home/a/morai_ws/maps/chungbuk_uni')
    assert (map_dir/'junction_connections.json').read_bytes()==(ROOT/'routes/junction_connections.json').read_bytes()
    links=load_links(map_dir);router=Router(links)
    entry=EntryRouter(router,ROOT/'routes/common_entry_prepared.json',map_dir)
    places=json.loads((ROOT/'recordings/saved_places.json').read_text())['places']
    goals=[nearest_road(links,p['x'],p['y']) for p in places]
    expected={(i,j) for i in range(-1,15) for j in range(15) if i!=j}
    assert len(expected)==225
    assert {(r['source_index'],r['target_index']) for r in results}==expected
    assert len(by_id)==225
    sources={r['target_index']:r for r in results if r['source_index']==-1}
    for case in results:
        assert case['passed'] and case['final_state']=='ARRIVED'
        assert case['peak_error_m']<=.7,case['case_id']
        assert case['final_goal_distance_m']<=1.2,case['case_id']
        assert case['final_pose']['speed']<.15,case['case_id']
        assert case['peak_wheel_deg']<=36.25+1e-8
        assert not any(k.startswith('CAMPUS_RETURN_north') for k in case['link_ids'])
        if case['source_index']!=-1:
            assert case['start_pose']==sources[case['source_index']]['final_pose'],case['case_id']
        else:
            assert case['start_pose']['speed']==0.
        with gzip.open(case['trace_file'],'rt') as stream:trace=json.load(stream)
        if case['source_index']==-1:
            start=entry.entry['start']
            route=entry.plan((start['x'],start['y']),goals[case['target_index']],heading_deg=start['heading_deg'],speed_mps=0.)
        else:
            pose=case['start_pose']
            route=router.plan((pose['gps_x'],pose['gps_y']),goals[case['target_index']])
        assert route['link_ids']==case['link_ids'],case['case_id']
        assert route['points']==trace['points'],case['case_id']
        first=trace['trace'][0]
        for key in ('x','y','yaw','speed'):
            assert abs(first[key]-case['start_pose'][key])<1e-10,(case['case_id'],key)
    with (folder/'cases.csv').open('w',encoding='utf-8-sig',newline='') as stream:
        writer=csv.writer(stream)
        writer.writerow(['case','source','target','model_passed','length_m','simulated_seconds',
                         'peak_error_m','goal_distance_m','south_return_unverified','live_morai_validated'])
        for c in results:
            writer.writerow([c['case_id'],c['source'],c['target'],c['passed'],c['length_m'],c['elapsed_s'],
                             c['peak_error_m'],c['final_goal_distance_m'],c['contains_unverified_south_return'],False])
    peak=max(c['peak_error_m'] for c in results)
    south=sum(c['contains_unverified_south_return'] for c in results)
    lines=['# 225개 경로 제어 모형 검사','',
           f'초기 위치→15곳과 장소 간 15×14=210개, 총 225개 모형 주행이 모두 도착했다. 최대 경로 편차는 {peak:.3f}m다.',
           '출발 속도는 초기 위치에서 0이며, 장소 간 이동은 초기 위치에서 해당 장소에 도착한 실제 모형 자세·방향·속도·조향·페달 상태를 그대로 이어받는다. 다음 경로에 맞춰 차량 방향이나 위치를 바꾸지 않았다. 각 목적지의 원래 저장 좌표와 도착 차선을 유지한다.','',
           '검사는 장애물 객체 목록이 없는 상태에서 60Hz 제어와 10Hz lattice, GPS 전방 오프셋 0.942m, 조향·페달 지연 0.15초를 사용했다. 중간 정지, 8초 진행 없음, 0.7m 초과 경로 편차, 시간 초과는 실패로 처리한다. 도착은 목표 1.2m 이내 및 속도 0.15m/s 미만을 요구한다.','',
           f'**실제 MORAI 225회 주행 성공을 의미하지 않는다.** 모형은 실제 차량에 맞춰 보정되지 않았고 Unity 노면·연석·충돌 메시를 포함하지 않는다. {south}개 경로가 아직 실노면 미검증인 남쪽 회차를 사용한다. 실제 충돌이 확인된 북쪽 회차는 어느 경로에도 포함되지 않는다.','',
           '독립 검증기는 225개 조합의 완전성, 도착 조건, 시작 자세 연속성, 첫 시계열 자세, 북쪽 회차 미사용, 소스/입력 해시를 검사했다. 계산 최적화는 기존 투영·곡률 계산과 수치적으로 동일한지 별도 회귀 검사했다.','',
           '[225개 상세 CSV](cases.csv) · [전체 JSON](summary.json)','',
           '각 행은 출발지, 각 열은 도착지다. ○는 모형 도착 성공, —는 같은 장소다.','',
           '| 출발 | '+' | '.join(p['name'] for p in places)+' |',
           '|---|'+'---|'*15]
    for i in range(-1,15):
        label='초기 위치' if i==-1 else places[i]['name']
        lines.append('| '+label+' | '+' | '.join('—' if i==j else '○' for j in range(15))+' |')
    lines+=['','![225개 모형 주행 결과](matrix.png)','',
            '재검사: `python3 tools/simulate_all_destinations.py --workers 8` 후 `python3 tools/verify_destination_matrix.py`.']
    (folder/'REPORT.md').write_text('\n'.join(lines)+'\n')
    verification=dict(coverage=225,passed=225,pose_continuity_verified=True,
                      source_hashes_verified=True,installed_route_geometry_verified=True,peak_error_m=peak,
                      routes_using_unverified_south_return=south,
                      live_morai_validated=False,surface_and_collision_mesh_validated=False)
    (folder/'verification.json').write_text(json.dumps(verification,indent=2)+'\n')
    from plot_destination_matrix import render
    render(folder)
    print(json.dumps(verification,indent=2))


if __name__=='__main__':main()
