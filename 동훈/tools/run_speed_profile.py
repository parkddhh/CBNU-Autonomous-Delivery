#!/usr/bin/env python3
"""승인된20km/h 단계 설정을 실제 실행 인자에 연결한다. --print는 실행 없이 확인용."""
import argparse,json,math,os
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def commands(profile):
    if any(not isinstance(v,(float,int)) or not math.isfinite(v) or v<=0 for v in profile.values()):
        raise ValueError('속도/거리 설정은 유한한 양수여야 합니다.')
    if profile['stage_kmh']!=20. or profile['avoid_kmh']>14. or profile['avoid_kmh']>profile['stage_kmh']:
        raise ValueError('최종 단계의 상한은 일반20 / 회피14km/h입니다.20을 넘는 단계는 허용하지 않습니다.')
    if profile['max_transition_m']<profile['transition_m'] or profile['planning_distance_limit_m']>90.:
        raise ValueError('회피거리 범위 또는90m 계획 상한 설정을 확인하세요.')
    lattice=['/usr/bin/python3',str(ROOT/'tools/morai_left_lattice.py'),'--map-dir',str(ROOT/'map_data/chungbuk_uni'),'--planning-mode','demo','--object-topic','/object_status',
             '--position-source','gps','--cruise-kmh',str(profile['stage_kmh']),'--avoid-kmh',str(profile['avoid_kmh']),
             '--transition-m',str(profile['transition_m']),'--max-transition-m',str(profile['max_transition_m']),
             '--planning-distance-limit-m',str(profile['planning_distance_limit_m']),
             '--stop-for-moving-objects','--speed-trial','--speed-adaptive-candidates']
    drive=['/usr/bin/python3',str(ROOT/'tools/morai_drive_diagnose.py'),'--map-dir',str(ROOT/'map_data/chungbuk_uni'),'--entry-file',str(ROOT/'routes/common_entry_prepared.json'),'--drive','--until-return-completed','--max-kmh',str(profile['stage_kmh']),'--steer-sign','-1']
    return dict(lattice=lattice,drive=drive)
def main():
    parser=argparse.ArgumentParser();parser.add_argument('mode',choices=['lattice','drive']);parser.add_argument('--print',action='store_true',dest='show')
    args=parser.parse_args();profile=json.loads((ROOT/'speed_profile.json').read_text())
    try:cmd=commands(profile)[args.mode]
    except (ValueError,KeyError) as error:parser.error(str(error))
    if args.show:print(json.dumps(cmd,ensure_ascii=False));return
    os.chdir(ROOT);os.execv(cmd[0],cmd)
if __name__=='__main__':main()
