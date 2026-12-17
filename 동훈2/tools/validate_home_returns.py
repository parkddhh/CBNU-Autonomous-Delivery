#!/usr/bin/env python3
"""현재 모든 활성 도로의10/50/90% 위치에서 저장 출발점으로 단방향 복귀를 검사한다."""
import json
import math
from pathlib import Path
import sys
import time
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'map_tools'))
from return_mission import plan_return
from mgeo_routing import load_links,Router
from left_lattice import Reference


def main():
    router=Router(load_links(ROOT/'map_data/chungbuk_uni'))
    saved=json.loads((ROOT/'recordings/return_initial_position.json').read_text())['start']
    results=[];started=time.monotonic()
    for road in router.links.values():
        ref=Reference(road['points'])
        for fraction in (.1,.5,.9):
            point,theta=ref.at(ref.length*fraction)
            row=dict(link=road['idx'],fraction=fraction)
            try:
                r=plan_return(router,point[:2],saved,math.degrees(theta))
                row.update(passed=True,length_m=r['length_m'],goal_error_m=math.dist(r['points'][-1][:2],(saved['x'],saved['y'])))
            except ValueError as error:row.update(passed=False,reason=str(error))
            results.append(row)
    report=dict(total=len(results),passed=sum(r['passed'] for r in results),results=results,
                model_only=True,live_MORAI_validated=False,elapsed_s=time.monotonic()-started)
    out=ROOT/'validation/return_feature/anywhere/roads.json'
    out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(report,ensure_ascii=False,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='results'}))
    print('unreachable directed road samples:',[(r['link'],r['fraction']) for r in results if not r['passed']])

if __name__=='__main__':main()
