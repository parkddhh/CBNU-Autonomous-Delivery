"""초기 진입 영역의 별도 단방향 복귀 연결. 기하 검사와 실제 노면 검증은 구분한다."""
import hashlib
import json
import math
from pathlib import Path


def fingerprint(links):
    return hashlib.sha256(json.dumps(sorted((r for r in links if not r.get('lazy_init')),key=lambda r:r['idx']),sort_keys=True).encode()).hexdigest()


def validate_connections(record, links,require_model=True):
    if (record.get('kind')!='return_home_connections' or record.get('frame_id')!='map' or
            record.get('map_sha256')!=fingerprint(links)):
        raise ValueError('복귀 연결의 지도/좌표계가 일치하지 않습니다.')
    if record.get('manual'):
        if require_model and record.get('model_check',{}).get('passed') is not True:
            raise ValueError('수동 공통 복귀 경로의 제어 모형 검증이 필요합니다.')
        source=record.get('manual_source_file')
        if source is not None and hashlib.sha256(Path(source).read_bytes()).hexdigest()!=record.get('manual_source_sha256'):
            raise ValueError('수동 클릭 원본이 바뀌었습니다. 편집기에서 다시 검증/적용하세요.')
    active={r['idx']:r for r in links if not r.get('lazy_init')}
    for c in record['connections']:
        p=c['points'];source=active[c['source_match']['link_id']]
        if len(p)<3 or any(len(v)!=3 or not all(math.isfinite(x) for x in v) for v in p):
            raise ValueError('유효하지 않은 복귀 연결 좌표')
        m=c['source_match'];a,b=source['points'][m['segment_index']:m['segment_index']+2]
        join=[a[k]+m['fraction']*(b[k]-a[k]) for k in range(3)]
        if math.dist(p[0],join)>.01 or math.dist(p[-1][:2],record['target_xy'])>.01:
            raise ValueError('복귀 연결 양 끝점이 도로/초기 위치와 다릅니다.')
        heading=math.atan2(b[1]-a[1],b[0]-a[0])
        first=math.atan2(p[1][1]-p[0][1],p[1][0]-p[0][0])
        if abs((first-heading+math.pi)%(2*math.pi)-math.pi)>math.radians(2):
            raise ValueError('복귀 연결이 도로 진행 방향과 불연속입니다.')
        for a,b in zip(p,p[1:]):
            if not 1e-7<math.dist(a[:2],b[:2])<=.25:
                raise ValueError('복귀 연결에 중복점 또는 간격 초과가 있습니다.')
        for a,b,c0 in zip(p,p[1:],p[2:]):
            u=(b[0]-a[0],b[1]-a[1]);v=(c0[0]-b[0],c0[1]-b[1])
            den=math.hypot(*u)*math.hypot(*v)*math.dist(a[:2],c0[:2])
            if den>1e-12 and 2*abs(u[0]*v[1]-u[1]*v[0])/den>math.tan(.45)/2.7+1e-6:
                raise ValueError('복귀 연결이 기존 조향 한계를 넘습니다.')
    return record


def build_connections(links,start,entry_file):
    """자동으로 만든 말단 곡선을 사용하지 않고 사용자가 적용한 공통 복귀 경로만 읽는다."""
    path=Path(entry_file).parent/'common_return_prepared.json'
    if not path.exists():
        raise ValueError('수동 공통 복귀 경로가 없습니다. edit_common_return.sh에서 경로를 찍고 검증/적용하세요.')
    try:record=validate_connections(json.loads(path.read_text()),links)
    except (OSError,ValueError,KeyError,TypeError,IndexError,AttributeError) as error:
        raise ValueError('수동 공통 복귀 경로 확인 실패: '+str(error)) from error
    if record.get('manual') is not True:raise ValueError('자동 생성 복귀 곡선은 더 이상 사용하지 않습니다.')
    if math.dist(record['target_xy'],(start['x'],start['y']))>.35:
        raise ValueError('저장 초기 위치가 수동 복귀 끝점과 달라졌습니다. 편집기에서 끝점을 다시 확인하세요.')
    return record
