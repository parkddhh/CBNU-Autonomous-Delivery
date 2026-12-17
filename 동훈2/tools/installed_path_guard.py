"""Reject paths from a stale map process, using installed geometry, not terrain."""
import json
import hashlib
import math
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from mgeo_routing import load_links
from vehicle_path_overrides import apply_vehicle_paths


class InstalledPathGuard:
    def __init__(self,map_dir,entry_file,tolerance=.35,return_file=None):
        self.map_dir=Path(map_dir);self.entry_file=Path(entry_file);self.tolerance=tolerance
        self.return_file=Path(return_file) if return_file is not None else None
        self.revision=None;self.cache=None;self.tree=None

    def validate(self,points,digest):
        files=[self.map_dir/name for name in ('link_set.json','custom_link_set.json','junction_connections.json')]+[self.entry_file]
        try:
            # Some shared filesystems preserve/coarsen mtimes across same-size
            # writes. Content hashes must invalidate cached acceptance too.
            extra=self.return_file
            if extra is not None and extra.exists():files.append(extra)
            maneuver=self.entry_file.parent/'three_point_maneuver_prepared.json'
            if maneuver.exists():files.append(maneuver)
            vehicle_path=self.map_dir/'vehicle_path_overrides.json'
            if vehicle_path.exists():files.append(vehicle_path)
            revision=tuple((str(p),hashlib.sha256(p.read_bytes()).digest()) for p in files)
            if revision!=self.revision:
                links=load_links(self.map_dir)
                entry=json.loads(self.entry_file.read_text())
                extra_lines=[]
                if extra is not None and extra.exists():
                    from home_return_connections import validate_connections
                    record=json.loads(extra.read_text())
                    if record.get('manual') is not True:raise ValueError('자동 생성 복귀 곡선은 폐기되었습니다. 수동 공통 복귀 경로를 적용하세요.')
                    record=validate_connections(record,links)
                    extra_lines=[c['points'] for c in record['connections']]
                if maneuver.exists():
                    from maneuver_geometry import load_preview
                    signed=load_preview(maneuver,links)
                    extra_lines.extend(s['points'] for s in signed['segments'])
                approved=apply_vehicle_paths(self.map_dir,links)
                extra_lines.extend(path['points'] for raw,path in zip(links,approved,strict=True) if path is not raw)
                samples=[]
                for line in [r['points'] for r in links if not r.get('lazy_init')]+[entry['points']]+extra_lines:
                    for a,b in zip(line,line[1:]):
                        n=max(1,math.ceil(math.dist(a[:2],b[:2])/.15))
                        samples.extend([(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n) for i in range(n+1)])
                self.tree=cKDTree(samples);self.revision=revision;self.cache=None
            if self.cache is not None and self.cache[0]==digest:return self.cache[1]
            xy=np.asarray(points,dtype=float)[:,:2]
            if not np.isfinite(xy).all():raise ValueError('Non-finite route')
            distances,_=self.tree.query(xy)
            peak=float(distances.max())
            reason=None if peak<=self.tolerance else (
                f'STALE_MAP_PATH: route is {peak:.2f} m from installed geometry. '
                '현재 지도 프로세스를 종료 후 같은 프로젝트의 지도 실행기로 재시작하고 목적지를 다시 선택하세요.')
            self.cache=digest,reason
            return reason
        except (OSError,ValueError,KeyError,IndexError) as error:
            self.cache=None
            return f'Cannot verify installed map: {error}'
