#!/usr/bin/env python3
"""Install a generated campus overlay and refresh dependent entry fingerprints."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import shutil
from mgeo_routing import Router
from common_entry_routing import EntryRouter
from morai_saved_places import PlacesStore

ROOT=Path(__file__).resolve().parents[1]
MAP=ROOT/'map_data/chungbuk_uni'
ENTRY_FILES=[ROOT/'routes/common_entry_prepared.json']


def refresh_places_map():
    # 같은 원본 지도에 교차로 오버레이만 교체했을 때 장소의 지도 식별 경로도 함께 갱신한다.
    path=ROOT/'recordings/saved_places.json'
    if not path.exists():return
    data=json.loads(path.read_text());previous=Path(data['map_dir'])
    if previous.resolve()==MAP.resolve():return
    for name in ('global_info.json','link_set.json'):
        if (previous/name).read_bytes()!=(MAP/name).read_bytes():
            raise ValueError('원본 지도/좌표계가 다른 장소 파일은 자동 이관하지 않습니다.')
    places=PlacesStore(path,previous).load()
    backup=ROOT/'backups'/('places_map_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(parents=True);shutil.copy2(path,backup/path.name)
    PlacesStore(path,MAP).save(places)



def install():
    overlay_path=ROOT/'routes/junction_connections.json'
    overlay=json.loads(overlay_path.read_text())
    router=Router(overlay['links'])
    refreshed=[]
    for path in ENTRY_FILES:
        data=json.loads(path.read_text())
        road=router.links[data['target_link']]
        data['target_link_sha256']=hashlib.sha256(json.dumps(road,sort_keys=True).encode()).hexdigest()
        temporary=path.with_suffix('.install.tmp')
        temporary.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
        # Verify source fingerprint, entry endpoint, geometry, and new road hash.
        EntryRouter(router,temporary,MAP)
        refreshed.append((path,temporary))
    backup=ROOT/'backups'/('install_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    backup.mkdir(parents=True)
    target=MAP/'junction_connections.json'
    if target.exists():shutil.copy2(target,backup/'previous_junction_connections.json')
    for i,(path,temporary) in enumerate(refreshed):
        shutil.copy2(path,backup/f'{i}_common_entry_prepared.json')
    staged=target.with_suffix('.install.tmp')
    shutil.copy2(overlay_path,staged)
    staged.replace(target)
    for path,temporary in refreshed:temporary.replace(path)
    refresh_places_map()
    print('Installed private trial overlay and entry fingerprint. Backup:',backup)


if __name__=='__main__':install()
