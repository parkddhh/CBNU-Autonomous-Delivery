#!/usr/bin/env python3
"""Bundle current ROS code, map inputs and the completed 225 model evidence."""
import hashlib
import json
from pathlib import Path
import zipfile

ROOT=Path(__file__).resolve().parents[1]
HOME=ROOT.parent
WS=HOME/'morai_ws'


def main():
    result=json.loads((ROOT/'validation/matrix225/verification.json').read_text())
    assert result['passed']==225 and result['coverage']==225
    summary=json.loads((ROOT/'validation/matrix225/summary.json').read_text())
    for name,digest in summary['source_sha256'].items():
        assert hashlib.sha256(Path(name).read_bytes()).hexdigest()==digest,name
    files=[]
    files.extend(ROOT.glob('tools/*.py'))
    files.extend(ROOT.glob('routes/*.json'))
    files.extend([ROOT/'run_map.sh',ROOT/'README.md',ROOT/'MORAI_Map.code-workspace',ROOT/'recordings/saved_places.json'])
    files.extend((ROOT/'validation/matrix225').rglob('*'))
    files.extend((ROOT/'backups/matrix225').glob('*.py'))
    files.extend((WS/'maps/chungbuk_uni').glob('*.json'))
    runtime=['left_lattice.py','goal_control.py','morai_goal_drive.py','morai_left_lattice.py',
             'drive_safety.py','installed_path_guard.py','morai_drive_diagnose.py','mgeo_routing.py',
             'morai_path_message.py','road_corridor.py','morai_lattice_follow.py','resume_morai.sh',
             'morai_map_goal.rviz']
    files.extend(WS/'tools'/name for name in runtime)
    # The complete numerical/control regression suite and its frozen inputs.
    tests=['test_left_lattice.py','test_goal_control.py','test_goal_drive_ros.py',
           'test_lattice_ros.py','test_drive_safety.py','test_installed_path_guard.py',
           'test_drive_diagnose.py','test_lattice_cli.py','test_road_corridor.py',
           'test_reference_numeric_equivalence.py']
    files.extend(WS/'tools'/name for name in tests)
    files.extend((WS/'tools/fixtures').rglob('*'))
    # Screenshot regression inputs are required by installed-path tests.
    for backup,name in [('stale_runtime_fix','screenshot_global_path.json'),
                        ('north_return_collision','junction_connections.json')]:
        files.append(ROOT/'backups'/backup/name)
    files=[p for p in sorted(set(files)) if p.is_file() and '__pycache__' not in p.parts]
    manifest={str(p.relative_to(HOME)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    archive=HOME/'MORAI_225_Routes_Code.zip'
    with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
        for p in files:z.write(p,p.relative_to(HOME))
        z.writestr('SOURCE_SHA256.json',json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
        z.writestr('READ_FIRST.txt',
            'Current /home/a workspace code and 225 model-only results.\n'
            'This is NOT proof of 225 live MORAI drives or kerb/terrain clearance.\n'
            'See MORAI_Map_15_Points/validation/matrix225/REPORT.md and cases.csv.\n'
            'ROS2 Humble and morai_ws message installations are existing external dependencies.\n'
            'Restart map, lattice and controller to load the new code; do not run duplicate publishers.\n'
            'Map: bash /home/a/MORAI_Map_15_Points/run_map.sh\n'
            'RViz: bash ~/morai_ws/tools/resume_morai.sh rviz\n'
            'Planner: bash ~/morai_ws/tools/resume_morai.sh lattice\n'
            'Control: bash ~/morai_ws/tools/resume_morai.sh drive\n')
    print(json.dumps(dict(archive=str(archive),bytes=archive.stat().st_size,files=len(files),
                          sha256=hashlib.sha256(archive.read_bytes()).hexdigest()),indent=2))


if __name__=='__main__':main()
