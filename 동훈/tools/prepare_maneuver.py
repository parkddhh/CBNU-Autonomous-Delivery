#!/usr/bin/env python3
"""Prepare verified GPS/body trajectories for the signed maneuver controller."""
import argparse
import json
import hashlib
from pathlib import Path
from mgeo_routing import load_links
from manual_return_path import atomic_json
from maneuver_physical import prepare_physical
ROOT=Path(__file__).resolve().parents[1]
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--draft',type=Path,default=ROOT/'routes/three_point_maneuver_draft.json')
    parser.add_argument('--output',type=Path,default=ROOT/'routes/three_point_maneuver_prepared.json')
    args=parser.parse_args();draft=json.loads(args.draft.read_text())
    result=prepare_physical(draft,load_links(Path(draft['map_dir'])),args.draft)
    atomic_json(args.output,result)
    for i,s in enumerate(result['segments']):
        print(i+1,s['direction'],f"{s['length_m']:.2f}m curvature={s['max_curvature']:.4f} click_difference={s['max_click_deviation_m']:.3f}m")
    print('SAVED SIGNED MANEUVER:',args.output)
if __name__=='__main__':main()
