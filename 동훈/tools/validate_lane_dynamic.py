#!/usr/bin/env python3
"""Save reproducible model-only avoidance/return traces and legacy comparison."""
import argparse,hashlib,importlib.util,json,sys
from pathlib import Path
from test_lane_dynamic_lattice import make_planner,run_closed_loop
from left_lattice import Config,LeftLattice,Obstacle


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backup',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    root=Path(__file__).resolve().parent
    spec=importlib.util.spec_from_file_location('before_lane_dynamic',args.backup/'left_lattice.py')
    old=importlib.util.module_from_spec(spec);sys.modules[spec.name]=old;spec.loader.exec_module(old)
    comparisons=[]
    for xs in ((30.,),(25.,32.),(6.,)):
        points=[[float(i),0.,0.] for i in range(81)]
        previous=old.LeftLattice(points,old.Config()).plan(0.,0.,0.,0.,[old.Obstacle(x,0.,.4,.4) for x in xs])
        current=LeftLattice(points,Config()).plan(0.,0.,0.,0.,[Obstacle(x,0.,.4,.4) for x in xs])
        equal=(previous.state==current.state and previous.offset==current.offset and previous.points==current.points)
        comparisons.append(dict(obstacle_x_m=xs,identical=equal,state=current.state,offset_m=current.offset))
        assert equal,'Legacy fixed-offset output changed'
    unchanged={name:hashlib.sha256((root/name).read_bytes()).hexdigest()==hashlib.sha256((args.backup/name).read_bytes()).hexdigest()
               for name in ('goal_control.py','morai_goal_drive.py')}
    assert all(unchanged.values())
    cases=[]
    for name,xs in [('single_cone',[25.]),('three_cone_zone',[25.,32.,38.])]:
        cones=[Obstacle(x,0.,.4,.4,id=i+3) for i,x in enumerate(xs)]
        planner=make_planner();plan=planner.plan(.942,-.049,0.,0.,cones)
        assert not plan.stop,plan.reason
        result=run_closed_loop(cones)
        trace=result.pop('trace');(args.output/(name+'_trace.json')).write_text(json.dumps(trace,indent=2)+'\n')
        cases.append(dict(name=name,cone_x_m=xs,selected_offset_m=plan.offset,
                          group_return_start_s=planner.active.hold_end,**result,
                          candidates=[{k:v for k,v in c.items() if k!='points'} for c in plan.candidates]))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,1,figsize=(12,7))
    for ax,case in zip(axes,cases):
        trace=json.loads((args.output/(case['name']+'_trace.json')).read_text())
        ax.axhline(-1.75,color='blue',label='Observed lane bounds (synthetic exact geometry)')
        ax.axhline(5.25,color='blue');ax.axhline(1.75,color='purple',linestyle='--',label='Crossable centre marking')
        ax.axhline(0,color='goldenrod',linestyle='--',label='Original Global Path')
        ax.plot([p['x'] for p in trace],[p['y'] for p in trace],color='green',label='Simulated body centre')
        ax.scatter(case['cone_x_m'],[0.]*len(case['cone_x_m']),marker='^',color='red',s=100,label='Cones')
        ax.set_title(f"MODEL ONLY: {case['name']} | offset {case['selected_offset_m']:.2f}m | error {case['peak_error_m']:.3f}m")
        ax.set(xlim=(-2,68),ylim=(-3,7),xlabel='Reference x (m)',ylabel='Lateral y (m)');ax.grid(alpha=.25)
    axes[0].legend(fontsize=8,loc='upper right',ncol=2)
    fig.suptitle('Camera-marking envelope fixture -> dynamic lattice -> existing PP/PID\nNo live MORAI validation; no real-image perception success implied',fontsize=11)
    fig.tight_layout();fig.savefig(args.output/'model_avoidance.png',dpi=160);plt.close(fig)
    report=dict(scope='Deterministic exact synthetic marking geometry + bicycle + online lattice / existing PP/PID; not raw-image or live MORAI success',
                backup=str(args.backup),controllers_unchanged=unchanged,legacy_comparison=comparisons,cases=cases,
                source_sha256={name:hashlib.sha256((root/name).read_bytes()).hexdigest() for name in ('left_lattice.py','camera_lane_corridor.py','sensor_road_ros.py','camera_lane_trial_config.json')})
    (args.output/'model_report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(dict(legacy_identical=all(r['identical'] for r in comparisons),controllers_unchanged=unchanged,
                         cases=[{k:v for k,v in case.items() if k!='candidates'} for case in cases])))


if __name__=='__main__':main()
