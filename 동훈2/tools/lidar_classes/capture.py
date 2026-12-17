"""Temporary cones and paused NPCs only. No ego commands or world reset."""
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'lidar_train'))
from collect import *
import uuid,signal,argparse,math,struct
from morai_ros2_msgs.msg import EgoVehicleStatus
from npc_spawn_client import M,call,actor_rpc

def states(kind):
    return {a.actor_info.id.value:a for a in M['States'].FromString(
        actor_rpc('GetAllActorsState',bytes([8*(kind+1),1]))).states if a.actor_info.object_type==kind}

def spawn(model,pos,yaw,actors):
    kind=3 if 'Cone' in model else 1
    prev=states(kind)
    key='lidar-'+uuid.uuid4().hex[:12]
    s=M['Spawn'](model_name=model,label=key)
    s.actor_info.id.SetInParent()
    s.actor_info.client_key=key
    s.actor_info.object_type=kind
    s.transform.location.x,s.transform.location.y,s.transform.location.z=pos
    s.transform.rotation.z=yaw
    s.color.CopyFrom(M['Color'](r=255,g=255,b=255,a=255))
    s.label_color.CopyFrom(s.color)
    request=M['Vehicle'](spawn_info=s,pause=kind==1)
    response=''
    try:
        if kind==1:
            response=call('SpawnVehicle',request).strip()
        else:
            scale=M['Vec'](x=1,y=1,z=1).SerializeToString()
            payload=request.SerializeToString()+bytes([18,len(scale)])+scale
            result=M['Result'].FromString(actor_rpc('SpawnObstacle',payload))
            response=result.custom_message.strip()
            if result.status!=1:raise RuntimeError(str(result))
    finally:
        for _ in range(8):
            after=states(kind)
            matched=[]
            for i,a in after.items():
                if i in prev:continue
                loc=a.transform.location
                if math.dist(pos[:2],[loc.x,loc.y])>.35:continue
                if a.actor_info.client_key==key or (response==i and not a.actor_info.client_key):
                    matched.append(a.actor_info)
            if len(matched)==1:
                actors.append(matched[0])
                break
            time.sleep(.09)
        else:
            raise RuntimeError(f'No unique match for {model}, response={response!r}, new IDs={set(after)-set(prev)}, key={key}')
    return actors[-1].id.value

def cleanup(actors):
    for _ in range(3):
        for a in list(actors):
            try:
                state=states(a.object_type).get(a.id.value)
                if state is not None:
                    if state.actor_info!=a:raise RuntimeError('Actor identity changed')
                    call('DestroyActor',a)
                if a.id.value not in states(a.object_type):actors.remove(a)
            except Exception as exc:print('Cleanup',exc,flush=True)
        if not actors:return
        time.sleep(.2)
    raise RuntimeError(f'Unconfirmed deletion {actors}')

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--npc',action='store_true')
    parser.add_argument('--split',choices=['pilot','train','test'],default='pilot')
    args=parser.parse_args()
    out=Path(tempfile.mkdtemp(dir=root/'validation',prefix='classes_'+args.split+'.'))
    print(out,flush=True)
    rclpy.init()
    n=rclpy.create_node('porter_class_recorder',enable_rosout=False,start_parameter_services=False)
    ego=[];poses=[];truth=[];scans=[];latest=[];manifest=[]
    save=False
    def on_pose(m):
        pairs={(e.header.frame_id.strip('/'),e.child_frame_id.strip('/')):e for e in m.transforms}
        if ('map','base_link') in pairs and ('base_link','map') in pairs:
            b,l=pairs['map','base_link'],pairs['base_link','map']
            if stamp(b)==stamp(l):poses.append([stamp(b),transform_matrix(b.transform).tolist(),transform_matrix(l.transform).tolist()])
    def on_object(m):
        labels=[]
        for key,group in [('pedestrian',m.pedestrian_list),('vehicle',m.npc_list),('other',m.obstacle_list)]:
            for o in group:
                labels.append([key,o.name,o.unique_id,o.position.x,o.position.y,o.position.z,o.size.x,o.size.y,o.size.z,o.heading])
        truth.append([stamp(m),time.time_ns(),m.num_of_pedestrian,labels])
    def cloud(m):
        if m.point_step!=16 or m.is_bigendian or len(m.data)!=69504*16:return
        latest[:]=[m]
        if save:
            scans.append(stamp(m))
            (out/f'{stamp(m)}.bin').write_bytes(bytes(m.data))
    n.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',lambda e:ego.append((time.monotonic(),e)),qos)
    n.create_subscription(ObjectStatusList,'/object_status',on_object,qos)
    n.create_subscription(TFMessage,'/tf',on_pose,qos)
    n.create_subscription(PointCloud2,'/lidar/points',cloud,qos)
    def spin(sec):
        end=time.monotonic()+sec
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.025)
            if ego and math.hypot(ego[-1][1].velocity.x,ego[-1][1].velocity.y)>.05:raise RuntimeError('Ego moved')
        if not ego or time.monotonic()-ego[-1][0]>.25 or n.count_publishers('/ctrl_cmd'):
            raise RuntimeError('Need stationary ego and no controller')
    def interrupt(*args):raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,interrupt)
    try:
        spin(2)
        if not latest or not truth or not poses or states(2) or any(q[0]!='other' for q in truth[-1][3]):
            raise RuntimeError('Need isolated scene and synchronized feeds')
        w=np.array(poses[-1][1])@np.array(poses[-1][2])
        raw=np.frombuffer(latest[0].data,'<f4').reshape(-1,4)[:,:3]
        world=raw@w[:3,:3].T+w[:3,3]
        floor=ego[-1][1].position.z-.26
        print('origin',w[:3,3],'ground',floor,flush=True)
        test=args.split=='test'
        if args.npc:
            models=(['2016_Kia_Soul(EV)','2016_Hyundai_Sonata','2017_Kia_Sorento'] if test else
                    ['2015_Kia_K5','2016_Hyundai_Santafe','2013_Hyundai_Porter2','2016_Hyundai_Ioniq'])
        else:models=['Color_Cone' if test else 'Rubber_Cone']
        initial={t:set(states(t)) for t in (1,3)}
        batches=1 if args.split=='pilot' else (10 if test else 15)
        for k in range(batches):
            actors=[];batch=[];first=len(scans)
            try:
                spin(.15)
                for j in range(1 if args.split=='pilot' else (2 if args.npc else 5)):
                    idx=k*(2 if args.npc else 5)+j
                    r=[5,10,15,20,25][(k+j*2)%5]
                    angle={5:[-35,37],10:[-41,32],15:[-40,33],20:[-44,24],25:[-54,34]}[r][j%2]
                    if not args.npc:angle={5:-12,10:50,15:-30,20:23,25:-54}[r]
                    a=math.radians(angle+(k%5-2)*1.3+(1 if test else 0))
                    xy=(w@np.array([r*math.cos(a),r*math.sin(a),-1.88,1]))[:2]
                    dist=np.linalg.norm(world[:,:2]-xy,axis=1)
                    near=world[(dist<1.2)&np.isfinite(world[:,2]),2]
                    if len(near)<3 or np.ptp(near)>.65 or abs(np.median(near)-floor)>2:continue
                    pos=[*xy,float(np.median(near)+.04)]
                    if any(math.dist(xy,q[3:5])<2 for q in truth[-1][3]):continue
                    yaw=(k*47+j*73+(17 if args.split=='test' else 0))%360-180
                    model=models[idx%len(models)]
                    spin(.04)
                    aid=spawn(model,pos,yaw,actors)
                    batch.append((aid,model,r,yaw,pos))
                if not actors:continue
                spin(.45)
                for aid,model,_,_,pos in batch:
                    if not any(o[1]==model and math.dist(pos[:2],o[3:5])<1. for o in truth[-1][3]):
                        raise RuntimeError(f'Missing label {model} {pos}: {truth[-1][3]}')
                save=True
                spin(.7)
                save=False
                spin(.15)
                manifest.append([first,len(scans),batch,truth[-1][3]])
                print(k,len(batch),len(scans)-first,'scans',flush=True)
            finally:
                save=False
                cleanup(actors)
        print('added IDs remaining',{t:set(states(t))-initial[t] for t in initial},flush=True)
    finally:
        n.destroy_node();rclpy.shutdown()
        (out/'sync.json').write_text(json.dumps(dict(poses=poses,truth=truth,scans=scans,manifest=manifest)))
if __name__=='__main__':main()
