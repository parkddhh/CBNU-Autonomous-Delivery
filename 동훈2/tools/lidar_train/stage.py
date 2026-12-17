"""Temporary pedestrian actors only. No ego commands or world reset."""
from collect import *
import uuid,signal,argparse,math,struct
from morai_ros2_msgs.msg import EgoVehicleStatus
from npc_spawn_client import M,call,actor_rpc

def pedestrians():
    return {a.actor_info.id.value:a for a in M['States'].FromString(
        actor_rpc('GetAllActorsState',b'\x18\x01')).states if a.actor_info.object_type==2}

def spawn(model,pos,yaw,actors):
    prev=pedestrians()
    key='lidar-'+uuid.uuid4().hex[:12]
    s=M['Spawn'](model_name=model,label=key)
    s.actor_info.id.SetInParent()
    s.actor_info.client_key=key
    s.actor_info.object_type=2
    s.transform.location.x,s.transform.location.y,s.transform.location.z=pos
    s.transform.rotation.z=yaw
    s.color.CopyFrom(M['Color'](r=255,g=255,b=255,a=255))
    s.label_color.CopyFrom(s.color)
    # PedestrianSpawnParam field 1 is ActorSpawnInfo. Zero velocity, no action.
    request=M['Vehicle'](spawn_info=s)
    response=''
    try:
        response=call('SpawnPedestrian',request).strip()
    finally:
        for _ in range(8):
            after=pedestrians()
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
                state=pedestrians().get(a.id.value)
                if state is not None:
                    if state.actor_info!=a:raise RuntimeError('Actor identity changed')
                    call('DestroyActor',a)
                if a.id.value not in pedestrians():actors.remove(a)
            except Exception as exc:print('Cleanup',exc,flush=True)
        if not actors:return
        time.sleep(.2)
    raise RuntimeError(f'Unconfirmed deletion {actors}')

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--far',action='store_true')
    parser.add_argument('--split',choices=['pilot','train','test'],default='pilot')
    args=parser.parse_args()
    out=Path(tempfile.mkdtemp(dir=root/'validation',prefix='ped_'+args.split+'.'))
    print(out,flush=True)
    rclpy.init()
    n=rclpy.create_node('porter_people_recorder',enable_rosout=False,start_parameter_services=False)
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
        if not latest or not truth or not poses or pedestrians() or any(q[0]!='other' for q in truth[-1][3]):
            raise RuntimeError('Need isolated scene and synchronized feeds')
        w=np.array(poses[-1][1])@np.array(poses[-1][2])
        raw=np.frombuffer(latest[0].data,'<f4').reshape(-1,4)[:,:3]
        world=raw@w[:3,:3].T+w[:3,3]
        floor=ego[-1][1].position.z-.26
        print('origin',w[:3,3],'ground',floor,flush=True)
        models=['Man1','Woman1','Man2','Woman2','Man3','Woman3','Man4','Woman4','Man5','Woman5',
                'Man6','Woman6','Boy1','Girl1','worker_f_1','worker_m_1','police1','Man7','Woman7']
        if args.split=='test':models=['Man8','Woman8','Girl2','police_m_2']
        batches={'pilot':1,'train':30,'test':8}[args.split]
        if args.far:batches=16 if args.split=='train' else 8
        for k in range(batches):
            actors=[];batch=[];first=len(scans)
            try:
                spin(.15)
                for j in range(1 if args.split=='pilot' else 5):
                    idx=k*5+j
                    r=[5,10,15,20,25][(j+k)%5]
                    a=math.radians([-55,-29,-4,23,53][j]+(k%5-2)*3+(2 if args.split=='test' else 0))
                    if args.far:
                        r=[25,20,25,20,25][j]
                        a=math.radians([-69,-43,-9,22,35][j]+(k%4-2)*1.5+(.7 if args.split=='test' else 0))
                    if args.split=='pilot':a=0.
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
                if not truth[-1][2]:raise RuntimeError('No published pedestrian labels')
                save=True
                spin(1.25 if args.split!='pilot' else 1.8)
                save=False
                spin(.15)
                manifest.append([first,len(scans),batch,truth[-1][3]])
                print(k,len(batch),len(scans)-first,'scans',truth[-1][2],'labels',str(truth[-1][3][0])[:120],flush=True)
            finally:
                save=False
                cleanup(actors)
        print('remaining pedestrian IDs',list(pedestrians()),flush=True)
    finally:
        n.destroy_node();rclpy.shutdown()
        (out/'sync.json').write_text(json.dumps(dict(poses=poses,truth=truth,scans=scans,manifest=manifest)))
if __name__=='__main__':main()
