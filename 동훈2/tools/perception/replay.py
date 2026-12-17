"""Score a local historic calibration bag, keeping annotations outside the detector."""
import sqlite3,glob,sys
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from morai_sensor_frames import transform_matrix
from detect import detect

db=sqlite3.connect('file:'+glob.glob('/home/a/morai_ws/recordings/*032423*/*.db3')[0]+'?mode=ro',uri=True)
def messages(name):
    i,t=db.execute('select id,type from topics where name=?',(name,)).fetchone()
    typ=get_message(t)
    for data, in db.execute('select data from messages where topic_id=? order by timestamp',(i,)):
        yield deserialize_message(data,typ)
# This bag has a stationary ego and a lower mounting height.
tf=next(messages('/tf')).transforms
world=transform_matrix(tf[0].transform)@transform_matrix(tf[2].transform)
obj=next(messages('/object_status')).obstacle_list[0]
target=(np.linalg.inv(world)@[obj.position.x,obj.position.y,obj.position.z,1])[:3]
print(obj.name,target)
hits=0
counts=[]
for i,m in enumerate(messages('/lidar/points')):
    p=np.frombuffer(m.data,'<f4').reshape(-1,4)[:,:3].copy()
    a=p[np.linalg.norm(p[:,:2]-target[:2],axis=1)<.36]
    counts.append(len(a))
    if i==0:print(a[:10])
    p[:,2]-=1.622-1.133
    hits+=any(b['kind']=='cone?' and np.linalg.norm(b['xyz'][:2]-target[:2])<.5 for b in detect(p))
print(len(counts),hits,'nearby points min/median/max',np.percentile(counts,[0,50,100]))
