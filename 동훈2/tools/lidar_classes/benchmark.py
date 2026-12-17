"""Recorded input only. Construct and serialize ROS messages without ROS initialization."""
from view import *
from rclpy.serialization import serialize_message
from builtin_interfaces.msg import Time
import time
folder=VALID/'classes_model_02'
model=load_model(folder)
times=[]
for name in json.loads((folder/'report.json').read_text())['sessions']['test']:
    if name=='C6mjHj':continue
    files=sorted((VALID/name).glob('*.bin'))
    for idx in np.linspace(0,len(files)-1,24,dtype=int):
        cloud=np.fromfile(files[idx],'<f4').reshape(-1,4)
        a=time.perf_counter()
        boxes,x=extract(cloud)
        b=time.perf_counter()
        labels,scores=classify(model,x)
        c=time.perf_counter()
        msg=markers(Time(),boxes,labels,scores)
        assert len(msg.markers)==2*len(boxes)+1
        serialize_message(msg)
        d=time.perf_counter()
        times.append([b-a,c-b,d-c,d-a])
t=np.array(times)*1000
summary=dict(n=len(t),columns=['detect_and_features','forest','markers_serialized','total'],
             mean_ms=t.mean(0).tolist(),p50_ms=np.percentile(t,50,axis=0).tolist(),
             p95_ms=np.percentile(t,95,axis=0).tolist())
print(summary)
(folder/'timing.json').write_text(json.dumps(summary,indent=2))
