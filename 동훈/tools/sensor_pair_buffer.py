"""Bounded acquisition-time matching; does not relax freshness or skew limits."""
from collections import deque
from dataclasses import dataclass
import math
import threading

@dataclass(frozen=True)
class Packet:
    message: object
    received: float
    sequence: int
    stamp: float

class SensorPairBuffer:
    def __init__(self):
        self.images=deque(maxlen=32);self.clouds=deque(maxlen=12);self.lock=threading.Lock()

    def add(self,kind,message,received,sequence):
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        if not math.isfinite(stamp) or stamp<=0:return
        packet=Packet(message,received,sequence,stamp)
        with self.lock:(self.images if kind=='image' else self.clouds).append(packet)

    def select(self,now,ros_now,max_age=.5,max_skew=.12):
        def fresh(p):return 0<=now-p.received<=max_age and abs(ros_now-p.stamp)<=max_age
        with self.lock:
            images=[p for p in self.images if fresh(p)]
            clouds=sorted((p for p in self.clouds if fresh(p)),key=lambda p:(p.stamp,p.sequence),reverse=True)
        for cloud in clouds:
            if not images:break
            image=min(images,key=lambda p:(abs(p.stamp-cloud.stamp),-p.sequence))
            if abs(image.stamp-cloud.stamp)<=max_skew:return image,cloud
        raise ValueError('No fresh acquisition-synchronized camera/LiDAR pair')
