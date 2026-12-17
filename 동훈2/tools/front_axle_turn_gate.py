"""모형 앞바퀴 둘이 가상 흰선 평면을 통과할 때까지 회전 선행 추종을 막는다."""
import math


class FrontAxleTurnGates:
    def __init__(self,ref,gates):
        self.ref=ref;self.gates=gates;self.passed=set()
        for begin,end,line_s,g in gates:
            values=[*g['point'],*g['tangent'],g['gps_to_front_axle_m'],g['half_track_m'],g['clearance_m']]
            if not all(math.isfinite(v) for v in values) or abs(math.hypot(*g['tangent'])-1.)>.001 or g['half_track_m']<0 or g['clearance_m']<0:
                raise ValueError('가상 정지선/앞바퀴 모형 설정이 유효하지 않습니다.')

    @staticmethod
    def front_wheel_distance(x,y,yaw,g):
        u=g['tangent'];p=g['point'];forward=g['gps_to_front_axle_m']
        fx=x+forward*math.cos(yaw);fy=y+forward*math.sin(yaw)
        # 가까운 쪽 바퀴까지 선을 지나야 하므로 좌/우 앞바퀴 중 작은 부호 거리를 사용한다.
        lateral_projection=abs(-math.sin(yaw)*u[0]+math.cos(yaw)*u[1])*g['half_track_m']
        return (fx-p[0])*u[0]+(fy-p[1])*u[1]-lateral_projection

    def apply(self,x,y,yaw,points,hint=None):
        if not self.gates:return points,None
        station=self.ref.project(x,y,yaw,hint)[0]
        for key,(begin,end,line_s,g) in enumerate(self.gates):
            if key in self.passed or not line_s-8.<=station<=end+1.:continue
            distance=self.front_wheel_distance(x,y,yaw,g)
            if distance>=g['clearance_m']:
                self.passed.add(key)
                continue
            u=g['tangent'];p=g['point'];heading=math.atan2(u[1],u[0])
            error=math.atan2(math.sin(yaw-heading),math.cos(yaw-heading))
            if abs(error)>math.radians(35.):continue
            along=(x-p[0])*u[0]+(y-p[1])*u[1]
            z=self.ref.at(station)[0][2]
            # 선 전에는 원래 진입 차로 접선을 추종한다. 속도·정지·충돌 판단은 기존 제어기가 유지한다.
            approach=[[p[0]+u[0]*(along-3.+i*.25),p[1]+u[1]*(along-3.+i*.25),z] for i in range(81)]
            return approach,dict(node=g['node'],front_wheel_distance_m=distance,passed=False,
                                 virtual_line=True,paint_verified=g.get('paint_position_verified',False))
        return points,None
