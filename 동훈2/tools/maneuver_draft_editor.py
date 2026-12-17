#!/usr/bin/env python3
"""전진-후진-전진 구간을 구분해 초안만 저장한다. 차량 제어/경로 발행 없음."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import time
import tkinter as tk
from tkinter import messagebox
from manual_return_editor import ReturnEditor
from manual_return_path import atomic_json
from home_return_connections import fingerprint
from mgeo_routing import load_links

ROOT=Path(__file__).resolve().parents[1]
NAMES=('① 전진 진입','② 후진','③ 전진 합류')
COLORS=('#62df91','#ff7979','#63d8ff')

class ManeuverDraft:
    def __init__(self):
        self.phase=0
        self.segments=[dict(direction=d,points=[],headings_deg=[]) for d in ('forward','reverse','forward')]
    def choose(self,index):
        if not 0<=index<3:raise ValueError('구간 번호가 올바르지 않습니다.')
        if index>0 and not self.segments[index]['points']:
            prev=self.segments[index-1]
            if len(prev['points'])<2:raise ValueError('앞 구간을 두 점 이상 찍은 뒤 다음 구간을 선택하세요.')
            self.segments[index]['points']=[list(prev['points'][-1])]
            self.segments[index]['headings_deg']=[prev['headings_deg'][-1]]
        self.phase=index
    def add(self,xy,heading=None):
        if len(xy)!=2 or not all(math.isfinite(v) for v in xy):raise ValueError('유효한 좌표가 필요합니다.')
        if heading is not None and not math.isfinite(heading):raise ValueError('차량 방향이 유효하지 않습니다.')
        s=self.segments[self.phase]
        if s['points'] and math.dist(s['points'][-1],xy)<.2:raise ValueError('앞 점과 20cm 이상 떨어진 곳을 찍으세요.')
        s['points'].append(list(xy));s['headings_deg'].append(heading)
    def record(self,map_dir,links):
        complete=all(len(s['points'])>=2 for s in self.segments)
        continuous=all(self.segments[i]['points'] and self.segments[i+1]['points'] and
                       math.dist(self.segments[i]['points'][-1],self.segments[i+1]['points'][0])<1e-6 for i in range(2))
        return dict(version=1,kind='manual_forward_reverse_maneuver_draft',frame_id='map',
                    executable=False,complete=bool(complete and continuous),map_dir=str(Path(map_dir).resolve()),
                    map_sha256=fingerprint(links),active_phase=self.phase,segments=self.segments,
                    stop_at_direction_changes=True,saved_at=datetime.now().isoformat())
    def restore(self,data):
        if data.get('kind')!='manual_forward_reverse_maneuver_draft' or data.get('frame_id')!='map':raise ValueError('다른 종류의 초안입니다.')
        segments=data['segments']
        if len(segments)!=3:raise ValueError('세 구간이 필요합니다.')
        restored=ManeuverDraft()
        for i,s in enumerate(segments):
            if s['direction']!=restored.segments[i]['direction']:raise ValueError('전진/후진 순서가 다릅니다.')
            if len(s['points'])!=len(s['headings_deg']):raise ValueError('좌표와 방향 개수가 다릅니다.')
            restored.phase=i
            for p,h in zip(s['points'],s['headings_deg']):restored.add(p,h)
        self.segments=restored.segments;self.phase=int(data.get('active_phase',0))
        if not 0<=self.phase<3:raise ValueError('구간 번호가 다릅니다.')

class ManeuverEditor(ReturnEditor):
    def __init__(self,root,args,links,node=None):
        self.root,self.args,self.links,self.node=root,args,links,node
        self.draft=ManeuverDraft();self.drag=None;self.cx=self.cy=0.;self.scale=1.;self.ros_error=False
        self.target=dict(x=1.,y=8.)
        root.title('전진·후진 경로 찍기 — 초안 저장 전용');root.geometry('1150x930')
        bar=tk.Frame(root);bar.pack(fill='x')
        for text,callback in [('진입 구간 확대',self.fit_return),('전체 지도',self.fit_all),('현재 GPS 점 추가',self.add_gps),
                              ('마지막 점 취소',self.undo),('현재 구간 지우기',self.clear),('초안 저장',self.save_draft)]:
            tk.Button(bar,text=text,command=callback).pack(side='left',padx=3,pady=6)
        phases=tk.Frame(root);phases.pack(fill='x')
        for i,name in enumerate(NAMES):tk.Button(phases,text=name,bg=COLORS[i],command=lambda i=i:self.choose(i)).pack(side='left',padx=4,pady=5)
        self.status=tk.StringVar(value='① 전진 진입: 본선에서 진입하기 시작할 지점부터 사진 1 정차점까지 순서대로 찍으세요.')
        tk.Label(root,textvariable=self.status,anchor='w',wraplength=1100,font=('Sans',12,'bold')).pack(fill='x',padx=8)
        tk.Label(root,text='좌클릭: 점 추가 · 우클릭 드래그: 이동 · 휠: 확대 | 구간 전환 시 직전 끝점이 자동 연결됩니다. 마지막은 초기 위치가 아니라 본선 합류점입니다.',anchor='w').pack(fill='x',padx=8)
        self.canvas=tk.Canvas(root,bg='#18212b',highlightthickness=0);self.canvas.pack(fill='both',expand=True)
        self.canvas.bind('<Button-1>',lambda e:self.add_point(self.world(e.x,e.y)))
        self.canvas.bind('<Button-3>',lambda e:setattr(self,'drag',(e.x,e.y)))
        self.canvas.bind('<B3-Motion>',self.pan);self.canvas.bind('<ButtonRelease-3>',lambda e:setattr(self,'drag',None))
        for event,factor in (('<Button-4>',1.2),('<Button-5>',1/1.2)):
            self.canvas.bind(event,lambda e,f=factor:self.zoom(e,f))
        self.canvas.bind('<MouseWheel>',lambda e:self.zoom(e,1.2 if e.delta>0 else 1/1.2))
        self.canvas.bind('<Configure>',lambda e:self.draw())
        if args.draft.exists():
            try:
                data=json.loads(args.draft.read_text())
                if data.get('map_sha256')!=fingerprint(links):raise ValueError('초안을 저장한 지도와 현재 지도가 다릅니다. 원본은 보존했습니다.')
                self.draft.restore(data);self.status.set('기존 초안을 불러왔습니다. '+NAMES[self.draft.phase]+' 편집 중')
            except (OSError,ValueError,KeyError,TypeError) as e:self.status.set('초안 읽기 실패: '+str(e))
        root.after(100,self.fit_return);root.after(50,self.tick)
    def choose(self,index):
        try:
            self.draft.choose(index)
            self.status.set(NAMES[index]+' 편집 중. 차량이 실제 이동할 순서대로 찍으세요.');self.draw()
        except ValueError as e:self.status.set(str(e))
    def add_point(self,xy,heading=None):
        try:
            self.draft.add(xy,heading)
            self.status.set(f'{NAMES[self.draft.phase]} / {len(self.draft.segments[self.draft.phase]["points"])}점 / x={xy[0]:.3f}, y={xy[1]:.3f}')
            self.draw()
        except ValueError as e:self.status.set(str(e))
    def add_gps(self):
        if self.node is None or self.node.gps is None or time.monotonic()-self.node.gps[0]>.7:
            self.status.set('현재 GPS가 없습니다. 지도에서 클릭해도 됩니다.');return
        p=self.node.gps[1].pose.position;heading=None
        if self.node.ego is not None and abs(self.node.gps[0]-self.node.ego[0])<=.2:heading=self.node.ego[1].heading
        self.add_point((p.x,p.y),heading)
    def undo(self):
        s=self.draft.segments[self.draft.phase]
        if s['points']:s['points'].pop();s['headings_deg'].pop()
        self.status.set(NAMES[self.draft.phase]+' 마지막 점 취소');self.draw()
    def clear(self):
        s=self.draft.segments[self.draft.phase];s['points']=[];s['headings_deg']=[]
        self.status.set('현재 구간의 편집점만 지웠습니다.');self.draw()
    def save_draft(self):
        try:
            data=self.draft.record(self.args.map_dir,self.links)
            if self.args.draft.exists():
                backup=ROOT/'backups'/('maneuver_draft_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
                backup.parent.mkdir(parents=True,exist_ok=True);backup.write_bytes(self.args.draft.read_bytes())
            atomic_json(self.args.draft,data)
            self.status.set(('세 구간 초안 저장 완료' if data['complete'] else '미완성 초안 저장 완료: 각 구간 2점 이상과 연결 확인 필요')+' / 주행에는 적용되지 않습니다.')
        except (OSError,ValueError) as e:messagebox.showerror('초안 저장 실패',str(e),parent=self.root)
    def draw(self):
        self.canvas.delete('all')
        for road in self.links:
            if road.get('lazy_init'):continue
            coords=[v for p in road['points'] for v in self.screen(*p[:2])]
            if len(coords)>=4:self.canvas.create_line(*coords,fill='#547c9e',width=1,arrow=tk.LAST)
        for i,s in enumerate(self.draft.segments):
            coords=[v for p in s['points'] for v in self.screen(*p)]
            if len(coords)>=4:self.canvas.create_line(*coords,fill=COLORS[i],width=4,arrow=tk.LAST)
            for j,p in enumerate(s['points']):
                x,y=self.screen(*p);self.canvas.create_oval(x-5,y-5,x+5,y+5,fill=COLORS[i],outline='white')
                self.canvas.create_text(x+8,y-8,text=f'{i+1}-{j+1}',fill=COLORS[i],anchor='w')
        for x,y,label in ((.978922,7.974662,'사진 1 참고'),(5.232838,-6.912589,'사진 2 참고')):
            sx,sy=self.screen(x,y);self.canvas.create_text(sx,sy,text=label,fill='#c1c8d0')
        self.draw_gps()

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir',type=Path,default=ROOT/'map_data/chungbuk_uni')
    parser.add_argument('--draft',type=Path,default=ROOT/'routes/three_point_maneuver_draft.json')
    parser.add_argument('--offline',action='store_true')
    args,ros_args=parser.parse_known_args();links=load_links(args.map_dir);node=None;root=tk.Tk()
    try:
        if not args.offline:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from geometry_msgs.msg import PoseStamped
            from morai_ros2_msgs.msg import EgoVehicleStatus
            rclpy.init(args=ros_args);node=Node('maneuver_draft_editor');node.gps=None;node.ego=None
            def gps(msg):
                if msg.header.frame_id=='map':node.gps=(time.monotonic(),msg)
            node.create_subscription(PoseStamped,'/gps/map_pose',gps,qos_profile_sensor_data)
            node.create_subscription(EgoVehicleStatus,'/ego_vehicle_status',lambda msg:setattr(node,'ego',(time.monotonic(),msg)),qos_profile_sensor_data)
        ManeuverEditor(root,args,links,node);root.mainloop()
    except KeyboardInterrupt:pass
    finally:
        if node is not None:
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
        try:root.destroy()
        except tk.TclError:pass
if __name__=='__main__':main()
