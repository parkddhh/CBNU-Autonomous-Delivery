#!/usr/bin/env python3
"""사용자가 찍은 마지막 공통 복귀 경로를 미리 보고 검증/적용한다. 차량 제어는 발행하지 않는다."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import time
import tkinter as tk
from tkinter import messagebox
from mgeo_routing import load_links,nearest_road
from manual_return_path import load_target,make_draft,prepare,install,atomic_json

ROOT=Path(__file__).resolve().parents[1]


class ReturnEditor:
    def __init__(self,root,args,links,target,node=None):
        self.root,self.args,self.links,self.target,self.node=root,args,links,target,node
        self.points=[];self.preview=[];self.drag=None;self.cx=self.cy=0.;self.scale=1.;self.ros_error=False
        self.departure_reference=json.loads(args.entry_file.read_text())['points']
        self.incoming=[r for r in links if r['idx'] in ('LINK87','LINK87__return_south') and not r.get('lazy_init')]
        root.title('공통 복귀 경로 직접 지정 — 자동 경로 합류점 → 초기 위치')
        root.geometry('1150x930')
        bar=tk.Frame(root);bar.pack(fill='x')
        for text,callback in [('복귀 구간 확대',self.fit_return),('전체 지도',self.fit_all),('현재 GPS 점 추가',self.add_gps),
                ('초기 위치를 끝점으로 추가',self.finish),('마지막 점 취소',self.undo),('점 지우기',self.clear),
                ('초안 저장',self.save_draft),('곡선 미리보기',self.preview_curve),('검증 후 적용',self.apply)]:
            if args.draft_only and callback in (self.finish,self.apply):
                continue
            tk.Button(bar,text=text,command=callback).pack(side='left',padx=3,pady=6)
        self.status=tk.StringVar(value=f"끝점 고정: 초기 위치 x={target['x']:.3f}, y={target['y']:.3f} | 첫 점을 원형 고리 부근 초록 도로 위에 찍으세요.")
        if args.draft_only:
            self.status.set('첫 점은 초록 도로 위에 찍으세요. 마지막 점이 정지 위치입니다.')
        tk.Label(root,textvariable=self.status,anchor='w',wraplength=1100,font=('Sans',12,'bold')).pack(fill='x',padx=8)
        tk.Label(root,text='좌클릭: 합류점부터 복귀 순서로 추가 · 우클릭 드래그: 이동 · 휠: 확대 | 초록: 남하 복귀 도로 · 주황 S: 진입 경로 출발점 · 노랑: 클릭점 · 보라: 실제 사용할 곡선 · 회색: 기존 공통 출발선(참고)',anchor='w',wraplength=1100).pack(fill='x',padx=8)
        self.canvas=tk.Canvas(root,bg='#18212b',highlightthickness=0);self.canvas.pack(fill='both',expand=True)
        self.canvas.bind('<Button-1>',lambda e:self.add_point(self.world(e.x,e.y)))
        self.canvas.bind('<Button-3>',lambda e:setattr(self,'drag',(e.x,e.y)))
        self.canvas.bind('<B3-Motion>',self.pan);self.canvas.bind('<ButtonRelease-3>',lambda e:setattr(self,'drag',None))
        self.canvas.bind('<Button-4>',lambda e:self.zoom(e,1.2));self.canvas.bind('<Button-5>',lambda e:self.zoom(e,1/1.2))
        self.canvas.bind('<MouseWheel>',lambda e:self.zoom(e,1.2 if e.delta>0 else 1/1.2))
        self.canvas.bind('<Configure>',lambda e:self.draw())
        if args.draft.exists():
            try:
                raw=json.loads(args.draft.read_text())
                if math.dist((raw['target']['x'],raw['target']['y']),(target['x'],target['y']))<=.35:
                    self.points=[list(p) for p in raw['waypoints']]
                    self.status.set(f'이전 초안 {len(self.points)}점 불러옴. 점을 확인하고 미리보기/적용하세요.')
            except (ValueError,KeyError,TypeError):self.status.set('이전 초안 읽기 실패. 파일은 보존했고 새 점을 지정할 수 있습니다.')
        root.after(100,self.fit_return);root.after(50,self.tick)

    def screen(self,x,y):return ((x-self.cx)*self.scale+self.canvas.winfo_width()/2,(self.cy-y)*self.scale+self.canvas.winfo_height()/2)
    def world(self,x,y):return ((x-self.canvas.winfo_width()/2)/self.scale+self.cx,self.cy-(y-self.canvas.winfo_height()/2)/self.scale)
    def fit_points(self,points):
        xs=[p[0] for p in points];ys=[p[1] for p in points]
        self.cx=(min(xs)+max(xs))/2;self.cy=(min(ys)+max(ys))/2
        self.scale=.85*min(self.canvas.winfo_width()/max(10.,max(xs)-min(xs)),self.canvas.winfo_height()/max(10.,max(ys)-min(ys)))
        self.draw()
    def fit_return(self):
        target=(self.target['x'],self.target['y'])
        points=[p for r in self.links for p in r['points'] if math.dist(p[:2],target)<=100.]
        self.fit_points(points+[target])
    def fit_all(self):self.fit_points([p for r in self.links if not r.get('lazy_init') for p in r['points']])

    def add_point(self,xy):
        if not self.points:
            match=nearest_road(self.incoming,*xy)
            if match['distance_m']>3.:
                self.status.set('첫 점은 원형 고리 부근의 초록색 남하 복귀 도로 위에 찍으세요.');return
            xy=(match['x'],match['y'])
        if self.points and math.dist(self.points[-1],xy)<.2:
            self.status.set('앞 점과20cm 이상 떨어진 곳을 찍으세요.');return
        if not self.args.draft_only and math.dist(xy,(self.target['x'],self.target['y']))<.35:xy=(self.target['x'],self.target['y'])
        self.points.append(list(xy));self.preview=[]
        guide='마지막 점이 정지 위치입니다.' if self.args.draft_only else '도로/실제 입구를 따라 초기 위치 방향으로 계속 찍으세요.'
        self.status.set(f"{len(self.points)}점 | 마지막 x={xy[0]:.3f}, y={xy[1]:.3f} | {guide}")
        self.draw()
    def add_gps(self):
        if self.node is None or self.node.gps is None or time.monotonic()-self.node.gps[0]>.7:
            self.status.set('현재 GPS가 없습니다. 지도 창을 켜거나 지도에서 직접 클릭하세요.');return
        p=self.node.gps[1].pose.position;self.add_point((p.x,p.y))
    def finish(self):
        if not self.points:self.status.set('먼저 초록 도로 위에 합류점을 지정하세요.');return
        target=[self.target['x'],self.target['y']]
        if math.dist(self.points[-1],target)<.35:self.points[-1]=target
        else:self.points.append(target)
        self.preview=[];self.status.set(f'마지막 점을 초기 위치에 고정했습니다. 총{len(self.points)}점. 곡선 미리보기로 확인하세요.');self.draw()
    def undo(self):
        if self.points:self.points.pop()
        self.preview=[];self.status.set(f'마지막 점 취소 / 남은{len(self.points)}점');self.draw()
    def clear(self):
        self.points=[];self.preview=[];self.status.set('편집 중 점만 지웠습니다. 기존 적용 파일은 유지됩니다.');self.draw()
    def raw(self):
        target=self.target
        if self.args.draft_only:
            if len(self.points)<3:
                raise ValueError('도로 합류점, 중간 경로점, 정지점을 포함해 3점 이상 지정하세요.')
            x,y=self.points[-1]
            target=dict(x=x,y=y,z=self.target['z'],frame_id='map')
        return make_draft(self.points,target,self.links,self.args.map_dir)
    def save_draft(self):
        try:
            raw=self.raw()
            if self.args.draft.exists():
                backup=ROOT/'backups'/('return_draft_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.json')
                backup.parent.mkdir(parents=True,exist_ok=True);backup.write_bytes(self.args.draft.read_bytes())
            atomic_json(self.args.draft,raw);self.status.set(f'초안 저장 완료: {self.args.draft}')
        except (ValueError,OSError) as error:messagebox.showerror('초안 저장 실패',str(error),parent=self.root)
    def preview_curve(self):
        try:
            result=prepare(self.raw(),self.links);c=result['connections'][0];self.preview=c['points'];self.draw()
            self.status.set(f"미리보기 {c['length_m']:.1f}m / 곡률{c['max_curvature']:.3f} / 클릭선 차이{c['geometry']['max_deviation_m']:.3f}m. 보라색 선을 확인하세요.")
        except (ValueError,OSError) as error:self.status.set(str(error));messagebox.showerror('곡선 확인',str(error),parent=self.root)
    def apply(self):
        try:
            current=load_target(self.args.target_file,self.args.entry_file)
            if math.dist((current['x'],current['y']),(self.target['x'],self.target['y']))>.35:
                raise ValueError('초기 위치가 바뀌었습니다. 편집기를 다시 열어 끝점을 확인하세요.')
            raw=self.raw();atomic_json(self.args.draft,raw)
            self.status.set('기존 제어기로 곡률/연결/추종 검증 중입니다. 차량을 제어하지 않습니다.');self.root.update_idletasks()
            result=install(raw,self.args.map_dir,ROOT/'routes');self.preview=result['connections'][0]['points'];self.draw()
            self.status.set('적용 완료: 자동 MGeo 경로 뒤에 이 공통 복귀 경로만 붙입니다. 실제 연석/차체 여유는 MORAI에서 확인하세요.')
            print('APPLIED:',ROOT/'routes/common_return_prepared.json',flush=True)
        except (ValueError,OSError) as error:self.status.set('적용 안 됨: '+str(error));messagebox.showerror('검증/적용 실패',str(error),parent=self.root)
    def pan(self,e):
        if self.drag:
            self.cx-=(e.x-self.drag[0])/self.scale;self.cy+=(e.y-self.drag[1])/self.scale;self.drag=(e.x,e.y);self.draw()
    def zoom(self,e,factor):
        before=self.world(e.x,e.y);self.scale=max(.05,min(60.,self.scale*factor));after=self.world(e.x,e.y)
        self.cx+=before[0]-after[0];self.cy+=before[1]-after[1];self.draw()
    def draw(self):
        self.canvas.delete('all')
        for r in self.links:
            if r.get('lazy_init'):continue
            points=[v for p in r['points'] for v in self.screen(*p[:2])]
            if len(points)>=4:self.canvas.create_line(*points,fill='#59dc91' if r in self.incoming else '#547c9e',width=3 if r in self.incoming else 1,arrow=tk.LAST)
        if self.departure_reference:
            self.canvas.create_line(*[v for p in self.departure_reference for v in self.screen(*p[:2])],fill='#b8bec6',width=2,dash=(4,4))
        if self.preview:self.canvas.create_line(*[v for p in self.preview for v in self.screen(*p[:2])],fill='#e07ce4',width=5)
        if len(self.points)>1:self.canvas.create_line(*[v for p in self.points for v in self.screen(*p)],fill='#ffdf00',width=2,dash=(5,3),arrow=tk.LAST)
        for i,p in enumerate(self.points):
            x,y=self.screen(*p);self.canvas.create_oval(x-10,y-10,x+10,y+10,fill='#ffdf00',outline='black')
            self.canvas.create_text(x,y,text='JOIN' if i==0 else ('정지' if self.args.draft_only and i==len(self.points)-1 else str(i)),font=('Sans',10,'bold'))
        x,y=self.screen(self.target['x'],self.target['y']);self.canvas.create_oval(x-8,y-8,x+8,y+8,fill='#ff9e43',outline='white')
        self.canvas.create_text(x+15,y-15,text='S: 진입 경로 출발점' if self.args.draft_only else 'S: 저장 초기 위치',anchor='w',fill='#ffbd72')
        self.draw_gps()
    def draw_gps(self):
        self.canvas.delete('live_gps')
        if self.node is not None and self.node.gps is not None and time.monotonic()-self.node.gps[0]<.7:
            p=self.node.gps[1].pose.position;x,y=self.screen(p.x,p.y)
            self.canvas.create_oval(x-5,y-5,x+5,y+5,fill='#4bea9e',outline='white',tags='live_gps')
    def tick(self):
        if self.node is not None and not self.ros_error:
            try:
                import rclpy
                for _ in range(5):rclpy.spin_once(self.node,timeout_sec=0.)
            except Exception as error:self.ros_error=True;self.status.set('GPS 수신 오류 / 클릭 편집은 가능: '+str(error))
        self.draw_gps();self.root.after(100,self.tick)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir',type=Path,default=ROOT/'map_data/chungbuk_uni')
    parser.add_argument('--target-file',type=Path,default=ROOT/'recordings/return_initial_position.json')
    parser.add_argument('--entry-file',type=Path,default=ROOT/'routes/common_entry_prepared.json')
    parser.add_argument('--draft',type=Path,default=ROOT/'routes/common_return_draft.json')
    parser.add_argument('--draft-only',action='store_true')
    parser.add_argument('--offline',action='store_true')
    args,ros_args=parser.parse_known_args();links=load_links(args.map_dir)
    if args.draft_only:
        entry=json.loads(args.entry_file.read_text())
        target=dict(entry['start'],frame_id='map',z=entry['points'][0][2])
    else:
        target=load_target(args.target_file,args.entry_file)
    root=tk.Tk();node=None
    try:
        if not args.offline:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from geometry_msgs.msg import PoseStamped
            rclpy.init(args=ros_args);node=Node('manual_common_return_editor');node.gps=None
            def receive(msg):
                if msg.header.frame_id=='map':node.gps=(time.monotonic(),msg)
            node.create_subscription(PoseStamped,'/gps/map_pose',receive,qos_profile_sensor_data)
        ReturnEditor(root,args,links,target,node);root.mainloop()
    except KeyboardInterrupt:pass
    finally:
        if node is not None:
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
        try:root.destroy()
        except tk.TclError:pass

if __name__=='__main__':main()
