#!/usr/bin/env python3
"""Click a common departure route and save it locally; never publishes controls."""
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import tkinter as tk
from tkinter import messagebox

sys.path.insert(0, '/home/a/morai_ws/tools')
from mgeo_routing import load_links, nearest_road


def angular_error(a, b):
    return abs((a-b+math.pi) % (2*math.pi)-math.pi)


def make_record(start, waypoints, links, map_dir, target_link='LINK94'):
    for key in ('x', 'y', 'heading_deg'):
        if not isinstance(start.get(key), (int, float)) or not math.isfinite(start[key]):
            raise ValueError('초기 위치와 방향을 먼저 고정해주세요.')
    if len(waypoints) < 2:
        raise ValueError('좌회전 중간 지점과 도로 진입 지점을 포함해 두 지점 이상 찍어주세요.')
    target = [link for link in links if link['idx'] == target_link]
    if len(target) != 1:
        raise ValueError('진입 도로를 찾을 수 없습니다: ' + target_link)
    raw = [[float(p[0]), float(p[1]), 0.] for p in waypoints]
    if not all(math.isfinite(v) for p in raw for v in p):
        raise ValueError('좌표에 유효하지 않은 값이 있습니다.')
    match = nearest_road(target, *raw[-1][:2])
    if match['distance_m'] > 3.:
        raise ValueError(f"마지막 점을 초록색 {target_link} 도로 위에 찍어주세요. 현재 거리: {match['distance_m']:.1f}m")
    raw[-1] = [match['x'], match['y'], 0.]
    vertices = [[start['x'], start['y'], 0.]]
    for point in raw:
        if math.dist(vertices[-1][:2], point[:2]) >= .1:
            vertices.append(point)
    if len(vertices) < 3:
        raise ValueError('서로 다른 경로 지점을 두 개 이상 지정해주세요.')
    initial_heading = math.atan2(vertices[1][1]-vertices[0][1], vertices[1][0]-vertices[0][0])
    if angular_error(initial_heading, math.radians(start['heading_deg'])) > math.radians(65):
        raise ValueError('첫 경로 지점이 차량 앞쪽과 맞지 않습니다. 차량 앞에서 시작하도록 다시 찍어주세요.')
    end_heading = math.atan2(vertices[-1][1]-vertices[-2][1], vertices[-1][0]-vertices[-2][0])
    if angular_error(end_heading, match['road_heading']) > math.radians(35):
        raise ValueError('마지막 구간을 도로 진행 방향과 나란하게 찍어주세요. 좌회전 후 도로를 따라 지점을 추가하면 됩니다.')
    points = [vertices[0]]
    total = 0.
    for a, b in zip(vertices, vertices[1:]):
        distance = math.dist(a[:2], b[:2])
        total += distance
        count = max(1, math.ceil(distance/.5))
        points.extend([[a[k]+(b[k]-a[k])*i/count for k in range(3)] for i in range(1, count+1)])
    return dict(version=1, kind='common_entry_route', status='draft', frame_id='map',
                map_dir=str(Path(map_dir).resolve()), saved_at=datetime.now().isoformat(),
                start=dict(start), target_link=target_link, road_entry=match,
                waypoints=vertices, points=points, length_m=total,
                note='Manually clicked draft. Requires curvature, obstacle and tracking validation before autonomous use.')


def save_record(path, record):
    path = Path(path)
    content = json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False)+'\n'
    path.parent.mkdir(parents=True, exist_ok=True)
    backup = None
    if path.exists():
        backup = path.with_name(path.name+'.'+datetime.now().strftime('%Y%m%d-%H%M%S-%f')+'.bak')
        backup.write_bytes(path.read_bytes())
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
            temporary = stream.name
            stream.write(content)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, path)
    finally:
        if temporary and os.path.exists(temporary):
            os.unlink(temporary)
    return backup


class EntryEditor:
    def __init__(self, root, args, links, node=None):
        self.root, self.args, self.links, self.node = root, args, links, node
        # 기존 클릭점과 실제 보정 곡선을 비교 표시하며, 현재 경로는 건드리지 않는다.
        self.previous_lines=[]
        for path,color,key in [(Path('/home/a/MORAI_Map_15_Points/routes/common_entry.json'),'#bababa','waypoints'),
                               (Path('/home/a/MORAI_Map_15_Points/routes/common_entry_prepared.json'),'#e67cda','points')]:
            data=json.loads(path.read_text())
            self.previous_lines.append((data[key],color))
        self.start = None
        self.waypoints = []
        self.rejected_click=None
        self.cx = self.cy = 0.
        self.scale = 1.
        self.drag = None
        self.ros_error = False
        root.title('공통 진입 경로 다시 지정 — 기존 경로 보존 / 새 초안 저장')
        root.geometry('1100x900')
        bar = tk.Frame(root)
        bar.pack(fill='x')
        for name, callback in [('전체 지도', self.fit), ('진입 구간 확대', self.fit_entry), ('GPS 중심', self.center),
                               ('초기위치 고정', self.lock_start), ('마지막 점 취소', self.undo),
                               ('경로 지점 지우기', self.clear), ('새 초안 저장', self.save)]:
            tk.Button(bar, text=name, command=callback).pack(side='left', padx=4, pady=6)
        self.status = tk.StringVar(value='i로 차량 초기화 → 초기위치 고정 → 좌클릭으로 순서대로 경로 지정 → 경로 파일 저장')
        tk.Label(root, textvariable=self.status, anchor='w', wraplength=1050, font=('Sans', 13, 'bold'), fg='#9b3200').pack(fill='x', padx=8)
        tk.Label(root, text='좌클릭: 경로점 추가 | 오른쪽 드래그: 이동 | 휠: 확대 | 초록색: 진입 도로 | 회색: 기존 클릭 선 | 분홍색: 현재 보정 곡선 | 주황색: 새 경로', anchor='w').pack(fill='x', padx=8)
        self.canvas = tk.Canvas(root, bg='#18212b', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)
        self.canvas.bind('<Button-1>', self.click)
        self.canvas.bind('<Button-3>', lambda event: setattr(self, 'drag', (event.x, event.y)))
        self.canvas.bind('<B3-Motion>', self.pan)
        self.canvas.bind('<ButtonRelease-3>', lambda event: setattr(self, 'drag', None))
        self.canvas.bind('<Button-4>', lambda event: self.zoom(event, 1.2))
        self.canvas.bind('<Button-5>', lambda event: self.zoom(event, 1/1.2))
        self.canvas.bind('<MouseWheel>', lambda event: self.zoom(event, 1.2 if event.delta > 0 else 1/1.2))
        self.canvas.bind('<Configure>', lambda event: self.draw())
        self.landmarks = []
        try:
            data = json.loads(Path('/home/a/morai_ws/recordings/saved_places.json').read_text())
            if data.get('map_dir') == str(args.map_dir.resolve()):
                self.landmarks = data.get('places', [])
        except (ValueError, OSError):
            pass
        # A saved draft is deliberately not loaded or activated as a route.
        root.after(100, self.fit_entry)
        root.after(50, self.tick)

    def screen(self, x, y):
        return ((x-self.cx)*self.scale+self.canvas.winfo_width()/2,
                (self.cy-y)*self.scale+self.canvas.winfo_height()/2)

    def world(self, x, y):
        return ((x-self.canvas.winfo_width()/2)/self.scale+self.cx,
                self.cy-(y-self.canvas.winfo_height()/2)/self.scale)

    def fit(self):
        pts = [p for link in self.links for p in link['points']]
        xmin, xmax = min(p[0] for p in pts), max(p[0] for p in pts)
        ymin, ymax = min(p[1] for p in pts), max(p[1] for p in pts)
        self.cx, self.cy = (xmin+xmax)/2, (ymin+ymax)/2
        self.scale = .9*min(self.canvas.winfo_width()/max(1, xmax-xmin), self.canvas.winfo_height()/max(1, ymax-ymin))
        self.draw()

    def fit_entry(self):
        # 약20m 진입 구간을 처음부터 확대해 클릭점이 전체 지도에 묻히지 않게 한다.
        points=[p for line,_ in self.previous_lines for p in line]
        if not points:return self.fit()
        xmin,xmax=min(p[0] for p in points)-5.,max(p[0] for p in points)+5.
        ymin,ymax=min(p[1] for p in points)-5.,max(p[1] for p in points)+5.
        self.cx,self.cy=(xmin+xmax)/2,(ymin+ymax)/2
        self.scale=min((self.canvas.winfo_width()-60)/max(1.,xmax-xmin),
                       (self.canvas.winfo_height()-100)/max(1.,ymax-ymin))
        self.draw()

    def center(self):
        if self.start:
            self.cx, self.cy = self.start['x'], self.start['y']
        elif self.node and self.node.gps:
            p = self.node.gps[1].pose.position
            self.cx, self.cy = p.x, p.y
        self.scale = max(self.scale, 6.)
        self.draw()

    def lock_start(self):
        try:
            if self.node is None or self.ros_error:
                raise ValueError('GPS 수신이 필요합니다. ROS와 지도 창을 켜고 실행해주세요.')
            now = time.monotonic()
            gps, ego = self.node.gps, self.node.ego
            if gps is None or ego is None or now-gps[0] > 1 or now-ego[0] > 1 or abs(gps[0]-ego[0]) > .3:
                raise ValueError('최신 GPS/차량 상태가 없습니다. 기존 지도와 GNSS, Ego 상태 연결 및 Pause를 확인해주세요.')
            p, e = gps[1].pose.position, ego[1]
            if gps[1].header.frame_id != 'map':
                raise ValueError('GPS 좌표계가 map이 아닙니다.')
            if not all(math.isfinite(v) for v in (p.x, p.y, e.heading, e.velocity.x, e.velocity.y)):
                raise ValueError('차량 위치 또는 방향이 유효하지 않습니다.')
            if math.hypot(e.velocity.x, e.velocity.y) > .05:
                raise ValueError('차량을 정지시키고 i 초기화 후 고정해주세요.')
            if (self.start or self.waypoints) and not messagebox.askyesno('초기위치 다시 고정', '지정 중인 경로를 지우고 현재 위치를 시작점으로 바꿀까요?', parent=self.root):
                return
            self.start = dict(x=p.x, y=p.y, heading_deg=e.heading, captured_at=datetime.now().isoformat(),
                              position_source='/gps/map_pose', heading_source='/ego_vehicle_status.heading')
            self.waypoints = []
            self.rejected_click=None
            self.status.set(f'초기위치 고정: x={p.x:.6f}, y={p.y:.6f}, 방향={e.heading:.6f}° | 차량 앞부터 좌회전 경로를 순서대로 클릭하세요.')
            self.center()
        except ValueError as error:
            messagebox.showerror('초기위치 확인', str(error), parent=self.root)

    def click(self, event):
        if not self.start:
            self.status.set('점이 추가되지 않았습니다. i 초기화 후 [초기위치 고정]을 먼저 눌러주세요.')
            self.rejected_click=self.world(event.x,event.y)
            self.draw()
            return
        xy = self.world(event.x, event.y)
        previous = self.waypoints[-1] if self.waypoints else (self.start['x'], self.start['y'])
        if math.dist(previous, xy) < .2:
            self.status.set('점이 추가되지 않았습니다: 이전 점에서 20cm 이상 떨어진 곳을 클릭하세요.')
            return
        self.rejected_click=None
        self.waypoints.append(xy)
        self.status.set(f'{len(self.waypoints)}개 경로점 지정 | 마지막 x={xy[0]:.3f}, y={xy[1]:.3f} | 좌회전 후 초록 도로를 따라 점을 찍고 저장하세요.')
        self.draw()

    def undo(self):
        if self.waypoints:
            self.waypoints.pop()
            self.status.set(f'마지막 점 취소 | {len(self.waypoints)}개 경로점')
            self.draw()

    def clear(self):
        if self.waypoints and messagebox.askyesno('경로점 지우기', '지정 중인 경로점만 지울까요? 기존 저장 파일은 유지됩니다.', parent=self.root):
            self.waypoints = []
            self.status.set('경로점을 다시 순서대로 지정하세요.')
            self.draw()

    def save(self):
        try:
            record = make_record(self.start or {}, self.waypoints, self.links, self.args.map_dir, self.args.target_link)
            if self.args.output.exists() and not messagebox.askyesno('경로 파일 갱신', '기존 파일을 백업하고 새 경로를 저장할까요?', parent=self.root):
                return
            save_record(self.args.output, record)
            self.status.set(f"저장 완료: {self.args.output} | {record['length_m']:.1f}m / {len(record['points'])}점")
            print('SAVED:', self.args.output, flush=True)
            messagebox.showinfo('경로 저장 완료', f"{self.args.output}\n\n장소 목록에는 추가되지 않았습니다.\n좌표 지정 경로 초안이며, 자율주행 연결 전 검증이 필요합니다.", parent=self.root)
        except (ValueError, OSError) as error:
            messagebox.showerror('경로 저장 실패', str(error), parent=self.root)

    def pan(self, event):
        if self.drag:
            self.cx -= (event.x-self.drag[0])/self.scale
            self.cy += (event.y-self.drag[1])/self.scale
            self.drag = (event.x, event.y)
            self.draw()

    def zoom(self, event, factor):
        x, y = self.world(event.x, event.y)
        self.scale = max(.05, min(50., self.scale*factor))
        after = self.world(event.x, event.y)
        self.cx += x-after[0]
        self.cy += y-after[1]
        self.draw()

    def draw(self):
        self.canvas.delete('all')
        for link in self.links:
            coords = [v for p in link['points'] for v in self.screen(*p[:2])]
            if len(coords) >= 4:
                target = link['idx'] == self.args.target_link
                self.canvas.create_line(*coords, fill='#59dc91' if target else '#5eb9e8', width=4 if target else 2, arrow=tk.LAST)
        for line,color in self.previous_lines:
            coords=[v for point in line for v in self.screen(*point[:2])]
            if len(coords)>=4:self.canvas.create_line(*coords,fill=color,width=2,dash=(5,3))
        for place in self.landmarks:
            self.canvas.create_text(*self.screen(place['x'], place['y']), text=place['name'], fill='#b9c3d0', anchor='w')
        vertices = []
        if self.start:
            vertices = [(self.start['x'], self.start['y'])] + self.waypoints
            if len(vertices) > 1:
                self.canvas.create_line(*[v for p in vertices for v in self.screen(*p)], fill='#080808', width=11, tags='draft_route')
                self.canvas.create_line(*[v for p in vertices for v in self.screen(*p)], fill='#ffdf00', width=6, arrow=tk.LAST, tags='draft_route')
            sx, sy = self.screen(self.start['x'], self.start['y'])
            yaw = math.radians(self.start['heading_deg'])
            self.canvas.create_line(sx, sy, sx+30*math.cos(yaw), sy-30*math.sin(yaw), fill='white', width=3, arrow=tk.LAST)
        for i, p in enumerate(vertices):
            x, y = self.screen(*p)
            # 지도 확대율과 관계없이 같은 픽셀 크기로 번호점을 표시한다.
            self.canvas.create_oval(x-13,y-13,x+13,y+13,fill='#ffdf00',outline='#111111',width=3,tags='draft_point')
            self.canvas.create_text(x,y,text='S' if i==0 else str(i),fill='#111111',font=('Sans',11,'bold'),tags='draft_point')
        self.draw_gps()
        self.canvas.tag_raise('draft_route')
        self.canvas.tag_raise('draft_point')
        # 클릭 불가 원인/등록 개수는 지도 위에 항상 크게 표시한다.
        self.canvas.create_rectangle(8,8,690,57,fill='#111820',outline='#ffdf00',width=2)
        banner=(f'등록된 새 경로점: {len(self.waypoints)}개 · 노란 번호점/연결선을 확인하세요'
                if self.start else '초기위치 미고정 · [초기위치 고정] 후 좌클릭하면 점이 추가됩니다')
        self.canvas.create_text(20,32,text=banner,anchor='w',fill='#ffdf00',font=('Sans',13,'bold'))
        if self.rejected_click is not None:
            x,y=self.screen(*self.rejected_click)
            self.canvas.create_line(x-10,y-10,x+10,y+10,fill='#ff6060',width=4)
            self.canvas.create_line(x-10,y+10,x+10,y-10,fill='#ff6060',width=4)
            self.canvas.create_text(x+18,y+20,text='미등록: 초기위치를 먼저 고정하세요',anchor='w',fill='#ff6060',font=('Sans',12,'bold'))

    def draw_gps(self):
        self.canvas.delete('live_gps')
        if self.node and self.node.gps and time.monotonic()-self.node.gps[0] < 1:
            p = self.node.gps[1].pose.position
            x, y = self.screen(p.x, p.y)
            self.canvas.create_oval(x-5, y-5, x+5, y+5, fill='#4bea9e', outline='white', tags='live_gps')
        # 실시간 GPS 갱신이 사용자가 찍은 번호점을 덮지 않도록 한다.
        self.canvas.tag_raise('draft_route')
        self.canvas.tag_raise('draft_point')

    def tick(self):
        if self.node and not self.ros_error:
            try:
                import rclpy
                if rclpy.ok():
                    for _ in range(5):
                        rclpy.spin_once(self.node, timeout_sec=0.)
            except Exception as error:
                self.ros_error = True
                self.status.set('GPS 수신 오류: ' + str(error))
        self.draw_gps()
        self.root.after(100, self.tick)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir', type=Path, default=Path('/home/a/morai_ws/maps/chungbuk_uni'))
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parents[1]/'routes/entry_drafts'/datetime.now().strftime('%Y%m%d_%H%M%S_%f')/'common_entry.json')
    parser.add_argument('--target-link', default='LINK94')
    parser.add_argument('--offline', action='store_true', help='Preview roads without ROS; start capture and saving require live state')
    args, ros_args = parser.parse_known_args()
    # 기존 공통 경로를 덮어쓰지 않도록 저장 위치를 시험 초안 폴더로 제한한다.
    # 저장 초안은 자동으로 전역 경로에 적용하지 않는다.
    draft_root=Path(__file__).resolve().parents[1]/'routes/entry_drafts'
    if not args.output.resolve().is_relative_to(draft_root.resolve()):
        parser.error('새 초안은 시험 폴더 routes/entry_drafts 안에만 저장할 수 있습니다.')
    links = load_links(args.map_dir)
    if not any(link['idx'] == args.target_link for link in links):
        parser.error('Target road not found')
    root = tk.Tk()
    node = None
    try:
        if not args.offline:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from geometry_msgs.msg import PoseStamped
            from morai_ros2_msgs.msg import EgoVehicleStatus
            rclpy.init(args=ros_args)
            node = Node('common_entry_editor')
            node.gps = node.ego = None
            node.create_subscription(PoseStamped, '/gps/map_pose', lambda msg: setattr(node, 'gps', (time.monotonic(), msg)), qos_profile_sensor_data)
            node.create_subscription(EgoVehicleStatus, '/ego_vehicle_status', lambda msg: setattr(node, 'ego', (time.monotonic(), msg)), qos_profile_sensor_data)
        EntryEditor(root, args, links, node)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == '__main__':
    main()
