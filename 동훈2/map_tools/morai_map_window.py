#!/usr/bin/env python3
"""Local clickable campus map with live ROS GPS. --offline needs no ROS connection."""
import argparse
import json
import math
import os
import time
import tkinter as tk
from tkinter import messagebox, simpledialog, ttk
from morai_saved_places import PlacesStore
from pathlib import Path

from morai_map_goal import MapGoal, nearest_road
from mgeo_routing import ROUTING_ALGORITHMS, Router, save_route, load_links
import rclpy
from geometry_msgs.msg import PoseStamped
from map_ros_pump import MapRosPump, map_call


class MapWindow:
    def __init__(self, root, args, links, node=None):
        self.root, self.args, self.links, self.node = root, args, links, node
        self.goal = None
        self.route = None
        self.router = Router(links, algorithm=getattr(args, 'routing_algorithm', 'dijkstra'))
        self.start_xy = None
        self.route_text = tk.StringVar(value='Click destination to plan from GPS' if node else 'Offline: Shift + left click start, then left click destination')
        self.drag = None
        self.right_press = None
        self.right_moved = False
        self.places_store = PlacesStore(args.places_file, args.map_dir)
        self.places_error = None
        try:
            self.places = self.places_store.load()
        except (ValueError, OSError) as error:
            self.places = []
            self.places_error = str(error)
        self.scale = 1.
        self.cx = self.cy = 0.
        self.gps_text = tk.StringVar(value='GPS: offline' if node is None else 'GPS: waiting for ' + args.gps_topic)
        self.goal_text = tk.StringVar(value='Left click: destination | Right click: save place | Right drag: pan | Wheel: zoom')
        root.title(f'Chungbuk Campus - {sum(not l.get("lazy_init") for l in links)} active links - GPS & Destination')
        root.geometry('1000x900')
        bar = tk.Frame(root)
        bar.pack(fill='x')
        tk.Button(bar, text='Full map', command=self.fit).pack(side='left', padx=6, pady=6)
        tk.Button(bar, text='Center on GPS', command=self.center_gps).pack(side='left')
        tk.Label(bar, textvariable=self.gps_text).pack(side='left', padx=14)
        tk.Label(root, textvariable=self.goal_text, anchor='w').pack(fill='x', padx=8)
        tk.Label(root, textvariable=self.route_text, anchor='w').pack(fill='x', padx=8)
        places_bar = tk.Frame(root)
        places_bar.pack(fill='x', padx=8, pady=4)
        self.place_name = tk.StringVar()
        self.places_combo = ttk.Combobox(places_bar, textvariable=self.place_name,
                                         state='readonly', width=28)
        self.places_combo.pack(side='left', padx=6)
        tk.Button(places_bar, text='목적지로 선택', command=self.select_place).pack(side='left')
        self.refresh_places()
        if self.places_error:
            self.goal_text.set('장소 파일 읽기 실패 (원본 보존): ' + self.places_error)
        self.canvas = tk.Canvas(root, background='#18212b', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True)
        self.canvas.bind('<Button-1>', self.click)
        self.canvas.bind('<Shift-Button-1>', self.set_start)
        self.canvas.bind('<Button-3>', self.pan_start)
        self.canvas.bind('<B3-Motion>', self.pan)
        self.canvas.bind('<ButtonRelease-3>', self.pan_end)
        self.canvas.bind('<Button-4>', lambda e: self.zoom(e, 1.2))
        self.canvas.bind('<Button-5>', lambda e: self.zoom(e, 1/1.2))
        self.canvas.bind('<MouseWheel>', lambda e: self.zoom(e, 1.2 if e.delta > 0 else 1/1.2))
        self.canvas.bind('<Configure>', lambda e: self.redraw())
        root.after(100, self.fit)
        root.after(50, self.tick)
        if args.load_route:
            self.load_saved_route(args.load_route)

    def load_saved_route(self, path):
        record = json.loads(path.read_text())
        points = record.get('points', [])
        if record.get('status') != 'ok' or record.get('frame_id') != 'map' or len(points) < 2:
            raise ValueError('Saved route must contain a valid map path')
        self.start_xy = tuple(points[0][:2])
        self.goal = nearest_road(self.links, *points[-1][:2])
        self.route = record
        status = f"저장 경로: {path.name} | {len(points)} points"
        if self.node:
            self.node.route_pending = False
            self.node.publish_route(record)
            self.node.route = record
            self.node.plan_status = status
        self.route_text.set(status)
        self.goal_text.set('저장 경로를 불러왔습니다. 왼쪽 클릭하면 새 목적지로 경로를 다시 계산합니다.')
        self.redraw()

    def screen(self, x, y):
        return ((x-self.cx)*self.scale+self.canvas.winfo_width()/2,
                (self.cy-y)*self.scale+self.canvas.winfo_height()/2)

    def world(self, x, y):
        return ((x-self.canvas.winfo_width()/2)/self.scale+self.cx,
                self.cy-(y-self.canvas.winfo_height()/2)/self.scale)

    def fit(self):
        points = [p for link in self.links for p in link['points']]
        xmin, xmax = min(p[0] for p in points), max(p[0] for p in points)
        ymin, ymax = min(p[1] for p in points), max(p[1] for p in points)
        self.cx, self.cy = (xmin+xmax)/2, (ymin+ymax)/2
        self.scale = .9*min(self.canvas.winfo_width()/max(1, xmax-xmin),
                           self.canvas.winfo_height()/max(1, ymax-ymin))
        self.redraw()

    def fit_route(self):
        route=self.route
        points=(route.get('display_points') or route.get('points')) if route else None
        if not points:
            self.redraw()
            return
        xs=[p[0] for p in points];ys=[p[1] for p in points]
        self.cx=(min(xs)+max(xs))/2.;self.cy=(min(ys)+max(ys))/2.
        self.scale=.85*min(self.canvas.winfo_width()/max(10.,max(xs)-min(xs)),
                           self.canvas.winfo_height()/max(10.,max(ys)-min(ys)))
        self.redraw()

    def redraw(self):
        self.canvas.delete('all')
        for link in self.links:
            if link.get('lazy_init'):continue
            coords = [c for p in link['points'] for c in self.screen(*p[:2])]
            if len(coords) >= 4:
                self.canvas.create_line(*coords, fill='#5eb9e8', width=2, arrow=tk.LAST,
                                        arrowshape=(7, 9, 3))
        if self.route and len(self.route['points']) > 1:
            coords = [c for p in self.route['points'] for c in self.screen(*p[:2])]
            self.canvas.create_line(*coords, fill='#ffe066', width=5, arrow=tk.LAST)
        self.canvas.create_text(12, 14, anchor='nw', fill='#c3d5e4',
                                text='N ↑   Blue: roads   Yellow: global path   Green: start/GPS   Orange: destination')
        if self.node is None and self.start_xy:
            self.dot(*self.start_xy, '#4bea9e', 'START (manual)', 'start')
        if self.goal:
            self.dot(self.goal['x'], self.goal['y'], '#ff9f43', 'DEST ' + self.goal['link_id'], 'goal')
        for place in self.places:
            self.dot(place['x'], place['y'], '#c7a5ff', place['name'], 'place')
        self.draw_gps()

    def dot(self, x, y, color, label, tag):
        sx, sy = self.screen(x, y)
        self.canvas.create_oval(sx-6, sy-6, sx+6, sy+6, fill=color, outline='white', tags=tag)
        self.canvas.create_text(sx+10, sy-12, text=label, fill=color, anchor='w', tags=tag)

    def draw_gps(self):
        self.canvas.delete('gps')
        if self.node is None:
            return
        fresh = self.node.last_gps_monotonic is not None and time.monotonic()-self.node.last_gps_monotonic < 3.
        if self.node.latest_xy is None or not fresh:
            self.gps_text.set('GPS: waiting / stale - ' + self.args.gps_topic)
            return
        x, y = self.node.latest_xy
        self.gps_text.set(f'GPS: x={x:.1f}, y={y:.1f} m')
        self.dot(x, y, '#4bea9e', 'GPS', 'gps')

    def center_gps(self):
        if self.node and self.node.latest_xy is not None:
            self.cx, self.cy = self.node.latest_xy
            self.redraw()

    def zoom(self, event, factor):
        x, y = self.world(event.x, event.y)
        self.scale = max(.05, min(50., self.scale*factor))
        after_x, after_y = self.world(event.x, event.y)
        self.cx += x-after_x
        self.cy += y-after_y
        self.redraw()

    def refresh_places(self):
        names = [place['name'] for place in self.places]
        self.places_combo['values'] = names
        if self.place_name.get() not in names:
            self.place_name.set(names[0] if names else '')

    def select_place(self):
        for place in self.places:
            if place['name'] == self.place_name.get():
                self.choose_destination(place['x'], place['y'])
                return

    def save_place(self, event):
        if self.places_error:
            messagebox.showerror('장소 저장 불가', '기존 장소 파일을 읽지 못해 덮어쓰지 않습니다.\n' + self.places_error,
                                 parent=self.root)
            return
        x, y = self.world(event.x, event.y)
        selected = nearest_road(self.links, x, y)
        if selected['distance_m'] > self.args.max_snap:
            self.goal_text.set('건물 앞 도로 가까이에 우클릭해주세요. ' +
                               f"도로까지 {selected['distance_m']:.1f} m")
            return
        name = simpledialog.askstring('장소 저장', '장소 이름 (예: 도서관, 학생회관)', parent=self.root)
        if name is None:
            return
        name = name.strip()
        if not name:
            self.goal_text.set('장소 이름을 입력해주세요.')
            return
        if any(place['name'] == name for place in self.places):
            if not messagebox.askyesno('장소 위치 변경', name + '의 위치를 이곳으로 변경할까요?', parent=self.root):
                return
        record = dict(name=name, x=selected['x'], y=selected['y'],
                      link_id=selected['link_id'], clicked_x=x, clicked_y=y)
        places = [place for place in self.places if place['name'] != name] + [record]
        try:
            self.places_store.save(places)
        except (OSError, ValueError) as error:
            messagebox.showerror('장소 저장 실패', str(error), parent=self.root)
            return
        self.places = places
        self.refresh_places()
        self.place_name.set(name)
        self.goal_text.set(f"장소 저장: {name} | x={record['x']:.2f}, y={record['y']:.2f} (도로 위 위치)")
        self.redraw()

    def pan_start(self, event):
        self.right_press = (event.x, event.y)
        self.right_moved = False
        self.drag = (event.x, event.y)

    def pan_end(self, event):
        pressed = self.right_press
        moved = self.right_moved
        self.drag = self.right_press = None
        if pressed is not None and not moved:
            if (event.x-pressed[0])**2 + (event.y-pressed[1])**2 < 36:
                self.save_place(event)
        return 'break'

    def pan(self, event):
        if self.drag:
            if not self.right_moved:
                if (event.x-self.right_press[0])**2 + (event.y-self.right_press[1])**2 < 36:
                    return
                self.right_moved = True
            self.cx -= (event.x-self.drag[0])/self.scale
            self.cy += (event.y-self.drag[1])/self.scale
            self.drag = (event.x, event.y)
            self.redraw()

    def click(self, event):
        # Resolve marker clicks in screen pixels so labels work at every zoom level.
        hits = self.canvas.find_overlapping(event.x-4, event.y-4, event.x+4, event.y+4)
        for item in reversed(hits):
            if 'place' in self.canvas.gettags(item):
                place_items = list(self.canvas.find_withtag('place'))
                index = place_items.index(item)//2
                place = self.places[index]
                self.place_name.set(place['name'])
                self.choose_destination(place['x'], place['y'])
                return
        self.choose_destination(*self.world(event.x, event.y))

    def choose_destination(self, x, y):
        selected = nearest_road(self.links, x, y)
        if selected['distance_m'] > self.args.max_snap:
            self.goal_text.set(f"Click closer to a road: {selected['distance_m']:.1f} m away (limit {self.args.max_snap:g} m)")
            return
        if self.node:
            msg = PoseStamped()
            msg.header.frame_id = 'map'
            msg.pose.position.x, msg.pose.position.y = x, y
            record = map_call(self.node, self.node.on_goal, msg)
            if record is None:
                self.goal_text.set(getattr(self.node, 'goal_rejection', None) or 'Could not save destination. Check terminal.')
                return
        else:
            record = dict(frame_id='map', map_dir=str(self.args.map_dir.resolve()),
                          clicked_x=x, clicked_y=y, **selected)
            try:
                self.args.goal_file.parent.mkdir(parents=True, exist_ok=True)
                temporary = self.args.goal_file.with_suffix('.tmp')
                temporary.write_text(json.dumps(record, indent=2)+'\n')
                os.replace(temporary, self.args.goal_file)
            except OSError as error:
                self.goal_text.set('Save failed: ' + str(error))
                return
        self.goal = record
        if self.node:
            self.route = self.node.route
            self.route_text.set(self.node.plan_status)
        else:
            self.plan_offline()
        active=next((p['name'] for p in self.places if math.hypot(p['x']-record['x'],p['y']-record['y'])<.05),'')
        self.place_name.set(active)
        self.goal_text.set(f"Destination: {active or '지도 클릭'} | {record['link_id']} | x={record['x']:.2f}, y={record['y']:.2f} | Saved: {self.args.goal_file.name}")
        self.fit_route()
        print(json.dumps(record), flush=True)

    def set_start(self, event):
        if self.node:
            self.route_text.set('Live mode uses GPS as start. Manual start is available with --offline.')
            return 'break'
        xy = self.world(event.x, event.y)
        start = nearest_road(self.links, *xy)
        if start['distance_m'] > self.args.max_snap:
            self.route_text.set('Click closer to a road to set start')
            return 'break'
        self.start_xy = xy
        self.plan_offline()
        self.redraw()
        return 'break'

    def plan_offline(self):
        self.route = None
        try:
            if self.start_xy is None or self.goal is None:
                self.route_text.set('Offline: Shift + left click start, then left click destination')
                save_route(self.args.path_file, dict(status='unavailable', frame_id='map', points=[], reason='Select start and destination'))
                return
            route = self.router.plan(self.start_xy, self.goal, self.args.max_snap)
            route['mode'] = 'offline_manual_start'
            route['map_dir'] = str(self.args.map_dir.resolve())
            save_route(self.args.path_file, route)
            self.route = route
            self.route_text.set(f"Offline route: {route['length_m']:.1f} m | {len(route['link_ids'])} links | saved global_path.json/.txt")
        except (ValueError, OSError) as error:
            self.route_text.set('Route failed: ' + str(error))
            try:
                save_route(self.args.path_file, dict(status='unavailable', frame_id='map', points=[], reason=str(error)))
            except OSError:
                pass

    def tick(self):
        if self.node and rclpy.ok():
            # Limit work per GUI tick so incoming sensor data cannot block mouse events.
            # 센서/생존신호 타이머가5개 제한 때문에 밀리지 않도록 시간 예산 안에서 처리한다.
            if getattr(self.node, '_ros_pump', None) is None:
                until=time.monotonic()+.008
                for _ in range(24):
                    if time.monotonic()>=until:break
                    rclpy.spin_once(self.node, timeout_sec=0.)
            if self.route is not self.node.route:
                self.route = self.node.route
                self.fit_route()
            self.route_text.set(self.node.plan_status)
        self.draw_gps()
        self.root.after(50, self.tick)


def main():
    root_dir = Path(__file__).resolve().parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir', type=Path, default=root_dir/'maps/chungbuk_uni')
    parser.add_argument('--gps-topic', default='/gps')
    parser.add_argument('--gps-type', choices=['morai', 'navsat'], default='morai')
    parser.add_argument('--max-snap', type=float, default=20.)
    parser.add_argument('--routing-algorithm', choices=ROUTING_ALGORITHMS, default='dijkstra')
    parser.add_argument('--goal-file', type=Path, default=root_dir/'recordings/selected_goal.json')
    parser.add_argument('--path-file', type=Path, default=root_dir/'recordings/global_path.json')
    parser.add_argument('--places-file', type=Path, default=root_dir/'recordings/saved_places.json')
    parser.add_argument('--load-route', type=Path, help='Display and publish a saved route on startup')
    parser.add_argument('--resume-return',action='store_true',help='저장 출발점만 복원하여 명시적 복귀 명령을 기다린다')
    parser.add_argument('--offline', action='store_true', help='Plan from a manually clicked start without GPS or ROS communication')
    args, ros_args = parser.parse_known_args()
    root = tk.Tk()
    node = None
    pump = None
    try:
        if not args.offline:
            rclpy.init(args=ros_args)
            node = MapGoal(args)
        links = node.links if node else load_links(args.map_dir, vehicle_path=True)
        MapWindow(root, args, links, node)
        if node is not None and getattr(node, 'background_ros', False):
            from rclpy.executors import SingleThreadedExecutor
            pump = MapRosPump(node, SingleThreadedExecutor())
            node._ros_pump = pump
            pump.start()
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if pump is not None:
            pump.close()
        if node:
            node.projection.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        try:
            root.destroy()
        except tk.TclError:
            pass


if __name__ == '__main__':
    main()
