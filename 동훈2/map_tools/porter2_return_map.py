"""Run the 15-place Porter2 map with the saved entry and return stop."""
from functools import cached_property
import json
from pathlib import Path
import time

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from visualization_msgs.msg import Marker

ROOT = Path(__file__).resolve().parents[1]

from return_map import ReturnMap, ReturnWindow, window
from return_mission import Mission
from morai_saved_places import PlacesStore


class Porter2Map(ReturnMap):
    entry_file = ROOT / 'routes/common_entry_prepared.json'
    maneuver_file = None
    path_on_demand = True

    def __init__(self, args):
        super().__init__(args)
        self.web_destination = None
        self.web_places = PlacesStore(args.places_file, args.map_dir)
        self.web_result = self.create_publisher(String, '/delivery/ui_result', 10)
        self.web_command = self.create_subscription(String, '/delivery/ui_command', self.on_web_command, 10)

    def on_web_command(self, message):
        try:
            request = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(request, dict) or not isinstance(request.get('id'), str):
            return
        reply = {'id': request['id'], 'ok': False}
        try:
            deadline = request.get('deadline')
            if not isinstance(deadline, (float, int)) or not 0. <= deadline-time.monotonic() <= 6.:
                raise ValueError('요청이 만료됐습니다. 다시 눌러주세요.')
            if (request.get('session'), request.get('trip')) != (self.mission.session, self.mission.trip):
                raise ValueError('배송 상태가 바뀌었습니다. 현재 상태를 확인하세요.')
            action = request.get('action')
            if action == 'start':
                self.start_from_web(request.get('place'))
                reply.update(ok=True, drive=True, message=self.mission.reason)
            elif action == 'return':
                if self.mission.state == 'RETURNING_TO_START':
                    self.stationary()
                else:
                    self.request_return()
                ok = self.mission.state in ('STOPPING_FOR_RETURN', 'RETURNING_TO_START', 'RETURN_COMPLETED')
                reply.update(ok=ok, drive=self.mission.state == 'RETURNING_TO_START', message=self.mission.reason)
            elif action == 'reset':
                self.reset_from_web()
                reply.update(ok=True, drive=False, message=self.mission.reason)
            else:
                raise ValueError('지원하지 않는 요청입니다.')
        except (ValueError, OSError) as error:
            reply['message'] = str(error)
        self.web_result.publish(String(data=json.dumps(reply, ensure_ascii=False)))

    def reset_from_web(self):
        self.stationary()
        self.args.goal_file.unlink(missing_ok=True)
        reset = Mission()
        # A stopped UI reset invalidates the trip, while a map restart changes the session.
        reset.session = self.mission.session
        reset.trip = self.mission.trip + 1
        self.mission = reset
        self.selected_goal = None
        self.web_destination = None
        self.goal_rejection = None
        self.route = None
        self.route_pending = False
        self.plan_status = self.mission.reason
        self.publish_mission()
        self.publish_route(None)
        self.goal_pub.publish(PoseStamped())
        marker = self.marker('goal', 0, Marker.ARROW)
        marker.action = Marker.DELETE
        self.goal_marker_pub.publish(marker)

    def start_from_web(self, name):
        self.stationary()
        state = self.mission.state
        if (state in ('READY_TO_DEPART', 'DRIVING_TO_DESTINATION') and self.route is not None
                and self.web_destination == (self.mission.trip, name)
                and self.count_publishers('/ctrl_cmd') == 0):
            return
        if state not in ('IDLE', 'WAITING_FOR_RETURN', 'RETURN_COMPLETED', 'RETURN_BLOCKED', 'DESTINATION_BLOCKED'):
            raise ValueError('진행 중인 배송 또는 복귀가 끝난 뒤 새 목적지로 출발하세요.')
        place = next((p for p in self.web_places.load() if p['name'] == name), None)
        if place is None:
            raise ValueError('저장된 목적지를 선택하세요.')
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(place['x'])
        goal.pose.position.y = float(place['y'])
        goal.pose.orientation.w = 1.
        self.on_goal(goal)
        if self.goal_rejection or self.route is None:
            raise ValueError(self.goal_rejection or self.mission.reason)
        self.web_destination = self.mission.trip, name

    @cached_property
    def fixed_return_stop(self):
        prepared = json.loads(self.entry_file.with_name('common_return_prepared.json').read_text())
        x, y = prepared['target_xy']
        return dict(x=x, y=y)


class Porter2Window(ReturnWindow):
    maneuver_file = None

    def redraw(self):
        super().redraw()
        if self.node is None:
            return
        stop = self.node.fixed_return_stop
        x, y = self.screen(stop['x'], stop['y'])
        self.canvas.create_oval(x-5, y-5, x+5, y+5, fill='#ff9e43', outline='white')
        self.canvas.create_text(x+9, y-8, text='복귀 정지점', anchor='w', fill='#ffbd72')


if __name__ == '__main__':
    window.MapGoal = Porter2Map
    window.MapWindow = Porter2Window
    window.main()
