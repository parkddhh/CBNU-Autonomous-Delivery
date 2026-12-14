"""Run the 15-place Porter2 map with the saved entry and return stop."""
from functools import cached_property
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

from return_map import ReturnMap, ReturnWindow, window


class Porter2Map(ReturnMap):
    entry_file = ROOT / 'routes/common_entry_prepared.json'
    maneuver_file = None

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
