"""Map-specific named places; saving a place never publishes a driving goal."""
import json
import math
import os
import tempfile
from pathlib import Path


class PlacesStore:
    def __init__(self, path, map_dir):
        self.path = Path(path)
        self.map_dir = str(Path(map_dir).resolve())

    @staticmethod
    def validate(places):
        if not isinstance(places, list):
            raise ValueError('Places must be a list')
        names = set()
        for place in places:
            if not isinstance(place, dict):
                raise ValueError('Invalid place record')
            name = place.get('name')
            if not isinstance(name, str) or not name.strip() or name != name.strip():
                raise ValueError('Invalid place name')
            if name in names:
                raise ValueError('Duplicate place name: ' + name)
            names.add(name)
            for axis in ('x', 'y'):
                value = place.get(axis)
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError('Invalid place coordinate')

    def load(self):
        try:
            content = self.path.read_text(encoding='utf-8')
        except FileNotFoundError:
            return []
        data = json.loads(content)
        if not isinstance(data, dict) or data.get('version') != 1:
            raise ValueError('Unsupported places file')
        if data.get('map_dir') != self.map_dir:
            raise ValueError('Places file belongs to another map')
        places = data.get('places')
        self.validate(places)
        return places

    def save(self, places):
        self.validate(places)
        data = json.dumps(dict(version=1, map_dir=self.map_dir, places=places),
                          ensure_ascii=False, indent=2, allow_nan=False) + '\n'
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=self.path.parent,
                                             prefix=self.path.name + '.', suffix='.tmp', delete=False) as stream:
                temporary = stream.name
                stream.write(data)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
        finally:
            if temporary is not None and os.path.exists(temporary):
                os.unlink(temporary)
