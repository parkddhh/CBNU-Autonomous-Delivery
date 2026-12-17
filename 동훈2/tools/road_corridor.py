"""Verified drivable polygons, backed by the system GEOS C library.

Missing lane boundaries and unforced MGeo default widths are not road evidence.
"""
import ctypes as C
import ctypes.util
import json
import math
from pathlib import Path
from mgeo_routing import load_links, nearest_road


class DrivableArea:
    def __init__(self, polygons, source):
        self.source = source
        self.polygons = polygons
        self.lib = C.CDLL(ctypes.util.find_library('geos_c') or 'libgeos_c.so.1')
        ptr = C.c_void_p
        signatures = {
            'GEOS_init_r': (ptr, []), 'GEOS_finish_r': (None, [ptr]),
            'GEOSWKTReader_create_r': (ptr, [ptr]),
            'GEOSWKTReader_read_r': (ptr, [ptr, ptr, C.c_char_p]),
            'GEOSWKTReader_destroy_r': (None, [ptr, ptr]),
            'GEOSGeom_destroy_r': (None, [ptr, ptr]),
            'GEOSisValid_r': (C.c_byte, [ptr, ptr]),
            'GEOSUnaryUnion_r': (ptr, [ptr, ptr]),
            'GEOSPrepare_r': (ptr, [ptr, ptr]),
            'GEOSPreparedGeom_destroy_r': (None, [ptr, ptr]),
            'GEOSPreparedCovers_r': (C.c_byte, [ptr, ptr, ptr]),
            'GEOSIntersection_r': (ptr, [ptr, ptr, ptr]),
            'GEOSGeomTypeId_r': (C.c_int, [ptr, ptr]),
            'GEOSGetNumGeometries_r': (C.c_int, [ptr, ptr]),
            'GEOSGetGeometryN_r': (ptr, [ptr, ptr, C.c_int]),
            'GEOSGeom_getCoordSeq_r': (ptr, [ptr, ptr]),
            'GEOSCoordSeq_getSize_r': (C.c_int, [ptr, ptr, C.POINTER(C.c_uint)]),
            'GEOSCoordSeq_getX_r': (C.c_int, [ptr, ptr, C.c_uint, C.POINTER(C.c_double)]),
            'GEOSCoordSeq_getY_r': (C.c_int, [ptr, ptr, C.c_uint, C.POINTER(C.c_double)]),
        }
        for name, (restype, argtypes) in signatures.items():
            fn = getattr(self.lib, name)
            fn.restype, fn.argtypes = restype, argtypes
        self.context = self.lib.GEOS_init_r()
        self.reader = self.lib.GEOSWKTReader_create_r(self.context)
        self.geometry = self.prepared = None
        try:
            wkts = []
            all_points = []
            if not polygons:
                raise ValueError('No verified drivable polygons')
            for poly in polygons:
                rings = [poly['outer']] + poly.get('holes', [])
                wkt = 'POLYGON (' + ','.join(self.ring(ring) for ring in rings) + ')'
                geom = self.read(wkt)
                try:
                    if self.lib.GEOSisValid_r(self.context, geom) != 1:
                        raise ValueError('Invalid drivable polygon')
                finally:
                    self.destroy(geom)
                wkts.append(wkt)
                all_points.extend(poly['outer'])
            collection = self.read('GEOMETRYCOLLECTION (' + ','.join(wkts) + ')')
            try:
                self.geometry = self.lib.GEOSUnaryUnion_r(self.context, collection)
            finally:
                self.destroy(collection)
            if not self.geometry:
                raise ValueError('Cannot union drivable polygons')
            self.prepared = self.lib.GEOSPrepare_r(self.context, self.geometry)
            if not self.prepared:
                raise ValueError('Cannot prepare drivable area')
            self.bounds = (min(p[0] for p in all_points), min(p[1] for p in all_points),
                           max(p[0] for p in all_points), max(p[1] for p in all_points))
        except Exception:
            self.close()
            raise

    @staticmethod
    def ring(points):
        points = [tuple(float(v) for v in p[:2]) for p in points]
        if len(points) < 3 or any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in points):
            raise ValueError('Invalid polygon coordinates')
        if points[-1] != points[0]:
            points.append(points[0])
        return '(' + ','.join(f'{x:.12g} {y:.12g}' for x, y in points) + ')'

    def read(self, wkt):
        result = self.lib.GEOSWKTReader_read_r(self.context, self.reader, wkt.encode())
        if not result:
            raise ValueError('Invalid GEOS geometry')
        return result

    def destroy(self, geometry):
        if geometry:
            self.lib.GEOSGeom_destroy_r(self.context, geometry)

    def close(self):
        if getattr(self, 'context', None):
            if getattr(self, 'prepared', None):
                self.lib.GEOSPreparedGeom_destroy_r(self.context, self.prepared)
            self.destroy(getattr(self, 'geometry', None))
            if getattr(self, 'reader', None):
                self.lib.GEOSWKTReader_destroy_r(self.context, self.reader)
            self.lib.GEOS_finish_r(self.context)
            self.context = self.reader = self.geometry = self.prepared = None

    def __del__(self):
        self.close()

    def covers_vehicle(self, x, y, heading, length, width, margin):
        cs, sn = math.cos(heading), math.sin(heading)
        hl, hw = length / 2 + margin, width / 2 + margin
        corners = [(x + cs * a - sn * b, y + sn * a + cs * b)
                   for a, b in ((hl, hw), (-hl, hw), (-hl, -hw), (hl, -hw))]
        rectangle = self.read('POLYGON (' + self.ring(corners) + ')')
        try:
            result = self.lib.GEOSPreparedCovers_r(self.context, self.prepared, rectangle)
            if result == 2:
                raise ValueError('Road containment test failed')
            return result == 1
        finally:
            self.destroy(rectangle)

    def lateral_limits(self, x, y, heading):
        """Physical signed road edges on the cross-section containing the route."""
        nx, ny = -math.sin(heading), math.cos(heading)
        span = max(math.hypot(x-bx, y-by) for bx in (self.bounds[0], self.bounds[2])
                   for by in (self.bounds[1], self.bounds[3])) + 1.
        line = self.read(f'LINESTRING ({x-nx*span} {y-ny*span},{x+nx*span} {y+ny*span})')
        intersection = None
        try:
            intersection = self.lib.GEOSIntersection_r(self.context, self.geometry, line)
            if not intersection:
                raise ValueError('Road cross-section intersection failed')
            intervals = []
            def visit(geom):
                kind = self.lib.GEOSGeomTypeId_r(self.context, geom)
                if kind in (1, 2):
                    seq = self.lib.GEOSGeom_getCoordSeq_r(self.context, geom)
                    size = C.c_uint()
                    self.lib.GEOSCoordSeq_getSize_r(self.context, seq, C.byref(size))
                    values = []
                    for i in range(size.value):
                        gx, gy = C.c_double(), C.c_double()
                        self.lib.GEOSCoordSeq_getX_r(self.context, seq, i, C.byref(gx))
                        self.lib.GEOSCoordSeq_getY_r(self.context, seq, i, C.byref(gy))
                        values.append((gx.value-x)*nx + (gy.value-y)*ny)
                    if values:
                        intervals.append((min(values), max(values)))
                elif kind in (5, 7):
                    for i in range(self.lib.GEOSGetNumGeometries_r(self.context, geom)):
                        visit(self.lib.GEOSGetGeometryN_r(self.context, geom, i))
            visit(intersection)
            return next(((lo, hi) for lo, hi in intervals if lo <= 1e-6 and hi >= -1e-6), None)
        finally:
            self.destroy(intersection)
            self.destroy(line)


class RoadMap:
    """Load actual linked lane boundaries or explicitly supplied drivable areas."""
    def __init__(self, map_dir):
        self.map_dir = Path(map_dir)
        self.links = load_links(self.map_dir)
        self.by_id = {link['idx']: link for link in self.links}
        self.point_links = {}
        for link in self.links:
            for point in link['points']:
                self.point_links.setdefault((round(point[0],6),round(point[1],6)),set()).add(link['idx'])
        file = self.map_dir / 'lane_boundary_set.json'
        self.marks = {v['idx']: v for v in json.loads(file.read_text())} if file.exists() else {}
        file = self.map_dir / 'drivable_area.json'
        self.extra = json.loads(file.read_text()) if file.exists() else None
        if self.extra and (self.extra.get('frame_id') != 'map' or self.extra.get('verified') is not True
                           or not self.extra.get('source')):
            raise ValueError('drivable_area.json requires map frame, verified=true and source')

    def boundary(self, ids, start):
        parts = []
        for idx in ids:
            if isinstance(idx, dict):
                idx = idx.get('idx')
            mark = self.marks.get(idx)
            if not mark or len(mark.get('points', [])) < 2:
                return None
            parts.append(mark['points'])
        result = []
        target = start
        while parts:
            choices = [(math.dist(target[:2], end[:2]), i, reverse)
                       for i, points in enumerate(parts) for reverse, end in ((False, points[0]), (True, points[-1]))]
            _, index, reverse = min(choices)
            points = parts.pop(index)
            if reverse:
                points = list(reversed(points))
            if result and math.dist(result[-1][:2], points[0][:2]) > 1.:
                return None
            result.extend(points)
            target = result[-1]
        return result or None

    def for_route(self, points):
        # Original path coordinates identify actual route links, not nearby lanes.
        selected = set()
        for point in points:
            exact=self.point_links.get((round(point[0],6),round(point[1],6)))
            if exact:
                # Shared junction endpoints do not establish route permission.
                if len(exact)==1:
                    selected.update(exact)
            else:
                match = nearest_road(self.links, *point[:2])
                if match['distance_m'] <= .25:
                    selected.add(match['link_id'])
        allowed = set(selected)
        pending = list(selected)
        while pending:
            link = self.by_id[pending.pop()]
            # Keep the user's left-only policy; never infer permission from proximity.
            neighbor = link.get('left_lane_change_dst_link_idx')
            if link.get('can_move_left_lane') and neighbor in self.by_id and neighbor not in allowed:
                allowed.add(neighbor)
                pending.append(neighbor)
        polygons = []
        sources = []
        for idx in allowed:
            link = self.by_id[idx]
            left = self.boundary(link.get('lane_mark_left', []), link['points'][0])
            right = self.boundary(link.get('lane_mark_right', []), link['points'][0])
            if left and right:
                polygons.append(dict(outer=left + list(reversed(right))))
                sources.append('MGeo lane boundaries')
        if self.extra:
            for poly in self.extra.get('polygons', []):
                ids = poly.get('link_ids')
                if ids is None or allowed.intersection(ids):
                    polygons.append(poly)
                    sources.append(self.extra['source'])
        if not polygons:
            return None
        return DrivableArea(polygons, ', '.join(sorted(set(sources))))
