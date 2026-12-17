"""Bind a gear leg to the installed, hashed artifact and exact path points."""
import hashlib
import struct
from pathlib import Path
from maneuver_geometry import load_preview

def path_digest(points):
    return hashlib.sha256(b''.join(struct.pack('ddd',*p) for p in points)).hexdigest()

def resolve_leg(message,points,links,artifact):
    index=message.get('maneuver_index')
    if index is None:return None
    if type(index) is not int or not 0<=index<3:raise ValueError('Invalid maneuver leg index')
    artifact=Path(artifact)
    if message.get('maneuver_artifact_sha256')!=hashlib.sha256(artifact.read_bytes()).hexdigest():
        raise ValueError('Maneuver geometry revision mismatch')
    m=load_preview(artifact,links);s=m['segments'][index]
    if not m.get('execution_supported') or not s.get('center_points'):raise ValueError('Physical maneuver controller geometry missing')
    if message.get('direction')!=s['direction'] or path_digest(points)!=path_digest(s['points']):
        raise ValueError('Maneuver direction/path mismatch')
    if message.get('digest')!=path_digest(points):raise ValueError('Maneuver approval digest mismatch')
    return s
