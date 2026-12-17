"""Spawn and observe only the actors owned by the LiDAR crossing demo."""
import math
import time
import uuid

from left_lattice import Obstacle, boxes_overlap
from npc_spawn_client import Client, M, actor_rpc, call, vehicles


def body_box(state):
    box = state.bounding_box
    size = box.extent
    center = box.location
    values = (size.x, size.y, size.z, center.x, center.y, center.z, box.rotation.z)
    if not state.HasField('bounding_box') or min(size.x, size.y, size.z) <= 0. or not all(map(math.isfinite, values)):
        raise RuntimeError('MORAI vehicle bounding box is unavailable')
    # MORAI reports lateral and longitudinal half-extents in x and y.
    return Obstacle(center.x, center.y, 2*size.y, 2*size.x, math.radians(box.rotation.z)), center.z, size.z


class CrossingVehicle(Client):
    def start(self, destination, speed):
        call('SetAI', M['Enable'](actor_info=self.actor, enable=False))
        call('SetPause', M['Enable'](actor_info=self.actor, enable=False))
        self.move(0., 0., speed)

    def move(self, dx, dy, speed):
        # The straight, AI-disabled demo actor takes km/h in this RPC.
        call('SetVelocity', M['Speed'](actor_info=self.actor, velocity=speed * 3.6))

    def stop(self):
        call('SetPause', M['Enable'](actor_info=self.actor, enable=True))


class LaneCrossingVehicle(Client):
    def start(self, destination, speed):
        # MORAI's AI otherwise restores the spawn heading after SetTransform.
        # Hold the physical NPC under external control while replaying poses.
        call('SetAI', M['Enable'](actor_info=self.actor, enable=False))
        call('SetVehicleControlMode', M['ControlMode'](actor_info=self.actor, mode=3))
        call('SetPause', M['Enable'](actor_info=self.actor, enable=False))
        call('ControlVehicle', M['Brake'](actor_info=self.actor, long_cmd_type=1, brake=1.))

    def place(self, point, yaw, pitch):
        x, y, z = point
        pose = M['Pose'](location=M['Vec'](x=x, y=y, z=z),
                         rotation=M['Vec'](y=-math.degrees(pitch), z=math.degrees(yaw)))
        call('SetTransform', M['Placement'](actor_info=self.actor, transform=pose))

    def clear_to_place(self, point, yaw):
        states = vehicles()
        current = next((state for state in states if state.actor_info == self.actor), None)
        if current is None:
            raise RuntimeError('NPC identity changed while following the MGeo path')
        own, center_z, half_height = body_box(current)
        pivot = current.transform.location
        dx, dy = own.x-pivot.x, own.y-pivot.y
        turn = yaw-math.radians(current.transform.rotation.z)
        c, s = math.cos(turn), math.sin(turn)
        # Rotate the measured body center about the spawn pivot to the next pose.
        x = point[0] + c*dx-s*dy
        y = point[1] + s*dx+c*dy
        z = point[2] + center_z-pivot.z
        for state in states:
            if state is current:
                continue
            obstacle, other_z, other_half_height = body_box(state)
            if abs(other_z-z) > half_height+other_half_height+.20:
                continue
            if boxes_overlap(x, y, own.heading+turn, own.length, own.width, obstacle, 0., .20):
                return False
        return True

    def stop(self):
        call('SetPause', M['Enable'](actor_info=self.actor, enable=True))


def position(state):
    p = state.transform.location
    return p.x, p.y, p.z


def actor_state(info):
    reply = actor_rpc('GetActorState', info.SerializeToString())
    state = M['State'].FromString(reply)
    if not state.HasField('transform') or state.actor_info.id.value != info.id.value:
        raise RuntimeError('MORAI did not return the spawned actor pose')
    return state


def pedestrian_states():
    reply = actor_rpc('GetAllActorsState', b'\x18\x01')
    return [s for s in M['States'].FromString(reply).states if s.actor_info.object_type == 2]


class CrossingPedestrian:
    def __init__(self):
        self.actor = None
        self.key = 'porter-yield-' + uuid.uuid4().hex

    def spawn(self, xyz, heading, speed_kmh, model, clearance, destination):
        existing = pedestrian_states()
        if any(math.dist(position(s)[:2], xyz[:2]) < clearance for s in existing):
            raise RuntimeError('Pedestrian spawning point is occupied')
        # The 26.R1 pedestrian waypoint controller consumes km/h on the wire.
        speed = speed_kmh
        spawn = M['Spawn'](model_name=model, label=self.key)
        spawn.actor_info.id.SetInParent()
        spawn.actor_info.object_type = 2
        spawn.actor_info.client_key = self.key
        spawn.transform.location.CopyFrom(M['Vec'](x=xyz[0], y=xyz[1], z=xyz[2]))
        spawn.transform.rotation.z = heading
        spawn.color.CopyFrom(M['Color'](r=255, g=255, b=255, a=255))
        spawn.label_color.CopyFrom(spawn.color)
        request = M['PedestrianSpawn'](spawn_info=spawn, velocity=speed, start_action=True)
        request.waypoints.waypoints.add(
            waypoint=M['Vec'](x=xyz[0], y=xyz[1], z=xyz[2]), speed=speed,
        )
        request.waypoints.waypoints.add(
            waypoint=M['Vec'](x=destination[0], y=destination[1], z=destination[2]),
            pause_time=2., speed=speed,
        )
        before = {s.actor_info.id.value for s in existing}
        response = ''
        try:
            response = call('SpawnPedestrian', request).strip()
        finally:
            # A timed-out spawn can still create an actor. Check identity
            # before reporting failure and never retry a spawn blindly.
            for _ in range(8):
                matches = [s.actor_info for s in pedestrian_states()
                           if s.actor_info.id.value not in before
                           and (s.actor_info.client_key == self.key
                                or s.actor_info.id.value == response and not s.actor_info.client_key)
                           and math.dist(position(s)[:2], xyz[:2]) < 1.]
                if len(matches) == 1:
                    self.actor = matches[0]
                    break
                time.sleep(.12)
        if self.actor is None:
            raise RuntimeError('No unique pedestrian received from MORAI')
        return self.actor.id.value

    def move(self, dx, dy, speed):
        call('ControlPedestrian', M['PedestrianControl'](
            actor_info=self.actor, direction=M['Vec'](x=dx, y=dy), speed=speed * 3.6))

    def stop(self):
        self.move(0., 0., 0.)

    def cleanup(self):
        if self.actor is not None:
            live = next((s for s in pedestrian_states() if s.actor_info.id.value == self.actor.id.value), None)
            if live is not None:
                if live.actor_info != self.actor:
                    raise RuntimeError('Pedestrian identity changed before removal')
                call('DestroyActor', self.actor)
            self.actor = None
