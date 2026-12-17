"""MORAI R1.260701.H3 public gRPC message subset. No Ego commands."""
import math
import struct
import subprocess
import time
import uuid
from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
from npc_departure import actor_rpc


def messages():
    schema = descriptor_pb2.FileDescriptorProto(name='npc_spawn.proto', syntax='proto3')
    # Field numbers follow the installed wire schema. Enum values use int32.
    def add(name, **fields):
        msg = schema.message_type.add(name=name)
        for key, (number, kind) in fields.items():
            repeated = isinstance(kind, list)
            if repeated:
                kind = kind[0]
            field = msg.field.add(name=key, number=number, label=3 if repeated else 1,
                                  type=11 if isinstance(kind, str) else kind)
            if isinstance(kind, str):
                field.type_name = '.' + kind
    add('Id', value=(1,9))
    add('Info', id=(1,'Id'), object_type=(2,5), client_key=(3,9))
    add('Vec', x=(1,1), y=(2,1), z=(3,1))
    add('Pose', location=(1,'Vec'), rotation=(2,'Vec'))
    add('Bounds', extent=(1,'Vec'), location=(2,'Vec'), rotation=(3,'Vec'))
    add('Color', r=(1,13), g=(2,13), b=(3,13), a=(4,13))
    add('Spawn', actor_info=(1,'Info'), transform=(2,'Pose'), model_name=(3,9), label=(4,9),
        color=(6,'Color'), label_color=(7,'Color'))
    add('Vehicle', spawn_info=(1,'Spawn'), velocity=(2,1), pause=(3,8))
    add('PedestrianWaypoint', waypoint=(1,'Vec'), pause_time=(2,2), speed=(3,2))
    add('PedestrianWaypoints', waypoints=(1,['PedestrianWaypoint']))
    add('PedestrianSpawn', spawn_info=(1,'Spawn'), velocity=(2,2),
        start_action=(5,8), waypoints=(6,'PedestrianWaypoints'))
    add('PedestrianControl', actor_info=(1,'Info'), direction=(2,'Vec'), speed=(3,2))
    add('Result', status=(1,5), description=(2,9), custom_message=(3,9))
    add('Filter', client_key=(1,9), vehicle=(2,8))
    add('State', actor_info=(1,'Info'), bounding_box=(2,'Bounds'), transform=(3,'Pose'), global_velocity=(8,'Vec'))
    add('States', states=(1,['State']))
    add('Models', surround_vehicle=(2,[9]))
    add('Destination', actor_info=(1,'Info'), decision_range=(2,2), position=(3,'Vec'))
    add('Speed', actor_info=(1,'Info'), velocity=(2,2))
    add('ControlMode', actor_info=(1,'Info'), mode=(2,5))
    add('Brake', actor_info=(1,'Info'), long_cmd_type=(2,5), brake=(4,1))
    add('Placement', actor_info=(1,'Info'), transform=(2,'Pose'))
    add('Enable', actor_info=(1,'Info'), enable=(2,8))
    add('Limit', actor_info=(1,'Info'), speed_limiter=(2,8), speed_limit=(3,2))
    pool = descriptor_pool.DescriptorPool()
    pool.Add(schema)
    factory = message_factory.MessageFactory(pool)
    get = getattr(message_factory, 'GetMessageClass', None) or factory.GetPrototype
    return {m.name: get(pool.FindMessageTypeByName(m.name)) for m in schema.message_type}


M = messages()


def models():
    # "simualtor" is the spelling in the installed Simulator service descriptor.
    for package in ('simualtor', 'simulator'):
        url = f'http://127.0.0.1:7789/morai_sim_api.{package}.Simulator/GetAvailableObject'
        r = subprocess.run(['curl','-sS','--http2-prior-knowledge','--max-time','3',
                            '-H','content-type: application/grpc','-H','te: trailers',
                            '--data-binary','@-',url], input=struct.pack('>BI',0,2)+b'\x08\x01',
                           capture_output=True, timeout=4)
        if r.returncode:
            raise RuntimeError('MORAI gRPC 7789 연결 실패 '+r.stderr.decode(errors='replace'))
        if len(r.stdout)>=5 and r.stdout[:5]==struct.pack('>BI',0,len(r.stdout)-5):
            names = sorted(set(M['Models'].FromString(r.stdout[5:]).surround_vehicle))
            if names:
                return names
    raise RuntimeError('NPC 모델 조회 실패. config/npc_scenario.json의 model에 실제 모델명을 지정하세요.')


def call(method, request):
    result = M['Result'].FromString(actor_rpc(method, request.SerializeToString()))
    if result.status != 1:
        raise RuntimeError(f'{method} 거부 {result.description} {result.custom_message}')
    return result.custom_message


def vehicles():
    data = actor_rpc('GetAllActorsState', M['Filter'](vehicle=True).SerializeToString())
    return M['States'].FromString(data).states


class Client:
    def __init__(self):
        self.key = None
        self.recovered = False
        self.actor = None

    def spawn(self, xyz, heading, speed_kmh, model, clearance, destination):
        if self.actor is not None:
            raise RuntimeError('기존 시험 NPC가 남아 있습니다.')
        before = vehicles()
        ids = {s.actor_info.id.value for s in before}
        for state in before:
            p = state.transform.location
            if math.hypot(p.x-xyz[0], p.y-xyz[1]) < clearance:
                raise RuntimeError('생성 위치에 차량이 있어 건너뜁니다.')
        speed = speed_kmh / 3.6
        # A reset can recycle numeric IDs. Never reuse the previous registration.
        self.key = 'porter2-' + uuid.uuid4().hex[:12]
        self.recovered = False
        request = M['Vehicle'](velocity=speed, pause=True)
        info = request.spawn_info
        info.model_name = model
        info.label = self.key
        info.actor_info.id.SetInParent()
        info.color.CopyFrom(M['Color'](r=220,g=220,b=220,a=255))
        info.label_color.CopyFrom(M['Color'](r=255,g=255,b=255,a=255))
        info.actor_info.object_type = 1
        info.actor_info.client_key = self.key
        pose = info.transform
        pose.location.x, pose.location.y, pose.location.z = xyz
        pose.rotation.z = heading
        error = None
        try:
            created = call('SpawnVehicle', request).strip()
        except (RuntimeError, OSError, subprocess.TimeoutExpired) as exc:
            # H3 may have created the paused car before reporting duplicate key.
            # Never issue another SpawnVehicle for an uncertain response.
            error = exc
            created = ''
        if created and (not created.isdecimal() or int(created)<=0 or created in ids):
            raise RuntimeError(f'신규 NPC ID 확인 실패 {created!r}')
        for _ in range(10):
            matches = []
            for state in vehicles():
                actor = state.actor_info
                number = actor.id.value
                if (actor.object_type != 1 or not number.isdecimal() or int(number)<=0
                        or number in ids or actor.client_key not in ('',self.key)):
                    continue
                pos = state.transform.location
                delta = math.hypot(pos.x-xyz[0],pos.y-xyz[1])
                yaw = abs((state.transform.rotation.z-heading+180)%360-180)
                if delta<.2 and abs(pos.z-xyz[2])<2. and yaw<10.:
                    matches.append(actor)
            if len(matches)>1:
                raise RuntimeError('동일 생성 위치에 여러 차량이 있어 제어하지 않습니다.')
            if matches and (not created or matches[0].id.value==created):
                self.actor = matches[0]
                self.recovered = not created
                break
            time.sleep(.1)
        if self.actor is None:
            raise RuntimeError(f'신규 차량 확인 실패, 중복 생성 금지 ({error or created})')
        self.start(destination,speed)
        return self.actor.id.value

    def start(self, destination, speed):
        # H3 can remove an unpaused vehicle before it receives its destination.
        x, y, z = destination
        call('SetVehicleDestination', M['Destination'](actor_info=self.actor,
             decision_range=2., position=M['Vec'](x=x,y=y,z=z)))
        call('SetVehicleDynamicsSpeedLimit', M['Limit'](actor_info=self.actor,
             speed_limiter=True, speed_limit=speed))
        call('SetPause', M['Enable'](actor_info=self.actor, enable=False))
        call('SetVelocity', M['Speed'](actor_info=self.actor, velocity=speed))

    def cleanup(self):
        if self.actor is not None:
            if any(s.actor_info == self.actor for s in vehicles()):
                call('DestroyActor', self.actor)
                for _ in range(10):
                    if not any(s.actor_info == self.actor for s in vehicles()):
                        break
                    time.sleep(.1)
                else:
                    raise RuntimeError('시험 NPC 제거 미확인, 다음 생성 중단')
            self.actor = None
