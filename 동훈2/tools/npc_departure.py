"""Start a placed MORAI NPC through the local Actor gRPC service."""
from concurrent.futures import Future
from dataclasses import dataclass
import math
import struct
import subprocess

TEST_NPC_SPEED_KMH = 10.
NPC_STANDSTILL_MPS = .14


@dataclass
class NpcStop:
    moving_since: float | None = None
    pending: Future | None = None
    requested: bool = False
    checked_after: float = -math.inf
    retry_at: float = -math.inf
    stationary_since: float | None = None
    confirmed: bool = False


def select_parked_npcs(objects, ego, reference, offset_x, offset_y, heading_offset):
    ego_station=reference.project(ego.position.x+offset_x,ego.position.y+offset_y,None)[0]
    candidates=[]
    for obj in objects.npc_list:
        if obj.type!=1 or obj.unique_id==ego.unique_id or obj.unique_id<=0:
            continue
        if not all(math.isfinite(v) for v in (obj.position.x,obj.position.y,obj.heading)):
            continue
        yaw=math.radians(obj.heading+heading_offset)
        station,_,tangent,distance=reference.project(obj.position.x+offset_x,obj.position.y+offset_y,yaw)
        yaw_error=abs(math.remainder(yaw-tangent,2*math.pi))
        if 8.<=station-ego_station<=90. and distance<=1.5 and yaw_error<=math.radians(40):
            candidates.append(obj)
    if not candidates:
        raise ValueError('Place a test NPC ahead on the selected route')
    if any(not math.hypot(obj.velocity.x,obj.velocity.y)<=.5 for obj in candidates):
        raise ValueError('A selected NPC is already moving')
    return sorted({obj.unique_id for obj in candidates})


def actor_rpc(method, payload):
    # Socket is local to this simulator. curl provides HTTP/2 and exposes gRPC trailers.
    packet=struct.pack('>BI',0,len(payload))+payload
    response=subprocess.run(
        ['curl','--silent','--show-error','--http2-prior-knowledge','--max-time','1',
         '--dump-header','/dev/stderr','-H','content-type: application/grpc',
         '-H','te: trailers','--data-binary','@-',
         f'http://127.0.0.1:7789/morai_sim_api.actor.Actor/{method}'],
        input=packet,capture_output=True,check=False,timeout=1.5)
    headers=response.stderr.decode(errors='replace').splitlines()
    if response.returncode or 'grpc-status: 0' not in headers:
        detail=next((line for line in headers if line.startswith('grpc-message:')),'')
        raise RuntimeError(f'MORAI {method} failed. {detail}'.strip())
    body=response.stdout
    if len(body)<5 or body[0]!=0 or int.from_bytes(body[1:5],'big')!=len(body)-5:
        raise RuntimeError(f'MORAI {method} returned an invalid response')
    return body[5:]


def vehicle_identifier(npc_id):
    # ObjectInfo.id.value is the simulator's decimal ID; object_type=vehicle.
    identifier=str(npc_id).encode('ascii')
    return b'\x0a'+bytes([len(identifier)+2])+b'\x0a'+bytes([len(identifier)])+identifier+b'\x10\x01'


def command_npc(npc_id, method, fields):
    actor=vehicle_identifier(npc_id)
    request=b'\x0a'+bytes([len(actor)])+actor
    if not actor_rpc(method,request+fields).startswith(b'\x08\x01'):
        raise RuntimeError(f'MORAI rejected {method} for NPC {npc_id}')


def hold_npc(npc_id):
    # EnableActor.enable defaults to false. Stop AI from issuing new throttle.
    try:
        command_npc(npc_id,'SetAI',b'')
    finally:
        command_npc(npc_id,'SetVehicleDynamicsSpeedLimit',b'\x10\x01')
        command_npc(npc_id,'SetVelocity',b'')
    return npc_id


def set_npc_brake(npc_id, pedal):
    # VehicleCtrlCmd: field 2 = throttle control mode, field 4 = brake (double).
    # Throttle defaults to zero.
    fields=b'\x10\x01\x21'+struct.pack('<d',pedal)
    command_npc(npc_id,'ControlVehicle',fields)


def brake_npc(npc_id):
    try:
        hold_npc(npc_id)
    finally:
        # Enable the external control mode before writing the pedals, after
        # changing AI state so that transition cannot clear the brake request.
        command_npc(npc_id,'SetVehicleControlMode',b'\x10\x03')
        set_npc_brake(npc_id,1.)
    return npc_id


def raise_running_npc_speed(npc_id):
    """Update the speed limit and request 10 km/h with AI still active."""
    speed = struct.pack('<f', TEST_NPC_SPEED_KMH / 3.6)
    command_npc(npc_id, 'SetVehicleDynamicsSpeedLimit', b'\x10\x01\x1d' + speed)
    command_npc(npc_id, 'SetVelocity', b'\x15' + speed)


def start_npc(npc_id):
    speed=struct.pack('<f',TEST_NPC_SPEED_KMH/3.6)
    set_npc_brake(npc_id,0.)
    commands=(
        ('SetVehicleDynamicsSpeedLimit',b'\x10\x01\x1d'+speed),
        ('SetVelocity',b'\x15'+speed),
        ('SetPause',b''),
        ('SetAI',b'\x10\x01'),
    )
    for method,fields in commands:
        command_npc(npc_id,method,fields)
    return npc_id


def read_npc_pedals(npc_id):
    # Use the public ActorState/VehicleState field numbers from MORAI 26.R1.
    from google.protobuf import descriptor_pb2, descriptor_pool, message_factory

    schema=descriptor_pb2.FileDescriptorProto(name='npc_pedal_status.proto',syntax='proto3')
    vehicle=schema.message_type.add(name='VehicleState')
    vehicle.field.add(name='throttle',number=1,label=1,type=2)
    vehicle.field.add(name='brake',number=3,label=1,type=2)
    actor=schema.message_type.add(name='ActorState')
    actor.field.add(name='vehicle_state',number=7,label=1,type=11,type_name='.VehicleState')
    pool=descriptor_pool.DescriptorPool()
    pool.Add(schema)
    descriptor=pool.FindMessageTypeByName('ActorState')
    if hasattr(message_factory,'GetMessageClass'):
        state_type=message_factory.GetMessageClass(descriptor)
    else:
        state_type=message_factory.MessageFactory(pool).GetPrototype(descriptor)
    state=state_type.FromString(actor_rpc('GetActorState',vehicle_identifier(npc_id)))
    if not state.HasField('vehicle_state'):
        raise RuntimeError(f'MORAI returned no vehicle pedal state for NPC {npc_id}')
    return state.vehicle_state.throttle,state.vehicle_state.brake


if __name__=='__main__':
    import argparse
    import time

    parser=argparse.ArgumentParser(description='Inspect the applied pedals of a specified MORAI NPC')
    parser.add_argument('npc_id',type=int)
    parser.add_argument('--test-brake',action='store_true',
                        help='Send one full brake command and sample actual pedals twice')
    args=parser.parse_args()
    try:
        if args.test_brake:
            brake_npc(args.npc_id)
            print(f'NPC {args.npc_id}: ControlVehicle brake=1.000 acknowledged',flush=True)
        for delay in ((.1,.9) if args.test_brake else (0.,)):
            time.sleep(delay)
            throttle,brake=read_npc_pedals(args.npc_id)
            print(f'NPC {args.npc_id}: throttle_actual={throttle:.3f} brake_actual={brake:.3f}')
    except (OSError,RuntimeError,subprocess.TimeoutExpired) as error:
        parser.exit(1,f'{error}\n')
