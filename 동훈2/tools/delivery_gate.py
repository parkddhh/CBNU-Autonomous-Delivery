"""배송 세션 승인과 도착 정차 래치. 제어 게인/경로 추종식은 변경하지 않는다."""
import math


class DeliveryGate:
    def __init__(self):
        self.trip=0
        self.session = None
        self.message = None
        self.received = -math.inf
        self.finished = set()
        self.delivery_finished = False
        self.active = None

    def receive(self, message, now):
        if not isinstance(message, dict) or not isinstance(message.get('session'), str):
            return
        if self.session is None:
            self.session = message['session']
            initial_trip=message.get('trip',0)
            if isinstance(initial_trip,int) and initial_trip>=0:self.trip=initial_trip
        if message['session'] != self.session:
            return  # 지도 재시작으로 진행 중 임무를 자동 재개하지 않는다.
        trip=message.get('trip',0)
        if not isinstance(trip,int) or trip<self.trip:return
        if trip>self.trip:
            state=message.get('state')
            reset = (state == 'IDLE' and message.get('initial_position_saved') is False
                     and message.get('digest') is None)
            if not reset and state not in ('DESTINATION_REPLANNING','DESTINATION_BLOCKED',
                                           'READY_TO_DEPART','DRIVING_TO_DESTINATION','RETURNING_TO_START'):return
            if state in ('DRIVING_TO_DESTINATION','RETURNING_TO_START') and not message.get('initial_position_saved'):return
            # 새 배송 번호에서만 이전 도착 래치를 초기화한다. 같은 배송의 재전송은 초기화하지 않는다.
            self.trip=trip;self.finished.clear();self.delivery_finished=False;self.active=None
        self.message, self.received = message, now

    def reason(self, digest, now):
        m = self.message
        if m is None or now-self.received > .5:
            return '배송 지도 상태 누락: 정차 유지'
        if not m.get('initial_position_saved'):
            return '초기 위치 미저장: 정차 유지'
        state = m.get('state')
        if state not in ('DRIVING_TO_DESTINATION', 'RETURNING_TO_START'):
            return str(state)+': 정차 유지'
        if m.get('digest') != digest:
            return '승인된 경로와 현재 경로 불일치: 정차 유지'
        if (state, digest) in self.finished:
            return '도착 완료 경로: 정차 유지'
        if self.delivery_finished and state == 'DRIVING_TO_DESTINATION':
            return '배송 완료 후 재출발 금지'
        return None

    def arrival_hold(self,digest):
        # 이전 배송 도착 통지를 복귀 중 통신 정지의 ARRIVED로 재사용하지 않는다.
        if self.active is None or self.message is None or self.active.get('digest')!=digest:return False
        phase=self.active.get('phase');state=self.message.get('state')
        return (phase==state or (phase,state) in (
            ('DRIVING_TO_DESTINATION','WAITING_FOR_RETURN'),
            ('RETURNING_TO_START','RETURN_COMPLETED')))

    def arrived(self, digest):
        state = self.message['state']
        self.finished.add((state, digest))
        if state == 'DRIVING_TO_DESTINATION':
            self.delivery_finished = True
        self.active = dict(event='arrived',trip=self.trip, phase=state, session=self.session, digest=digest)
        return self.active
