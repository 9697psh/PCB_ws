"""SMT 셀 인터페이스 약속 v2 (pcb_smt_v5 시나리오 02 ~ 14): 토픽 이름, QoS, JSON 칸, 검사.

v2 (2026-12-01, Isaac 요청 A-1): AMR 예비 자리 없음 (AMR_RESERVED = [], 8 자리 모두 적재). 그 밖의 칸은 v1 과 같다.

모든 PC 가 이 파일 하나를 그대로 복사해 쓴다 (고치지 않는다. 바꿔야 하면 관리자 yuchan 에게 요청).
pcb_interfaces 는 바꾸지 않는다 (SR-22). 새 신호는 전부 std_msgs/msg/String 이고 data 는 JSON 이다.

    import smt_contract as smt
    pub = node.create_publisher(String, smt.LINE_STATE, smt.qos(smt.LINE_STATE))
    pub.publish(String(data=smt.dumps({...})))     # "v", "t" 를 채워 준다
    d = smt.loads(msg.data)                         # dict. 약속 버전(v)이 다르면 ValueError
    problems = smt.check(smt.LINE_STATE, d)         # [] 이면 약속대로

    python3 smt_contract.py            예시 JSON 이 모두 약속대로인지 자체 검사
    python3 smt_contract.py --table    토픽 표 출력
    python3 smt_contract.py --example /smt/line/state   예시 JSON 출력
"""
import json
import re
import sys
import time

VERSION = 2

# ------------------------------------------------------------------ 이름
# 그대로 쓰는 팀 규약 (pcb_interfaces v0.3.2, 번호는 INTERFACE_PROMPT.md 의 ① ~ ⑲)
START = '/cell/start'                  # ① srv pcb_interfaces/srv/StartJob   웹 -> 시스템 모니터. SMT: count = 패널 수
STOP = '/cell/stop'                    # ② srv std_srvs/srv/Trigger
SNAPSHOT = '/inspection/snapshot'      # ⑥ topic pcb_interfaces/msg/PcbImage  SMT: pcb_id = panel_id, board_type = "picow_panel"
AMR_CALL = '/amr/call'                 # ⑩ srv pcb_interfaces/srv/CallAmr     tray_id -1 = 지금 반출
ESTOP = '/cell/estop'                  # ⑯ srv std_srvs/srv/SetBool
ESTOP_STATE = '/cell/estop_state'      # ⑰ topic std_msgs/msg/Bool (RELIABLE + TRANSIENT_LOCAL, 1)
ALERT_ACK = '/cell/alert_ack'          # ⑱ srv std_srvs/srv/Trigger
ANNOTATED = '/vision/annotated'        # ⑲ topic pcb_interfaces/msg/PcbImage  pcb_id = panel_id

PANEL_BOARD_TYPE = 'picow_panel'       # ⑥ ⑲ 의 board_type. 이 값이면 SMT 패널 사진이다 (⑦ 을 보내지 않는다)

# 새 SMT 신호 (S1 ~ S12)
LINE_STATE = '/smt/line/state'              # S1  Isaac 라인 -> 시스템 모니터
AMR_STATE = '/smt/amr/state'                # S2  Isaac AMR -> 시스템 모니터
ROBOT_STATE = '/smt/robot/state'            # S3  Isaac 로봇 A·B -> 시스템 모니터
EVENT = '/smt/event'                        # S4  Isaac (라인, AMR, 로봇) -> 시스템 모니터
PANEL_INFO = '/smt/aoi/panel_info'          # S5  Isaac 라인 -> 비전, 시스템 모니터 (⑥ 바로 앞에)
UNIT_RESULTS = '/smt/vision/unit_results'   # S6  비전 -> 시스템 모니터
DISPOSITION = '/smt/panel/disposition'      # S7  시스템 모니터 -> Isaac (라인이 로봇에 넘긴다)
GROUND_TRUTH = '/smt/sim/ground_truth'      # S8  Isaac -> 시스템 모니터 (비전은 구독 금지)
CELL_STATE = '/smt/cell_state'              # S9  시스템 모니터 -> 웹 (화면 상태 S)
CELL_EVENT = '/smt/cell_event'              # S10 시스템 모니터 -> 웹 (로그 한 줄)
SPAWN_PANEL = '/smt/spawn_panel'            # S11 srv std_srvs/srv/Trigger  시스템 모니터 -> Isaac 라인
AMR_SHIP = '/smt/amr/ship'                  # S12 srv std_srvs/srv/Trigger  시스템 모니터 -> Isaac AMR

# QoS 이름: state  = RELIABLE + TRANSIENT_LOCAL, depth 1   (늦게 켠 쪽도 지금 상태를 바로 받는다)
#           latch  = RELIABLE + TRANSIENT_LOCAL, depth 10  (패널마다 하나, 최근 10 개)
#           event  = RELIABLE + VOLATILE, depth 100        (놓치면 안 되는 사건. 다시 켠 쪽에 옛 사건을 다시 주지 않는다)
#           default= RELIABLE + VOLATILE, depth 10         (create_publisher(..., 10) 과 같다)
TOPICS = {
    # 이름:           (번호, QoS, 보내는 쪽, 받는 쪽, 언제)
    LINE_STATE:   ('S1', 'state', 'Isaac 라인', '시스템 모니터', '바뀔 때 + 1 Hz'),
    AMR_STATE:    ('S2', 'state', 'Isaac AMR', '시스템 모니터', '바뀔 때 + 1 Hz'),
    ROBOT_STATE:  ('S3', 'state', 'Isaac 로봇', '시스템 모니터', '바뀔 때 + 1 Hz'),
    EVENT:        ('S4', 'event', 'Isaac 라인 / AMR / 로봇', '시스템 모니터', '일이 일어날 때마다'),
    PANEL_INFO:   ('S5', 'latch', 'Isaac 라인', '비전, 시스템 모니터', '패널마다 한 번, ⑥ 바로 앞'),
    UNIT_RESULTS: ('S6', 'default', '비전', '시스템 모니터', '패널마다 한 번 (⑥ 받고 8 초 안)'),
    DISPOSITION:  ('S7', 'latch', '시스템 모니터', 'Isaac 라인', '패널마다 한 번'),
    GROUND_TRUTH: ('S8', 'default', 'Isaac 라인', '시스템 모니터', '패널마다 한 번 (촬영 때)'),
    CELL_STATE:   ('S9', 'state', '시스템 모니터', '웹', '바뀔 때 + 2 Hz'),
    CELL_EVENT:   ('S10', 'default', '시스템 모니터', '웹', '로그 한 줄마다'),
}
SERVICES = {
    SPAWN_PANEL: ('S11', 'std_srvs/srv/Trigger', '시스템 모니터 -> Isaac 라인',
                  '레일 시작에 패널 한 장. 성공이면 message = {"panel_id": N}, 거절이면 message = 이유'),
    AMR_SHIP:    ('S12', 'std_srvs/srv/Trigger', '시스템 모니터 -> Isaac AMR',
                  '지금 반출 요청 (작업 끝, ⑩). 수락하면 두 팔이 물러난 뒤 떠난다'),
}

HEARTBEAT_S = {'state': 1.0}           # state 토픽은 바뀌지 않아도 이 간격으로 다시 보낸다 (S9 는 0.5 s)
OFFLINE_AFTER_S = 3.0                  # 받는 쪽: state 토픽이 이만큼 안 오면 그 PC 를 "끊김" 으로 본다


def qos(topic_or_kind):
    """토픽 이름이나 QoS 이름('state', 'latch', 'event', 'default')으로 rclpy QoSProfile."""
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    kind = TOPICS[topic_or_kind][1] if topic_or_kind in TOPICS else topic_or_kind
    depth, durable = {'state': (1, True), 'latch': (10, True), 'event': (100, False), 'default': (10, False)}[kind]
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if durable else DurabilityPolicy.VOLATILE)


# ------------------------------------------------------------------ 값 약속
STEPS = ['02', '03', '04', '05', '06', '07', '08', '09', '10', '11', '12', '13', '14']
DISPOSITIONS = ['OK', 'REPAIR', 'NG']
LABEL_TO_DISPOSITION = {0: 'OK', 1: 'NG', 2: 'REPAIR', 3: 'REPAIR'}   # 기본값 (설정으로 바꿀 수 있다). -1 (판정 못 함) -> REPAIR
UNITS_PER_PANEL = 6
OK_BUFFER_POCKETS = 6
AMR_SLOT_IDS = ['r0c0', 'r0c1', 'r0c2', 'r0c3', 'r1c0', 'r1c1', 'r1c2', 'r1c3']
AMR_SLOT_KIND = {'c0': 'NG', 'c1': 'REPAIR', 'c2': 'PRODUCT', 'c3': 'PRODUCT'}
AMR_RESERVED = []                      # v2: 8 자리 모두 로봇이 닿는다 (v1 은 ['r1c1', 'r1c2']). 적재는 r0 줄 먼저, 그다음 r1
AMR_POCKETS = {'NG': 6, 'REPAIR': 6, 'PRODUCT': 2}   # 트레이 하나의 포켓 수. v2 용량: NG 12, REPAIR 12, 완제품 8
# 포켓 번호 (Isaac 답 A-3 #2): 6 포켓 트레이(OK 버퍼, NG, REPAIR) 0 ~ 2 = -y 쪽 줄 (x 작은 쪽부터), 3 ~ 5 = +y 쪽 줄.
#                             완제품 트레이 0 = -y, 1 = +y
# 패널 (Isaac 답 A-3 #1, B-2): 사진 오른쪽 = 패널이 흐르는 방향 +x, 위 = +y, USB 위쪽.
#   row 0 = 유닛 0, 1, 2 = 사진의 아래 줄 (-y), row 1 = 유닛 3, 4, 5 = 위 줄. col 0 = 왼쪽.
#   참고 치수 (mm, 패널 가운데 기준). 실제 픽셀 값은 S5 로 받는다 (코드에 박지 않는다)
UNIT_SIZE_MM = (21.0, 51.0)
UNIT_PITCH_MM = (23.0, 59.0)                       # 유닛 중심 사이 (가로, 세로)
FIDUCIALS_MM = [(-40.5, -60.0), (40.5, -60.0), (-40.5, 60.0)]   # 사진에서 왼쪽 아래, 오른쪽 아래, 왼쪽 위
CELL_STATES = ['IDLE', 'RUNNING', 'WAIT_AMR', 'DONE', 'STOPPED', 'ERROR', 'ESTOP']   # CellStatus.state 와 같다
LINE_STATES = ['IDLE', 'RUNNING', 'ESTOP', 'ERROR']
LINE_STAGES = ['spawned', 'to_aoi', 'at_aoi', 'shuttle', 'cutting', 'clamping', 'pick_ready']
AMR_STATES = ['away', 'arriving', 'docked', 'departing', 'unloading', 'returning']
ROBOT_STATES = ['idle', 'busy', 'wait', 'error', 'estop']
NEST_STATES = ['empty', 'assembling', 'done', 'hold']
OWNERS = ['A', 'B']
BOARD_ID_RE = r'^[1-9][0-9]*-[0-5]$'             # "<panel_id>-<unit_index>"
ASSEMBLY_ITEM_RE = r'^asm-[1-9][0-9]*$'          # AMR 완제품 포켓의 item_id = "asm-<assembly_id>"


def board_id(panel_id, unit_index):
    return f'{panel_id}-{unit_index}'


def assembly_item(assembly_id):
    return f'asm-{assembly_id}'


def amr_slot_kind(slot):
    return AMR_SLOT_KIND[slot[2:]]


# ------------------------------------------------------------------ JSON 칸 (검사용 작은 스키마)
# 'int' 'num' 'str' 'bool' 'any' / 뒤에 ? = null 허용 / 키 뒤에 ? = 없어도 됨
# ('enum', [...])  ('re', 패턴)  ('range', lo, hi)  ('list', 칸, 길이|None)  ('map', 키목록|None, 칸)  {키: 칸} = 객체
BOARD = ('re', BOARD_ID_RE)
BOARD_N = ('re?', BOARD_ID_RE)
ITEM_N = ('re?', f'({BOARD_ID_RE[1:-1]})|({ASSEMBLY_ITEM_RE[1:-1]})')
STEP = ('enum', STEPS)
LABEL = ('range', -1, 3)
OWNER_N = ('enum?', OWNERS)

ROBOT = {'state': ('enum', ROBOT_STATES), 'task': 'str', 'step?': ('enum?', STEPS), 'item?': BOARD_N,
         'target?': 'str?', 'error?': 'str'}
NEST_SLOT = {'board_id': BOARD, 'seated': 'bool', 'err_xy_mm': 'num?', 'err_deg': 'num?', 'attempts': 'int'}
NEST = {'tripler': 'bool', 'assembly_id': 'int?', 'state': ('enum', NEST_STATES), 'fixed': 'bool',
        'slots': ('list', ('obj?', NEST_SLOT), 3)}
AMR_SLOT = {'kind': ('enum', ['NG', 'REPAIR', 'PRODUCT']), 'present': 'bool', 'reserved': 'bool',
            'pockets': ('list', ITEM_N, None)}

SCHEMA = {
    LINE_STATE: {
        'state': ('enum', LINE_STATES), 'active_steps': ('list', STEP, None), 'spawn_free': 'bool',
        'panels': ('list', {'panel_id': 'int', 'stage': ('enum', LINE_STAGES)}, None),
        'pick_station': {'panel_id': 'int?', 'clamped': 'bool', 'pick_ready': 'bool',
                         'picked': ('list', 'bool', UNITS_PER_PANEL), 'frame_removed': 'bool'},
        'message?': 'str',
    },
    AMR_STATE: {
        'state': ('enum', AMR_STATES), 'docked': 'bool', 'locked': 'bool', 'robots_clear': 'bool',
        'place_allowed': {'NG': 'bool', 'REPAIR': 'bool', 'PRODUCT': 'bool'},
        'slots': ('map', AMR_SLOT_IDS, AMR_SLOT), 'shipment_id': 'int', 'reason?': 'str', 'message?': 'str',
    },
    ROBOT_STATE: {
        'robots': {'A': ROBOT, 'B': ROBOT},
        'zones': {'ok_buffer': OWNER_N, 'amr_block': OWNER_N},
        'ok_buffer': ('list', BOARD_N, OK_BUFFER_POCKETS),
        'nest': ('list', NEST, 2), 'scrap_count': 'int', 'order?': 'str',
    },
    EVENT: {'src': ('enum', ['line', 'amr', 'robot']), 'seq': 'int', 'type': 'str'},   # + EVENT_FIELDS[type]
    PANEL_INFO: {
        'panel_id': 'int', 'board_type': ('enum', [PANEL_BOARD_TYPE]),
        'image': {'width': 'int', 'height': 'int', 'mm_per_px': 'num'},
        'units': ('list', {'unit_index': ('range', 0, 5), 'row': ('range', 0, 1), 'col': ('range', 0, 2),
                           'roi_px': ('list', 'num', 4), 'center_px': ('list', 'num', 2)}, UNITS_PER_PANEL),
        'fiducials_px': ('list', ('list', 'num', 2), 3), 'usb_up': 'bool',
    },
    UNIT_RESULTS: {
        'panel_id': 'int',
        'units': ('list', {'unit_index': ('range', 0, 5), 'label': LABEL, 'confidence': ('range', 0, 1),
                           'defects?': ('list', {'cls': 'str', 'box_px': ('list', 'num', 4), 'score': 'num'}, None)},
                  UNITS_PER_PANEL),
        'fiducial_offset?': ('obj?', {'dx_mm': 'num', 'dy_mm': 'num', 'dyaw_deg': 'num'}),
        'model?': 'str', 'elapsed_ms?': 'num',
    },
    DISPOSITION: {
        'panel_id': 'int', 'source': ('enum', ['vision', 'truth', 'mixed', 'manual']),
        'units': ('list', {'unit_index': ('range', 0, 5), 'disposition': ('enum', DISPOSITIONS), 'label': LABEL,
                           'confidence': ('range', 0, 1),
                           'reason': ('enum', ['vision', 'low_conf', 'no_result', 'truth', 'manual'])},
                  UNITS_PER_PANEL),
    },
    GROUND_TRUTH: {
        'panel_id': 'int',
        'units': ('list', {'unit_index': ('range', 0, 5), 'label': ('range', 0, 3), 'asset?': 'str'}, UNITS_PER_PANEL),
    },
    CELL_STATE: {
        'state': ('enum?', CELL_STATES), 'estop': 'bool',
        'job': {'job_id': 'int?', 'target': 'int', 'done': 'int'},
        'steps': {'active': ('list', STEP, None), 'done': ('list', STEP, None)},
        'panel': ('obj?', {'panel_id': 'int', 'units': ('list', {
            'unit_index': ('range', 0, 5), 'label': 'int?', 'disposition': ('enum?', DISPOSITIONS),
            'confidence': 'num?', 'state': ('enum', ['on_panel', 'at_pick', 'placed']), 'where?': 'str?'},
            UNITS_PER_PANEL)}),
        'ok_buffer': ('list', BOARD_N, OK_BUFFER_POCKETS),
        'nest': ('list', {'tripler': 'bool', 'assembly_id': 'int?', 'state': ('enum', NEST_STATES),
                          'slots': ('list', {'board_id?': BOARD, 'ok?': 'bool', 'err?': 'str'}, 3)}, 2),
        'amr': {'docked': 'bool', 'locked': 'bool', 'robots_clear': 'bool', 'state': ('enum', AMR_STATES),
                'slots': ('map', AMR_SLOT_IDS, {'present': 'bool', 'pockets': ('list', ITEM_N, None), 'reserved?': 'bool'})},
        'zones': {'ok_buffer': OWNER_N, 'amr_block': ('enum?', ['A', 'B', 'AMR'])},
        'robots': {'A': {'state': ('enum', ROBOT_STATES), 'task': 'str', 'detail?': 'str'},
                   'B': {'state': ('enum', ROBOT_STATES), 'task': 'str', 'detail?': 'str'}},
        'counts': {'OK': 'int', 'REPAIR': 'int', 'NG': 'int', 'product': 'int', 'hold': 'int', 'scrap': 'int'},
        'assemblies': ('list', {'assembly_id': 'int', 'boards': ('list', BOARD, None),
                                'state': ('enum', ['assembling', 'done', 'hold', 'placed', 'shipped']),
                                'where?': 'str', 'time?': 'str'}, None),
        'alerts': ('list', {'alert_id': 'int', 'unit_index': ('range', 0, 5), 'count': 'int',
                            'message': 'str', 'time': 'str'}, None),
        'sources?': {'line': 'bool', 'amr': 'bool', 'robot': 'bool', 'vision': 'bool'},
    },
    CELL_EVENT: {'level': ('enum', ['info', 'warn', 'error']), 'text': 'str', 'type?': 'str'},
}

# S4 사건 종류별 칸 (src 별로 쓸 수 있는 종류가 정해져 있다)
_PLACE = {'robot': ('enum', OWNERS), 'board_id': BOARD}
EVENT_FIELDS = {
    # 라인 (src = line)
    'panel_spawned': ('line', {'panel_id': 'int'}),
    'aoi_captured':  ('line', {'panel_id': 'int', 'stop_err_mm?': 'num'}),
    'panel_handed':  ('line', {'panel_id': 'int'}),                          # 04 셔틀 인계 끝
    'pick_ready':    ('line', {'panel_id': 'int'}),                          # 05 고정 + 조인트 해제 끝
    'frame_removed': ('line', {'panel_id': 'int'}),                          # 다음 패널을 받을 수 있다
    'line_error':    ('line', {'message': 'str', 'panel_id?': 'int?'}),
    # 로봇 (src = robot)
    'unit_picked':     ('robot', dict(_PLACE)),
    'unit_placed':     ('robot', {**_PLACE, 'disposition': ('enum', DISPOSITIONS), 'dest': ('enum', ['ok_buffer', 'amr']),
                                  'slot': ('enum?', AMR_SLOT_IDS), 'pocket': 'int'}),
    'unit_deferred':   ('robot', {**_PLACE, 'reason': 'str'}),                # 07: AMR 적재 불가 -> 두고 OK 부터
    'place_failed':    ('robot', {**_PLACE, 'reason': 'str'}),
    'frame_scrapped':  ('robot', {'robot': ('enum', OWNERS), 'panel_id': 'int'}),
    'tripler_fixed':   ('robot', {'robot': ('enum', OWNERS), 'nest': ('range', 0, 1), 'assembly_id': 'int'}),
    'board_taken':     ('robot', {**_PLACE, 'pocket': ('range', 0, 5)}),       # 로봇 B 가 OK 버퍼에서 집음
    'insert_attempt':  ('robot', {'robot': ('enum', OWNERS), 'assembly_id': 'int', 'slot': ('range', 0, 2),
                                  'board_id': BOARD, 'ok': 'bool', 'err_xy_mm': 'num', 'err_deg': 'num',
                                  'attempt': 'int', 'depth_mm?': 'num'}),
    'assembly_done':   ('robot', {'assembly_id': 'int', 'nest': ('range', 0, 1), 'boards': ('list', BOARD, 3),
                                  'result': ('enum', ['pass', 'hold']), 'reason?': 'str'}),
    'assembly_placed': ('robot', {'robot': ('enum', OWNERS), 'assembly_id': 'int', 'slot': ('enum', AMR_SLOT_IDS),
                                  'pocket': 'int'}),
    'robot_error':     ('robot', {'robot': ('enum', OWNERS), 'message': 'str', 'step?': ('enum?', STEPS)}),
    # AMR (src = amr)
    'amr_docked':       ('amr', {}),
    'tray_locked':      ('amr', {'locked': 'bool'}),
    'ship_requested':   ('amr', {'shipment_id': 'int', 'reason': ('enum', ['full', 'job_end', 'manual'])}),
    'amr_departed':     ('amr', {'shipment_id': 'int',
                                 'items': ('list', {'slot': ('enum', AMR_SLOT_IDS), 'pocket': 'int',
                                                    'item_id': ('re', ITEM_N[1])}, None)}),
    'amr_unloaded':     ('amr', {'shipment_id': 'int'}),
    'amr_returned':     ('amr', {'shipment_id': 'int'}),
    'amr_refused':      ('amr', {'reason': 'str'}),
    'tripler_supplied': ('amr', {'nest': ('list', ('range', 0, 1), None)}),   # 새 Tripler 를 네스트에 (누가 하는지 미정)
}


def _check(spec, val, path, out):
    if isinstance(spec, dict):
        if not isinstance(val, dict):
            out.append(f'{path}: 객체여야 함 ({type(val).__name__})')
            return
        for key, sub in spec.items():
            name, optional = (key[:-1], True) if key.endswith('?') else (key, False)
            if name not in val:
                if not optional:
                    out.append(f'{path}.{name}: 없음')
                continue
            _check(sub, val[name], f'{path}.{name}', out)
        return
    if isinstance(spec, str):
        nullable = spec.endswith('?')
        base = spec.rstrip('?')
        if val is None:
            if not nullable:
                out.append(f'{path}: null 이면 안 됨')
            return
        ok = {'int': isinstance(val, int) and not isinstance(val, bool),
              'num': isinstance(val, (int, float)) and not isinstance(val, bool),
              'str': isinstance(val, str), 'bool': isinstance(val, bool), 'any': True}[base]
        if not ok:
            out.append(f'{path}: {base} 여야 함 ({val!r})')
        return
    kind = spec[0]
    nullable = kind.endswith('?')
    kind = kind.rstrip('?')
    if val is None:
        if not nullable:
            out.append(f'{path}: null 이면 안 됨')
        return
    if kind == 'enum':
        if val not in spec[1]:
            out.append(f'{path}: {val!r} 는 {spec[1]} 중 하나여야 함')
    elif kind == 're':
        if not isinstance(val, str) or not re.fullmatch(spec[1].strip('^$'), val):
            out.append(f'{path}: {val!r} 가 형식 {spec[1]} 과 다름')
    elif kind == 'range':
        if not isinstance(val, (int, float)) or isinstance(val, bool) or not spec[1] <= val <= spec[2]:
            out.append(f'{path}: {val!r} 는 {spec[1]} ~ {spec[2]} 여야 함')
    elif kind == 'list':
        if not isinstance(val, list):
            out.append(f'{path}: 배열이어야 함')
            return
        if spec[2] is not None and len(val) != spec[2]:
            out.append(f'{path}: 길이 {len(val)} (약속 {spec[2]})')
        for i, v in enumerate(val):
            _check(spec[1], v, f'{path}[{i}]', out)
    elif kind == 'map':
        if not isinstance(val, dict):
            out.append(f'{path}: 객체여야 함')
            return
        for k, v in val.items():
            if spec[1] is not None and k not in spec[1]:
                out.append(f'{path}: 모르는 키 {k!r}')
                continue
            _check(spec[2], v, f'{path}.{k}', out)
    elif kind == 'obj':
        _check(spec[1], val, path, out)
    else:
        raise ValueError(f'스키마 오류: {spec!r}')


def check(topic, d):
    """d (dict) 가 topic 약속대로인지. 문제 목록을 돌려준다 ([] = 통과)."""
    out = []
    if not isinstance(d, dict):
        return [f'{topic}: JSON 객체가 아님']
    if d.get('v') != VERSION:
        out.append(f'v: {d.get("v")!r} (약속 {VERSION})')
    if not isinstance(d.get('t'), (int, float)) or isinstance(d.get('t'), bool):
        out.append('t: 유닉스 초(float)가 없음')
    if topic not in SCHEMA:
        return out + [f'{topic}: 약속에 없는 토픽']
    _check(SCHEMA[topic], d, '', out)
    if topic == EVENT and not out:
        typ = d['type']
        if typ not in EVENT_FIELDS:
            out.append(f'type: {typ!r} 는 약속에 없는 사건')
        else:
            src, fields = EVENT_FIELDS[typ]
            if d['src'] != src:
                out.append(f'src: {typ} 는 {src} 가 보낸다 ({d["src"]!r})')
            _check(fields, d, f'<{typ}>', out)
    if topic == AMR_STATE and not out:
        for slot, st in d['slots'].items():
            if st['kind'] != amr_slot_kind(slot):
                out.append(f'.slots.{slot}.kind: {st["kind"]} (약속 {amr_slot_kind(slot)})')
            if len(st['pockets']) != AMR_POCKETS[st['kind']]:
                out.append(f'.slots.{slot}.pockets: 길이 {len(st["pockets"])} (약속 {AMR_POCKETS[st["kind"]]})')
            if st['reserved'] != (slot in AMR_RESERVED):
                out.append(f'.slots.{slot}.reserved: 예비 자리는 {AMR_RESERVED}')
    if topic in (UNIT_RESULTS, DISPOSITION, GROUND_TRUTH, PANEL_INFO) and not out:
        idx = sorted(u['unit_index'] for u in d['units'])
        if idx != list(range(UNITS_PER_PANEL)):
            out.append(f'.units: unit_index 가 0 ~ 5 한 번씩이어야 함 ({idx})')
    return out


def dumps(d):
    """v, t 를 채워 JSON 글로 (ensure_ascii=False: 한글 그대로)."""
    body = {'v': VERSION, 't': round(time.time(), 3)}
    body.update(d)
    return json.dumps(body, ensure_ascii=False, separators=(',', ':'))


def loads(text):
    d = json.loads(text)
    if not isinstance(d, dict) or d.get('v') != VERSION:
        raise ValueError(f'SMT 약속 버전이 다름: v={d.get("v") if isinstance(d, dict) else "?"} (이 파일 {VERSION})')
    return d


def event(src, seq, typ, **fields):
    """S4 사건 dict. seq 는 src 마다 1 부터 1 씩 (빠진 번호 = 놓친 사건)."""
    return {'src': src, 'seq': seq, 'type': typ, **fields}


def empty_amr_slots():
    return {s: {'kind': amr_slot_kind(s), 'present': s not in AMR_RESERVED, 'reserved': s in AMR_RESERVED,
                'pockets': [None] * AMR_POCKETS[amr_slot_kind(s)]} for s in AMR_SLOT_IDS}


def usable_amr_slots(kind):
    """적재에 쓰는 자리 (예비 빼고, 가까운 줄 r0 먼저)."""
    return sorted(s for s in AMR_SLOT_IDS if amr_slot_kind(s) == kind and s not in AMR_RESERVED)


# ------------------------------------------------------------------ 예시 (문서와 같다. 자체 검사로 맞는지 확인)
_T = 1764570000.0
_MMPX = 0.14                                       # Isaac 답 A-3 #3: 약 0.14 mm/px (정확한 값은 S5)


def _px(x_mm, y_mm, w=1280, h=960):
    """패널 가운데 기준 mm -> 사진 픽셀 (패널이 사진 가운데, 위 = +y)"""
    return [round(w / 2 + x_mm / _MMPX, 1), round(h / 2 - y_mm / _MMPX, 1)]


def _unit_example(i):
    row, col = i // 3, i % 3
    cx, cy = _px((col - 1) * UNIT_PITCH_MM[0], (row - 0.5) * UNIT_PITCH_MM[1])
    w, h = UNIT_SIZE_MM[0] / _MMPX, UNIT_SIZE_MM[1] / _MMPX
    return {'unit_index': i, 'row': row, 'col': col, 'roi_px': [round(cx - w / 2, 1), round(cy - h / 2, 1), round(w, 1), round(h, 1)],
            'center_px': [cx, cy]}

EXAMPLES = {
    LINE_STATE: {
        'v': VERSION, 't': _T, 'state': 'RUNNING', 'active_steps': ['03', '05'], 'spawn_free': True,
        'panels': [{'panel_id': 3, 'stage': 'at_aoi'}, {'panel_id': 2, 'stage': 'pick_ready'}],
        'pick_station': {'panel_id': 2, 'clamped': True, 'pick_ready': True,
                         'picked': [True, True, False, False, False, False], 'frame_removed': False},
        'message': '패널 3 AOI 촬영',
    },
    AMR_STATE: {
        'v': VERSION, 't': _T, 'state': 'docked', 'docked': True, 'locked': True, 'robots_clear': False,
        'place_allowed': {'NG': True, 'REPAIR': True, 'PRODUCT': True},
        'slots': {**empty_amr_slots(),
                  'r0c0': {'kind': 'NG', 'present': True, 'reserved': False, 'pockets': ['2-4', None, None, None, None, None]},
                  'r0c2': {'kind': 'PRODUCT', 'present': True, 'reserved': False, 'pockets': ['asm-1', None]}},
        'shipment_id': 1, 'reason': '', 'message': '',
    },
    ROBOT_STATE: {
        'v': VERSION, 't': _T,
        'robots': {'A': {'state': 'busy', 'step': '07', 'task': 'NG 를 AMR 에 놓는 중', 'item': '2-4', 'target': 'AMR r0c0 p0'},
                   'B': {'state': 'wait', 'step': '12', 'task': 'OK 기다림 (슬롯 2)', 'item': None, 'target': None}},
        'zones': {'ok_buffer': None, 'amr_block': 'A'},
        'ok_buffer': [None, None, None, None, None, None],
        'nest': [{'tripler': True, 'assembly_id': 1, 'state': 'assembling', 'fixed': True,
                  'slots': [{'board_id': '2-0', 'seated': True, 'err_xy_mm': 0.08, 'err_deg': 0.1, 'attempts': 1},
                            {'board_id': '2-2', 'seated': True, 'err_xy_mm': 0.12, 'err_deg': 0.2, 'attempts': 2},
                            None]},
                 {'tripler': True, 'assembly_id': None, 'state': 'empty', 'fixed': False, 'slots': [None, None, None]}],
        'scrap_count': 1, 'order': 'default',
    },
    EVENT: {'v': VERSION, 't': _T, 'src': 'robot', 'seq': 17, 'type': 'unit_placed', 'robot': 'A', 'board_id': '2-4',
            'disposition': 'NG', 'dest': 'amr', 'slot': 'r0c0', 'pocket': 0},
    PANEL_INFO: {
        'v': VERSION, 't': _T, 'panel_id': 3, 'board_type': PANEL_BOARD_TYPE,
        'image': {'width': 1280, 'height': 960, 'mm_per_px': _MMPX},
        'units': [_unit_example(i) for i in range(6)],
        'fiducials_px': [_px(x, y) for x, y in FIDUCIALS_MM], 'usb_up': True,
    },
    UNIT_RESULTS: {
        'v': VERSION, 't': _T, 'panel_id': 3,
        'units': [{'unit_index': 0, 'label': 0, 'confidence': 0.97},
                  {'unit_index': 1, 'label': 2, 'confidence': 0.88,
                   'defects': [{'cls': 'missing', 'box_px': [512, 300, 40, 36], 'score': 0.88}]},
                  {'unit_index': 2, 'label': 0, 'confidence': 0.95}, {'unit_index': 3, 'label': 0, 'confidence': 0.55},
                  {'unit_index': 4, 'label': 1, 'confidence': 0.91}, {'unit_index': 5, 'label': 0, 'confidence': 0.96}],
        'fiducial_offset': {'dx_mm': 0.21, 'dy_mm': -0.08, 'dyaw_deg': 0.05}, 'model': 'yolov8n+patchcore', 'elapsed_ms': 640,
    },
    DISPOSITION: {
        'v': VERSION, 't': _T, 'panel_id': 3, 'source': 'vision',
        'units': [{'unit_index': 0, 'disposition': 'OK', 'label': 0, 'confidence': 0.97, 'reason': 'vision'},
                  {'unit_index': 1, 'disposition': 'REPAIR', 'label': 2, 'confidence': 0.88, 'reason': 'vision'},
                  {'unit_index': 2, 'disposition': 'OK', 'label': 0, 'confidence': 0.95, 'reason': 'vision'},
                  {'unit_index': 3, 'disposition': 'REPAIR', 'label': 0, 'confidence': 0.55, 'reason': 'low_conf'},
                  {'unit_index': 4, 'disposition': 'NG', 'label': 1, 'confidence': 0.91, 'reason': 'vision'},
                  {'unit_index': 5, 'disposition': 'OK', 'label': 0, 'confidence': 0.96, 'reason': 'vision'}],
    },
    GROUND_TRUTH: {
        'v': VERSION, 't': _T, 'panel_id': 3,
        'units': [{'unit_index': 0, 'label': 0}, {'unit_index': 1, 'label': 2, 'asset': 'PicoW_missing2'},
                  {'unit_index': 2, 'label': 0}, {'unit_index': 3, 'label': 0},
                  {'unit_index': 4, 'label': 1, 'asset': 'PicoW_Break3'}, {'unit_index': 5, 'label': 0}],
    },
    CELL_STATE: {
        'v': VERSION, 't': _T, 'state': 'RUNNING', 'estop': False,
        'job': {'job_id': 12, 'target': 2, 'done': 1},
        'steps': {'active': ['07', '12'], 'done': ['02', '03', '04', '05', '06', '10', '11']},
        'panel': {'panel_id': 2, 'units': [
            {'unit_index': i, 'label': lb, 'disposition': LABEL_TO_DISPOSITION[lb], 'confidence': 0.9,
             'state': st, 'where': wh}
            for i, (lb, st, wh) in enumerate([(0, 'placed', '조립체 #1 슬롯 0'), (2, 'placed', 'AMR r0c1 p0'),
                                             (0, 'placed', '조립체 #1 슬롯 1'), (0, 'at_pick', None),
                                             (1, 'at_pick', None), (0, 'at_pick', None)])]},
        'ok_buffer': [None] * 6,
        'nest': [{'tripler': True, 'assembly_id': 1, 'state': 'assembling',
                  'slots': [{'board_id': '2-0', 'ok': True, 'err': 'xy 0.08 mm · 0.1°'},
                            {'board_id': '2-2', 'ok': True, 'err': 'xy 0.12 mm · 0.2°'}, {}]},
                 {'tripler': True, 'assembly_id': None, 'state': 'empty', 'slots': [{}, {}, {}]}],
        'amr': {'docked': True, 'locked': True, 'robots_clear': False, 'state': 'docked',
                'slots': {s: {'present': s not in AMR_RESERVED, 'pockets': [None] * AMR_POCKETS[amr_slot_kind(s)]}
                          for s in AMR_SLOT_IDS}},
        'zones': {'ok_buffer': None, 'amr_block': 'A'},
        'robots': {'A': {'state': 'busy', 'task': 'NG 를 AMR 에 놓는 중', 'detail': '2-4 -> r0c0 p0'},
                   'B': {'state': 'wait', 'task': 'OK 기다림 (슬롯 2)'}},
        'counts': {'OK': 4, 'REPAIR': 1, 'NG': 1, 'product': 0, 'hold': 0, 'scrap': 0},
        'assemblies': [{'assembly_id': 1, 'boards': ['2-0', '2-2'], 'state': 'assembling', 'where': '네스트 0',
                        'time': '15:20:11'}],
        'alerts': [], 'sources': {'line': True, 'amr': True, 'robot': True, 'vision': True},
    },
    CELL_EVENT: {'v': VERSION, 't': _T, 'level': 'info', 'text': '로봇 A: 2-4 (NG) -> AMR r0c0 p0', 'type': 'unit_placed'},
}
EVENT_EXAMPLES = {   # 사건 종류마다 하나 (src, seq 는 검사 때 채움)
    'panel_spawned': {'panel_id': 3}, 'aoi_captured': {'panel_id': 3, 'stop_err_mm': 0.4},
    'panel_handed': {'panel_id': 3}, 'pick_ready': {'panel_id': 3}, 'frame_removed': {'panel_id': 3},
    'line_error': {'message': '패널이 AOI 스토퍼에서 3 mm 넘게 벗어남', 'panel_id': 3},
    'unit_picked': {'robot': 'A', 'board_id': '3-0'},
    'unit_placed': {'robot': 'A', 'board_id': '3-0', 'disposition': 'OK', 'dest': 'ok_buffer', 'slot': None, 'pocket': 2},
    'unit_deferred': {'robot': 'A', 'board_id': '3-4', 'reason': 'AMR 도킹 전'},
    'place_failed': {'robot': 'A', 'board_id': '3-4', 'reason': '흡착 놓침'},
    'frame_scrapped': {'robot': 'A', 'panel_id': 3},
    'tripler_fixed': {'robot': 'B', 'nest': 0, 'assembly_id': 4},
    'board_taken': {'robot': 'B', 'board_id': '3-0', 'pocket': 2},
    'insert_attempt': {'robot': 'B', 'assembly_id': 4, 'slot': 0, 'board_id': '3-0', 'ok': True,
                       'err_xy_mm': 0.08, 'err_deg': 0.1, 'attempt': 1, 'depth_mm': 6.0},
    'assembly_done': {'assembly_id': 4, 'nest': 0, 'boards': ['3-0', '3-2', '3-3'], 'result': 'pass'},
    'assembly_placed': {'robot': 'B', 'assembly_id': 4, 'slot': 'r0c2', 'pocket': 0},
    'robot_error': {'robot': 'B', 'message': '정렬 3 회 실패', 'step': '11'},
    'amr_docked': {}, 'tray_locked': {'locked': True},
    'ship_requested': {'shipment_id': 2, 'reason': 'full'},
    'amr_departed': {'shipment_id': 2, 'items': [{'slot': 'r0c2', 'pocket': 0, 'item_id': 'asm-4'},
                                                  {'slot': 'r0c0', 'pocket': 0, 'item_id': '3-4'}]},
    'amr_unloaded': {'shipment_id': 2}, 'amr_returned': {'shipment_id': 2},
    'amr_refused': {'reason': '두 팔이 AMR 위에서 물러나지 않음'}, 'tripler_supplied': {'nest': [0, 1]},
}


def _selftest():
    bad = 0
    for topic, ex in EXAMPLES.items():
        p = check(topic, ex)
        bad += bool(p)
        print(('PASS ' if not p else 'FAIL ') + topic + ('' if not p else f'  {p}'))
    for typ, fields in EVENT_FIELDS.items():
        ex = {'v': VERSION, 't': _T, **event(fields[0], 1, typ, **EVENT_EXAMPLES[typ])}
        p = check(EVENT, ex)
        bad += bool(p)
        if p:
            print(f'FAIL event {typ}  {p}')
    print(f'사건 {len(EVENT_FIELDS)} 종 검사')
    # 일부러 틀린 것이 걸리는지
    wrong = json.loads(json.dumps(EXAMPLES[AMR_STATE]))
    wrong['slots']['r0c0']['pockets'] = [None] * 5
    wrong['slots']['r1c1']['reserved'] = not wrong['slots']['r1c1']['reserved']   # 약속과 반대
    assert len(check(AMR_STATE, wrong)) == 2, check(AMR_STATE, wrong)
    wrong = {**EXAMPLES[EVENT], 'board_id': '3-7'}
    assert check(EVENT, wrong), '유닛 7 이 걸려야 함'
    wrong = {**EXAMPLES[UNIT_RESULTS], 'units': EXAMPLES[UNIT_RESULTS]['units'][:5]}
    assert check(UNIT_RESULTS, wrong)
    print('틀린 예 3 개 걸림 확인')
    print('결과:', 'PASS' if not bad else f'FAIL {bad}')
    return 0 if not bad else 1


if __name__ == '__main__':
    if '--table' in sys.argv:
        for name, (no, q, frm, to, when) in TOPICS.items():
            print(f'{no:4} {name:28} {q:8} {frm} -> {to} ({when})')
        for name, (no, typ, who, what) in SERVICES.items():
            print(f'{no:4} {name:28} {typ}  {who}: {what}')
        sys.exit(0)
    if '--example' in sys.argv:
        print(json.dumps(EXAMPLES[sys.argv[sys.argv.index('--example') + 1]], ensure_ascii=False, indent=2))
        sys.exit(0)
    sys.exit(_selftest())
