# StartJob 의 한 줄: "이 보드를 이 결함으로 몇 장, 어느 벨트에"
string board_type            # "" = 기본 보드 (picow)
int8 label -1                # -1 = 무작위 (기본값), 0 정상, 1 파손, 2 누락, 3 조립불량
int32 count
uint8 line_id                # 0 = 자동 (비어 있는 벨트 아무거나), 1 ~ 3 = 그 벨트만
