# ④ /conveyor/run  cell_manager -> Isaac Sim: 벨트 구간 켜기 / 끄기
uint8 ZONE_ALL=0
uint8 ZONE_MAIN=1            # 투입 -> 검사 -> 분기 앞
uint8 ZONE_PICK=2            # 분기 -> 로봇팔 앞 (정상 / 수리)
uint8 ZONE_BRANCH=3          # 분기 -> 폐기 상자
uint8 line_id                # 0 = 모든 벨트, 1 ~ 3 = 그 벨트
uint8 zone                   # 0 = 그 벨트의 모든 구간
bool run
