# label = 보드가 가는 곳 (v0.3.2: 번호와 상수 이름은 그대로, 뜻과 가는 곳이 바뀜)
uint8 NORMAL=0               # 정상          -> 로봇팔 -> AMR 트레이 0
uint8 DAMAGED=1              # 폐기 (파손)   -> 분기 벨트 -> 폐기 상자
uint8 MISSING=2              # 수리 (부품 누락) -> 로봇팔 -> AMR 트레이 2
uint8 MISASSEMBLED=3         # 수리 (조립 불량) -> 로봇팔 -> AMR 트레이 3
int32 pcb_id
uint8 label
float32 confidence