# ⑧ /conveyor/arrived  Isaac Sim -> cell_manager: PCB 가 이 자리에 왔다 (자리마다 한 번)
uint8 PLACE_INSPECT=1        # 검사 박스에서 사진을 찍었다 (⑥ 과 같이)
uint8 PLACE_DIVERTER=2       # 분기 앞에서 경로(⑮)를 기다린다 (Isaac 이 MAIN 을 세움)
uint8 PLACE_PICK=3           # 로봇팔 앞 정지점에 왔다 (Isaac 이 PICK 을 세움)
uint8 PLACE_TRAY=4           # 분기 벨트 끝 폐기 상자에 들어갔다 (이름은 그대로)
int32 pcb_id
uint8 line_id
uint8 place
