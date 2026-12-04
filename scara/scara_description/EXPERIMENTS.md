# 흡착 그리퍼 실험 안내

목표: (1) 흡착 세기를 바꿔도 Pico W 를 안정적으로 드는지, (2) 컵 2개를 RP2040 + RF 실드에 둔 것이 왜 맞는지를 시뮬레이션 숫자로 보인다. (3) 그 숫자를 흡착 그리퍼 업체 설계 기준(Schmalz, SMC)과 PCB 흡착 연구에 견줘 본다 ([산업 기준·연구와 비교](#산업-기준연구와-비교)).

![그리퍼 미리보기: 2컵 흡착 그리퍼와 Pico W 위 컵 자리 (컵 A = RP2040, 컵 B = RF 실드, 피치 13.85 mm)](gripper_preview.png)

![배치별 컵 자리 (빨간 원 = 컵, 초록 = 밀봉 가능). 2026-12-04 Ø5 실행](experiments/20261204_081625_cases_cupA5/figures/fig_configs.png)

## 한 번에 돌리기

```bash
bash ~/scara_description/run_experiments.sh
```

약 10 분. 순서: 실험 0 → 흡착 세기 스윕 → 부품 누락 보드 → 트러블슈팅 사례 → 그림. 실행마다 새 폴더 `experiments/<날짜_시각>_all/` 에 명령·그리퍼 설정 사본·sha256·로그·결과가 남고 (덮어쓰지 않음), 그림은 그 안의 `figures/` (사례별 그림은 `figures/cases/`). (창 없이 돈다)

**그리퍼 설계 기록**: 2026-12-04 컵 A Ø6 → Ø5 (밀봉 여유 ±0.5 → ±1.0 mm, 셀의 위치 오차 0.5~1.2 mm 때문. 사용자 결정). 이전 설계는 `versions/20261204_cupA6_before/` (되돌리는 법은 그 안 README). 비교용 배치 `two_cup_a6`.
같은 날 로봇 USD 의 부착점을 고쳤다: 컵 A 는 흡착 방향만 잠그고 (컵 B 가 자세를 잡음), 컵마다 힘 한계 = 두 컵 흡착력 합. 두 컵을 모두 강체로 잠그면 서로 버티다 컵 A 가 끊겼다 붙기를 반복했고, 놓기와 겹치면 보드가 그리퍼를 따라 올라갔다 (`experiments/20261204_082715_cell_release_fix/NOTE.md`). 실험(`suction_experiments.py`)은 자체 원주 4점 모델을 써서 영향 없음.

## 트러블슈팅 사례 (`--exp cases`)

이번 작업에서 실제로 겪은 문제를 **고치기 전 / 고친 후** 같은 조건으로 다시 돌린다. 사례 정의: `tools/troubleshoot_cases.py`

| 사례 | 문제 | 고치기 전 → 고친 후 (짧은 시험 결과) |
|---|---|---|
| M1 | 시뮬레이션 모델: 흡착점 하나가 회전에 무한히 버틴다 | yaw 미끄러짐 0.0016° (비현실) → 원주 4점 모델 23.5° |
| T1 | J3 처짐으로 컵이 RP2040 을 파고든다 | 입술-칩 간격 −0.506 mm → +0.300 mm |
| T2 | 놓는 순간 보드가 튕겨 나간다 | 놓은 오차 1.56 mm → 0.0001 mm |
| T3 | 들어 올리는 순간 떨어진다 (약한 흡착 + 빠른 상승) | drop_lift → success |
| T4 | 컵 1개(Ø5)로 빠르게 옮기다 떨어진다 (운전 진공 60 kPa) | drop_move → 2컵 success |
| T5 | 흡착 위치가 무게중심에서 멀다 (맨 PCB 끝) | drop_move → 2컵 success |
| T6 | 부품이 빠진 보드를 정상으로 판정한다 | "정상 (옮김)" → "불량 의심 (컵 A 안 붙음)" |

```bash
cd ~/scara_description && ~/isaacsim/python.sh tools/suction_experiments.py --exp cases --out experiments/$(date +%Y%m%d_%H%M%S)_cases
```

사례 하나를 창으로 보기 (고치기 전 → 고친 후 순서로 돈다):

```bash
cd ~/scara_description && ~/isaacsim/python.sh tools/suction_experiments.py --exp cases --case T4 --gui --out experiments/gui_case
```

결과 (`--out` 폴더. 그림: `python3 tools/plot_experiments.py --cases <그 폴더> --out <그 폴더>/figures` → `figures/cases/`)
(위 표는 2026-12-04 Ø5 실행 `experiments/20261204_081625_cases_cupA5/` 의 값)
- `T4/before_hold.png`, `before_end.png`, `after_hold.png`, `after_end.png`: 들고 있을 때 / 끝난 뒤 장면
- `figures/cases/T4_compare.png`: 위 4장 + 결과 상자 + 원인·조치 한 장 (슬라이드용)
- `figures/cases/T4_forces.png`: 고치기 전/후 필요한 힘 vs 흡착력 한계
- `figures/cases/fig_cases.png`: 사례 전체 전/후 수치 한 장
- `summary.md` 의 "트러블슈팅 사례" 표: 증상 · 원인 · 조치 · 전/후 결과
- 화면 속 그리퍼는 항상 컵 2개 모양이다. 실제로 흡착에 쓴 컵은 그림의 "흡착에 쓴 컵" 으로 본다

![사례 7개의 고치기 전(빨강) → 고친 후(초록) 수치 (2026-12-04 Ø5)](experiments/20261204_081625_cases_cupA5/figures/cases/fig_cases.png)

![사례 T4: 컵 1개(Ø5)는 빠른 이동 중 떨어지고(위), 2컵은 버틴다(아래)](experiments/20261204_081625_cases_cupA5/figures/cases/T4_compare.png)

사례 더하기: `tools/troubleshoot_cases.py` 의 `CASES` 에 하나 추가 (before / after 에 배치·흡착 세기·동작과 바꿀 값). 바꿀 수 있는 값은 파일 맨 위 설명 참고.

## 그리퍼 모양·색 바꾸기 (STEP)

1. STEP 만들기 (이미 `cad/gripper.step` 이 있다. 치수 파일에서 다시 만들 때만)
   ```bash
   bash ~/scara_description/tools/export_gripper_step.sh
   ```
2. FreeCAD 에서 `cad/gripper.step` 을 열어 고치고 STEP 으로 다시 저장 (같은 이름이든 새 이름이든)
   - 트리: `gripper` 아래 `frame` (hub, manifold) / `compliance` (comp_*, fitting_*) / `cups` (adapter_*, stem_*, cup_a, cup_b)
   - **`cup_a`, `cup_b` 이름은 바꾸지 말 것**: 이 부품의 맨 아랫면이 흡착점(컵 입술)이 된다
   - 새 부품은 이름 앞부분으로 재질이 정해진다: `cup_` 고무, `adapter_`·`stem_` 황동, `comp_`·`fitting_` 강, 그 밖 알루미늄
   - 단위 mm, 원점 = 샤프트 아랫면 중심 (+z 위). 원점을 옮기면 로봇에 붙는 자리도 옮겨진다
3. 색은 `gripper_style.json` 에서 (묶음별 `color` 0~1, `metallic`, `roughness`). 콘솔 FreeCAD 가 STEP 색을 못 읽어서 따로 둔다
4. 다시 적용 (STEP → 메시·질량·컵 위치 → URDF → USD → 미리보기)
   ```bash
   bash ~/scara_description/tools/apply_gripper_step.sh cad/gripper.step
   ```
5. 확인: `gripper_preview.png`, 창으로 `~/isaacsim/python.sh tools/test_gripper_pick.py --gui`

주의: 실험의 흡착점 위치는 `tools/suction_configs.py` (보드 좌표) 에서 정한다. STEP 에서 컵을 옮기면 `CONFIGS` 의 컵 위치도 같이 고쳐야 실험과 모양이 맞는다. 질량·충돌(부품 외곽 상자)은 STEP 에서 다시 계산된다.

## 집기 확인 시험 (사진·GIF)

```bash
cd ~/scara_description && ~/isaacsim/python.sh tools/test_gripper_pick.py --image --gif
```

`experiments/<날짜_시각>_pick/` 에 command.txt, gripper_params.json, gripper_version.txt (USD sha256), report.json, hold.png, place.png, success.gif (실패면 fail.gif) 가 남는다. `--missing-rp2040` 이면 RP2040 이 없는 보드로 컵별 판정(partial)을 확인한다. 약 40 초.

![정상 보드를 들고 있는 장면 (판정 ok, 미끄러짐 0.004 mm). experiments/20261204_081422_pick/hold.png](experiments/20261204_081422_pick/hold.png)

![RP2040 이 없는 보드: 컵 A 가 안 붙어 partial(누락 의심)로 판정. experiments/20261204_081508_pick_missing/hold.png](experiments/20261204_081508_pick_missing/hold.png)

## 창으로 보기 (`--gui`)

Isaac Sim 창을 띄워 로봇이 움직이는 것을 본다. 물리 스텝마다 그려서 느리지만 결과 숫자는 창 없이 돌릴 때와 같다. 끝나도 창은 열려 있고, 창을 닫으면 종료된다.

```bash
cd ~/scara_description && ~/isaacsim/python.sh tools/test_gripper_pick.py --gui
```

실험 조건 몇 개만 골라서 보기 (전체 스윕을 창으로 돌리면 오래 걸린다):

```bash
cd ~/scara_description && ~/isaacsim/python.sh tools/suction_experiments.py --exp sweep --configs rp2040_only,two_cup --dp 10 --motions move:0.15 --gui --out experiments/gui_view
```

- 시점은 집는 테이블을 비스듬히 내려다보게 잡아 둔다. 마우스로 돌려 보면 된다 (Alt + 왼쪽 드래그: 회전, 휠: 확대)
- 짧은 시험에서 `move:0.15` 는 10 kPa 에서 두 배치 모두 옮기다 떨어졌고 60 kPa 에서는 둘 다 버텼다. 한쪽만 떨어지는 장면을 보려면 전체 실험의 `fig_success_map.png` 에서 그런 흡착 세기를 골라 `--dp` 에 넣는다

## 파일

| 파일 | 하는 일 |
|---|---|
| `tools/suction_configs.py` | 컵 배치 정의 (`CONFIGS`), 밀봉 가능 검사, 흡착 세기 → 힘 한계. 배치를 더하려면 여기만 고친다 |
| `tools/suction_experiments.py` | Isaac Sim 실험. `--exp calib` (실험 0), `--exp sweep` (실험 1·2), `--exp cases` (트러블슈팅 사례). `--gui` 로 창 |
| `tools/troubleshoot_cases.py` | 트러블슈팅 사례 정의 (증상·원인·조치, 고치기 전/후 설정) |
| `tools/gripper_dims.py` | 그리퍼 치수 (STEP 과 메시가 같이 쓴다) |
| `tools/gripper_cad.py`, `export_gripper_step.sh`, `apply_gripper_step.sh` | 그리퍼 STEP 내보내기 / 고친 STEP 다시 적용 |
| `gripper_style.json` | 그리퍼 색 |
| `tools/vacuum_gripper.py` | 다른 프로젝트(예: `~/scara_cell`)에서 그리퍼를 쓰는 클래스. 로봇 USD 의 컵별 Surface Gripper (`SurfaceGripper_a`, `SurfaceGripper_b`) 를 묶어 켜기·끄기·컵별 상태·누락 판정 |
| `tools/plot_experiments.py` | 그림 + 요약표 (시스템 `python3`) |
| `tools/industry_compare.py` | 산업 기준(Schmalz, SMC)·연구와 비교 그림 6장 + `numbers.json` (시스템 `python3`). 새 시험 결과는 파일 안 `RESULTS` 에 더한다 |
| `run_experiments.sh` | 위 순서 전부 |

## 실험 구성

**실험 0 – Surface Gripper 성질** (`experiments/calib/`)
시뮬레이션 흡착 모델이 무엇을 반영하고 무엇을 무시하는지 먼저 확인한다. 이 결과가 실험 1·2 모델의 근거다.
- 0a: 힘 한계가 작동하는지, 실행 중 바꾼 값이 먹는지, 부착점끼리 힘이 고르게 나뉘는지
- 0c / 0d: 회전을 잠근 점 하나는 토크·모멘트를 무한히 버틴다 → 컵을 "회전을 푼 원주 4점"으로 모델링해야 컵 개수·위치 차이가 보인다

![컵 접촉 모델: 한 점(잠금)은 토크를 무한히 버티고, 원주 4점은 토크가 전단력으로 바뀌어 한계를 넘으면 미끄러진다. Dex-Net 3.0 의 '접촉 링' 모델과 같은 생각](experiments/20261204_083258_industry_compare/fig_ind_ring_model.png)

**실험 1·2 – 흡착 세기 × 동작 × 배치** (`experiments/sweep_main/`, `sweep_missing/`)
- 흡착 세기: 2 ~ 60 kPa (컵 면적 x 진공, 유효 지름 80 %)
- 동작: `hang` (들고 2 s), `move:T` (T 초에 옮기며 90° 회전), `spin:T` (T 초에 J4 180° — 회전 토크가 가장 크다)
- 배치 (`fig_configs.png`): two_cup (현재), rp2040_only, shield_only, usb_only, bare_pcb_end, crystal_only (밀봉 불가 예), two_cup_degraded (B 가 샘), missing_rp2040 (부품 누락 보드)
- 판정: 성공 = 끝까지 붙어 있고 미끄러짐 < 0.1 mm · 0.1°, 놓은 오차 < 0.2 mm · 0.1°

## 결과 읽기

| 그림 / 파일 | 보는 것 |
|---|---|
| `fig_success_map.png` | 배치마다 어느 흡착 세기 · 동작에서 떨어지기 시작하는지 |
| `fig_min_dp.png` | 배치별 최소 흡착 세기. **낮을수록 여유가 크다.** 60 kPa ÷ 이 값 = 안전율 |
| `summary.md` | 위 숫자 표, 컵별 상태 (missing_rp2040 에서 컵 A 만 Open → 컵별 감지 가능), 실험 0 결론 |
| `sweep_*/hold_*.png`, `fail_*.png` | 들고 있는 장면, 첫 실패 장면 |
| `sweep_*/sweep.csv` | 모든 시행의 원자료 (컵 흡착력 한계, 필요한 최대 힘 열 포함) |
| `sweep_*/traces/*.npz` | 시행마다 보드 궤적과 필요한 힘 (시간 순) |

아래 두 그림은 2026-12-03 짧은 확인(10·60 kPa 두 값, 이때 컵 A 는 Ø6) 결과다. 컵 A Ø5 로 전체 스윕을 다시 돌리면 새 시험 폴더의 `figures/` 에 같은 이름으로 생긴다.

![배치 × 동작 × 흡착 세기 성공 지도 (초록 성공, 노랑 미끄러짐, 빨강 떨어짐). 2026-12-03, 컵 A Ø6](experiments/figures/fig_success_map.png)

![배치별 최소 흡착 세기. 낮을수록 여유가 크다. 2026-12-03, 컵 A Ø6](experiments/figures/fig_min_dp.png)

### 힘 그래프

흡착 관절 안의 힘은 시뮬레이션에서 직접 읽을 수 없다. 그래서 **보드의 움직임에서 그리퍼가 보드에 줘야 했던 힘**을 거꾸로 구한다 (`tools/suction_forces.py`): 수직 = m(a_z + g), 수평 = m|a_xy|, 회전 토크 = I·α.

| 그림 | 보는 것 |
|---|---|
| `fig_force_vs_dp.png` | 흡착 세기 → 컵 흡착력 (Ø6, Ø8 기준선) 직선과 동작별 필요한 최대 힘. 만나는 점 = 이론상 버티기 시작하는 흡착 세기 |
| `fig_force_timeline.png` | two_cup 의 시간별 필요한 힘 vs 컵 한계 (위: 수직, 가운데: 수평, 아래: 회전 토크) |
| `fig_force_timeline_fail.png` | 떨어진 시행. 검은 세로선 = 떨어진 순간 |
| `fig_force_diagram.png` | 힘 도식: 컵 흡착력(파랑), 무게, 수평 관성력(주황), 회전 토크(보라) |

**등가 수평 (보라 점선)**: 컵이 무게중심에서 떨어져 있으면 수평 관성력 × 거리가 컵 중심을 도는 토크가 된다 (맨 PCB 끝: 0.16 N × 21.5 mm ≈ 3.4 mN·m). 이걸 부착점 힘으로 바꿔 수평력에 더한 값이다 (볼트 군 식, 근사). 짧은 시험에서 rp2040_only 와 bare_pcb_end 는 이 선이 한계를 넘는 순간 떨어졌다. two_cup 은 회전 동작에서 이 값이 컵 1개의 약 절반이었다 (0.078 대 0.160 N).
단, 근사라서 맞지 않는 경우도 있다: shield_only 는 넘었는데 버텼고, usb_only 는 안 넘었는데 떨어졌다 (기울이는 모멘트 쪽으로 보인다). 그래서 이 선은 **경향을 설명하는 용도**로 쓰고, 성공·실패 판정은 시뮬레이션 결과를 따른다.

![힘 도식: 컵 흡착력(파랑), 무게, 수평 관성력(주황), 회전 토크(보라)](experiments/figures/fig_force_diagram.png)

![흡착 세기 → 컵 흡착력 직선과 동작별 필요한 최대 힘 (2026-12-03, 컵 A Ø6)](experiments/figures/fig_force_vs_dp.png)

![two_cup 의 시간별 필요한 힘 vs 컵 한계 (위: 수직, 가운데: 수평, 아래: 회전 토크)](experiments/figures/fig_force_timeline.png)

![떨어진 시행의 시간별 힘. 검은 세로선 = 떨어진 순간](experiments/figures/fig_force_timeline_fail.png)

## 산업 기준·연구와 비교

시뮬레이션 숫자가 현장에서 쓰는 설계 기준으로 봐도 맞는지 확인한다. 그림과 숫자는 `tools/industry_compare.py` 가 만든다 (시스템 `python3`, Isaac Sim 필요 없음, 약 3 초). 이번 결과: `experiments/20261204_083258_industry_compare/` (`numbers.json` 에 모든 값).

```bash
cd ~/scara_description && python3 tools/industry_compare.py
```

### 참고한 기준과 연구

| 출처 | 무엇 | 우리에게 쓴 것 |
|---|---|---|
| Schmalz, "Theoretical holding force of a suction cup" [1] | 하중 경우 I·II·III 식, 안전율 S, 마찰계수 μ | 필요한 힘 계산 식. S ≥ 1.5 (매끈한 면 최소), μ = 0.5 (마른 금속·유리 등), 0.2~0.3 (젖은 면), 0.1~0.3 (기름 묻은 면) |
| Schmalz, "Design of the suction cup" [2] | F = Δp × A (유효 흡착 면적), 권장 S ≥ 2, 독일 산재예방규정(UVV) S ≥ 1.5, 회전·스윙 동작 S ≥ 2.5 | 안전율 기준선 1.5 / 2.0 / 2.5 |
| Schmalz, 전자 산업 PCB 취급 [3] | PCB 에는 지름 15 mm 미만 컵, 정전기 방전용 NBR-ESD 재질, 자국 적은 HT1 재질 | 컵 지름 Ø5·Ø8 이 권장 범위 안. 실물 컵 재질 선택 기준 |
| SMC 진공 패드 선정 [4] | 이론 들기 힘 = 진공 × 패드 면적, 안전율 수평 들기 4 / 수직 면 들기 8 | 정적 들기 기준 |
| Sheik Azmi 외, IJEEE 2025 [5] | PCB(SATA M.2 6 g, mSATA 7 g, SATA Slim 15 g) 진공 그리퍼 집기 시험. 도전성 NBR 컵, Piab 이젝터, 보드마다 8회 | 비슷한 무게 PCB 의 실측 사례. 공급 압력 0.1~0.2 MPa 에서 0/8, 0.25 MPa 에서 8/8 · 6/8 · 3/8, 0.3 MPa 에서 모두 8/8 |
| Mahler 외, Dex-Net 3.0, ICRA 2018 [6] | 흡착 컵을 '입술 원주의 접촉 링'으로 모델링. 마찰·비틀림 마찰·탄성 모멘트 한계 | 컵을 한 점이 아니라 원주 4점으로 둔 근거 (실험 0, 사례 M1) |

### 우리 동작은 어느 하중 경우인가

![Schmalz 하중 경우 I·II·III. 우리 SCARA 는 컵이 아래를 보고 수평으로 빠르게 옮기므로 II (들어 올릴 때는 I)](experiments/20261204_083258_industry_compare/fig_ind_load_cases.png)

SCARA 는 컵이 아래를 보고 보드를 수평으로 옮긴다. 그래서 **하중 경우 II** `F = m·(g + a/μ)·S` 가 가장 크다. 수평 관성력을 컵 흡착력이 만든 마찰로만 버티기 때문이다 (μ 로 나눈다). 넣은 값: 보드 10 g, 가속도 4.36 g (`move:0.15` 최대, `sweep.csv` 의 `peak_acc_g`), μ = 0.5.

| 하중 경우 (S = 1) | 필요한 힘 |
|---|---|
| 무게만 (정지) | 0.098 N |
| I 들어 올리기 (같은 가속도가 위로) | 0.53 N |
| II 옮기기, μ = 0.5 | **0.95 N** |
| II 옮기기, μ = 0.3 (보수적) | 1.52 N |

### 60 kPa 에서 배치별 안전율

![60 kPa 에서 배치별 안전율. 왼쪽: Schmalz 하중 경우 II, 오른쪽: SMC 정적 들기 기준](experiments/20261204_083258_industry_compare/fig_ind_safety.png)

컵 힘은 두 가지로 셌다. **공칭**: 컵 지름 전체 면적 (업체 카탈로그 방식). **유효 80 %**: 시뮬레이션과 같은 유효 지름 80 % (면적 64 %, 입술이 눌려 실제 진공 면적이 줄어드는 것을 보수적으로 본 값).

| 배치 | 컵 힘 공칭 / 유효 (N) | S (μ 0.5) 공칭 / 유효 | S (μ 0.3) 공칭 / 유효 | SMC (힘 ÷ 무게) | 시뮬레이션 (60 kPa, move:0.15) |
|---|---|---|---|---|---|
| 2컵 Ø5+Ø8 (현재) | 4.19 / 2.68 | **4.4 / 2.8** | 2.8 / 1.8 | 43배 | 성공 |
| 2컵 Ø6+Ø8 (이전) | 4.71 / 3.02 | 4.9 / 3.2 | 3.1 / 2.0 | 48배 | 성공 |
| 1컵 Ø5 (RP2040) | 1.18 / 0.75 | 1.2 / 0.8 | 0.8 / 0.5 | 12배 | **떨어짐** |
| 1컵 Ø8 (RF 실드) | 3.02 / 1.93 | 3.2 / 2.0 | 2.0 / 1.3 | 31배 | 성공 |

읽는 법
- **현재 2컵은 Schmalz 권장 S ≥ 2 와 회전 동작 기준 S ≥ 2.5 를 둘 다 넘는다** (μ 0.5 기준, 유효 면적으로도 2.8).
- **1컵 Ø5 는 산업 기준으로도 탈락이다** (공칭 1.2 < 최소 1.5). 시뮬레이션에서 60 kPa 에도 떨어진 사례 T4 와 같은 결론이다. 컵 B 를 더한 이유를 업체 기준으로도 설명할 수 있다.
- **SMC 정적 기준(4배)은 모든 배치가 크게 넘는다.** 10 g 보드는 무게만 보면 아주 가볍다. 이 셀에서 문제는 무게가 아니라 **빠른 이동의 관성력**이다. 그래서 가속도를 직접 넣는 Schmalz 하중 경우 II 가 맞는 기준이다.

### 시뮬레이션 경계와 Schmalz S = 2 가 거의 겹친다

![진공 → 컵 힘 (실선 공칭, 점선 유효 80 %)과 Schmalz 하중 경우 II 필요한 힘 (S = 1, 1.5, 2, 2.5). 점은 시뮬레이션 결과](experiments/20261204_083258_industry_compare/fig_ind_force_vs_dp.png)

- 2컵은 40 kPa 에서 미끄러지고 (유효 면적 기준 S = 1.9), 50 kPa 부터 버텼다 (S = 2.3). **시뮬레이션이 버티기 시작한 곳이 Schmalz 권장 S = 2 선과 거의 같다.** S = 1 (힘이 겨우 같은 곳)이 아니라 S = 2 근처에서 갈린 것은, 산업 식에 없는 **무게중심에서 떨어진 컵에 걸리는 토크**를 시뮬레이션이 원주 4점으로 반영하기 때문으로 본다 (사례 T5, 등가 수평 참고).
- 1컵 Ø5 는 60 kPa 에서도 S = 1 선 아래라 떨어지는 것이 맞다. Schmalz 기준 S = 2 를 맞추려면 공칭으로도 약 97 kPa 가 필요하다. 대기압(약 101 kPa)에 가까운 값이라 현실적이지 않다 (IJEEE 2025 실험의 진공도 최대 80 kPa).
- 2컵이 S = 2 를 맞추는 진공: 공칭 27 kPa, 유효 43 kPa. 운전 진공 60 kPa (Schmalz 이론값의 기준인 −0.6 bar 와 같음)에서 여유가 있다.

### 얼마나 빨리 옮겨도 되나

![가속도 → 필요한 힘 (S = 2). 가로선은 60 kPa 컵 힘](experiments/20261204_083258_industry_compare/fig_ind_accel.png)

| 2컵 Ø5+Ø8, 60 kPa, S = 2 | 허용 최대 가속 |
|---|---|
| μ 0.5, 유효 80 % | 6.3 g |
| μ 0.3, 유효 80 % | **3.8 g** (시험 동작 4.36 g 보다 작다) |

마찰계수가 0.3 까지 낮으면 (먼지·플럭스 잔여물, 젖은 면) 지금 시험 동작은 S = 2 를 못 맞춘다. Schmalz 는 μ 를 실물 공작물로 재라고 권한다. **실물 검증 때 보드 표면에서 컵의 가로 미끄럼 힘을 재서 μ 를 정하고**, 그 값으로 위 표의 허용 가속을 다시 계산한다. Schmalz 는 비상 정지 가속도도 넣으라고 하므로 로봇 비상 정지 감속도 확인한다.

### PCB 흡착 연구와 비교

![IJEEE 2025 시험 보드와 무게 비교 (왼쪽), 컵당 필요한 힘: 논문 방식(정적) vs 우리 동적 필요 힘 (오른쪽, 로그 눈금)](experiments/20261204_083258_industry_compare/fig_ind_literature.png)

- Pico W (10 g) 는 IJEEE 2025 의 시험 보드 (6~15 g) 범위 안이다. 그 논문도 도전성 NBR 컵 + 진공 이젝터라 우리 구성과 비슷하다.
- 그 논문의 컵당 필요한 힘은 **무게만 본 정적 값** (무게 ÷ 컵 2개, 0.03~0.07 N)이다. 우리 보드로 같은 방식이면 0.049 N 이지만, 4.36 g 이송과 S = 2 를 넣으면 컵당 0.95 N 으로 **약 20배**다. 고속 SCARA 에서는 정적 계산만으로는 부족하다는 근거다.
- 그 논문에서 공급 압력(곧 진공)이 모자라면 무거운 보드부터 실패했다 (0.25 MPa 에서 6 g 8/8, 7 g 6/8, 15 g 3/8). 우리 실험에서 흡착 세기를 낮추면 여유가 작은 배치부터 떨어지는 경향과 같다.
- Dex-Net 3.0 은 컵 하나를 한 점으로 보면 접선면 토크를 제대로 다룰 수 없다고 보고, 입술 원주의 접촉 링에서 마찰·비틀림 마찰·탄성 모멘트로 버틴다고 모델링했다. 우리 원주 4점 모델(실험 0, 사례 M1)은 이 링을 4점으로 줄인 것이다.

### 업체 기준에 비춰 실물에서 챙길 것

- **컵 재질:** 정전기 방전용 NBR-ESD 또는 도전성 NBR [3][5]. 시뮬레이션은 재질을 반영하지 않는다.
- **집는 자리:** Schmalz 는 맨 PCB 를 가장자리로 잡으라고 하지만, Pico W 는 가장자리가 반 구멍(캐스텔레이션) 핀이라 밀봉이 안 된다. 그래서 윗면이 매끈한 RP2040 과 RF 실드를 잡는다 (`seal_ok`, crystal_only·bare_pcb_end 사례).
- **진공 확인:** 컵마다 진공 스위치를 달아 컵별로 붙었는지 본다 (사례 T6, 부품 누락 감지).
- **μ 측정과 비상 정지 가속도:** 위 "얼마나 빨리 옮겨도 되나".

참고 문헌
1. Schmalz, Theoretical holding force of a suction cup. https://www.schmalz.com/en/vacuum-knowledge/the-vacuum-system-and-its-components/system-design-calculation-example/theoretical-holding-force-of-a-suction-cup
2. Schmalz, Design of the suction cup. https://www.schmalz.com/en/vacuum-knowledge/the-vacuum-system-and-its-components/vacuum-suction-cups/design-of-the-suction-cup
3. Schmalz, Electronics industry (PCB handling). https://www.schmalz.com/en/solutions/industries-and-applications/electronics
4. SMC, Technical support tables (vacuum pad lifting force, safety factor). https://www.smc.eu/uk-ua/products/technical-support-tables
5. M. S. Sheik Azmi, M. H. Rosle, M. N. S. Shahrol Aman, A. A. Abd Aziz, C. Tetegre, "Vacuum-based Robotic Gripper using Vacuum Generator and Soft Suction Cup for Pick-and-Place of Electronic PCB Boards," Iranian Journal of Electrical & Electronic Engineering, Vol. 21, No. 2, 2025. https://ijeee.iust.ac.ir/article-1-3582-en.pdf
6. J. Mahler, M. Matl, X. Liu, A. Li, D. Gealy, K. Goldberg, "Dex-Net 3.0: Computing Robust Vacuum Suction Grasp Targets in Point Clouds using a New Analytic Model and Deep Learning," ICRA 2018. https://arxiv.org/abs/1709.06670

## 발표 흐름 제안

1. 문제: 1 mm 두께 PCB 를 고속 SCARA 로 흡착 이송
2. 그리퍼 설계: 컵 자리 실측 (RP2040 / RF 실드, 피치 13.85 mm, 높이 차 0.75 mm)
3. 시뮬레이션 모델 검증: 실험 0 / 사례 M1 — 기본 모델로는 컵 1개도 회전에 무한히 버팀 → 원주 4점 모델
3-1. 트러블슈팅: 사례 T1 ~ T6 (`figures/cases/*_compare.png`, `*_forces.png`, `fig_cases.png`)
4. 흡착 세기 결과: `fig_success_map`, `fig_min_dp`, 힘으로 설명: `fig_force_vs_dp`, `fig_force_timeline(_fail)`, `fig_force_diagram`
4-1. 산업 기준과 비교: `fig_ind_load_cases` → `fig_ind_safety` → `fig_ind_force_vs_dp` (시뮬레이션 경계 ≈ Schmalz S = 2), `fig_ind_literature` (정적 계산의 20배)
5. 배치 비교: 2컵 vs 1컵 vs 다른 위치, 밀봉 불가 위치
6. 고장 대응: 한쪽 컵이 새도 버티는가, 부품 누락을 컵별로 알아내는가
7. 한계와 실물 검증 계획

## 시뮬레이션이 못 보여 주는 것 (발표에 꼭 넣기)

- 공기 누설 · 유량: 밀봉은 `seal_ok` (기하 검사) 와 부착 거리 0.6 mm 로만 흉내 낸다
- 벨로우즈의 휨 · 흔들림, 가장자리부터 벗겨지는 과정
- 놓을 때 블로우(파기)
- 보드 질량은 에셋 값 10 g (`--board-mass` 로 실측값 사용 가능)
- 동작 속도는 URDF 관절 속도 한계(J1·J2 3 rad/s, J4 6 rad/s)에 걸린다. `spin:0.2` 는 실제로 0.2 s 보다 느리게 도는 것으로 보이고 (측정한 최대 토크 0.38 mN·m 가 계산값 1.15 mN·m 의 약 1/3), `move:0.15` 의 최대 가속은 약 4.4 g 다. 실제 가속은 `sweep.csv` 의 `peak_acc_g` 를 본다

→ 이 실험은 **흡착력 여유**의 근거다. 최종 확인은 실물에서 진공 게이지와 고속 촬영으로.

## 자주 바꾸는 것

- 흡착 세기 · 동작: `DP="5,10,20,30,40,60" MOTIONS="hang,spin:0.15" bash run_experiments.sh`
- 배치 추가: `tools/suction_configs.py` 의 `CONFIGS` 에 한 줄 (컵 = 이름, 부품, 보드 x, 보드 y, 지름)
- 한 배치만: `~/isaacsim/python.sh tools/suction_experiments.py --exp sweep --configs two_cup --images`
- 보드가 다른 배치 (`missing_rp2040`) 는 따로 실행해야 한다 (스크립트가 알려 준다)
