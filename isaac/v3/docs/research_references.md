# PCB 검사·선별 공정 참고 자료 (환경 구성 / 비즈니스 모델용)

작성: 2026-11-29. 웹 검색으로 찾은 자료를 용도별로 묶었다.

**읽기 전에**
- 2 ~ 3 절은 대부분 **검색 결과의 요약만 보고** 정리한 것이다. 발표나 보고서에 숫자를 인용하기 전에 원문에서 한 번 확인할 것.
- **원문을 열어 확인한 것은 5 절**(불량 종류)에 따로 모았다. 어느 자료를 읽었고 어느 자료는 못 읽었는지도 거기에 적었다.
- "출처 성격"이 **업체 자료**인 것은 그 회사가 낸 수치라 독립적으로 검증된 값이 아니다.
- "우리 프로젝트에서 쓸 곳"과 맨 아래 "정리하면서 든 생각"은 자료에 적힌 내용이 아니라 작성자의 해석이다.

## 1. 이 PC 에 이미 있는 자료

| 자료 | 내용 | 우리 프로젝트에서 쓸 곳 |
| --- | --- | --- |
| `~/Downloads/iust-v21n2p16-en.pdf`<br>Vacuum-based Robotic Gripper using Vacuum Generator and Soft Suction Cup for Pick-and-Place of Electronic PCB Boards (Iranian J. of Electrical & Electronic Eng., 2025) | 6 축 로봇팔 + 진공 발생기 + 부드러운 흡착 컵으로 PCB(SATA M.2, mSATA, SATA Slim)를 집어 옮기는 실험. 공급 압력 0.3 MPa 에서 세 종류 모두 성공률 100 % | M0609 + 흡착 그리퍼로 보드를 집는 방식의 근거 |
| `~/Documents/이름 PCB 기판 불량 검사 및 이력 관리.txt` | 팀의 문제 정의와 목표 (논문 아님) | 아래 자료들이 뒷받침해야 할 주장의 목록 |

## 2. 환경 구성에 쓸 자료

### 2-1. 검사 방법 (무엇을, 어떤 모델로 볼 것인가)

| 자료 | 출처 성격 | 내용 | 우리 프로젝트에서 쓸 곳 |
| --- | --- | --- | --- |
| [Ling & Isa, IEEE Access 2023](https://doaj.org/article/77e6c145b66b43778185a6853f8c5218) (DOI 10.1109/access.2023.3245093) | 학술 서베이 | 1990 ~ 2022 년 논문 100 여 편을 영상 처리 / 머신러닝 / 딥러닝으로 나눠 정리한 PCB 불량 검출 서베이 | 관련 연구 개관. "왜 딥러닝(YOLO)인가"의 근거 |
| [A Comprehensive Review of Deep Learning-Based PCB Defect Detection, IEEE Access 2023](https://doaj.org/article/b42c80afd41f421caaa79e680c300813) | 학술 리뷰 | 머신 비전 기반 검출 알고리즘, 자주 쓰는 데이터셋, 평가 지표 정리 | 평가 지표(mAP, 정확도 등)를 고를 때 |
| [MDPI Make 2026 체계적 리뷰](https://www.mdpi.com/2504-4990/8/1/5) | 학술 리뷰 | 2015 ~ 2025 년 1 분기 논문 56 편. 실시간 검출용 구조 비교. 다른 연구를 인용해 검출·분류 정확도 98 ~ 99.8 % 사례를 든다 | 실시간(컨베이어) 조건에서의 모델 선택, 목표 정확도 수준 |
| [Springer 2023 AOI 서베이](https://link.springer.com/10.1007/s44163-023-00081-5) | 학술 서베이 | PCB 품질 관리에 쓰이는 AOI(자동 광학 검사) 시스템의 적용 사례와 동향 | 검사 박스의 카메라·조명 구성 근거 |
| [YOLO-pdd, arXiv 2407.15427](https://arxiv.org/pdf/2407.15427) | 학술 논문(사전 공개) | 여러 크기의 PCB 불량을 잡는 YOLO 계열 방법 | YOLO 모델 설계 참고 |

### 2-2. 불량 종류와 데이터

| 자료 | 출처 성격 | 내용 | 우리 프로젝트에서 쓸 곳 |
| --- | --- | --- | --- |
| [J. of Intelligent Manufacturing 2025](https://link.springer.com/article/10.1007/s10845-025-02748-5) (DOI 10.1007/s10845-025-02748-5) | 학술 논문 | 부품 조립 오류 검출 모델. 조립 오류를 **누락, 잘못 놓임, 극성 반대** 등으로 설명한다. Mask R-CNN 분할 -> 특징 추출 -> 분류 | 불량 종류 정의의 근거 |
| [ICAE 2025: PCB Defect Detector](https://download.atlantis-press.com/proceedings/icae-25/126020083) (Dezalna 외, Politeknik Negeri Batam) | 학술 논문(학회). 원문 확인 | **YOLOv11** 로 부품 누락 / 기울어짐 2 종류를 검출. 직접 찍은 사진 1,485 장(학습 70 / 검증 20 / 시험 10 %), 정확도 99.30 % 로 보고 | 우리 계획(YOLO 로 누락·틀어짐 판정)과 가장 비슷한 선행 연구 |
| [IEEE DataPort: 다중 크기 불량 PCBA 데이터셋](https://ieee-dataport.org/node/14313) (2024) | 공개 데이터셋. 소개 글만 확인 | 부품 5 종류, 실제 불량 사진 1,000 장. 소개 글에 나온 불량은 "board, lifting, flipping". 파일은 로그인이 필요해 라벨 목록은 못 봤다 | 실제 사진으로 모델을 시험하거나 합성 데이터와 비교할 때 |
| [A PCB Dataset for Defects Detection and Classification, arXiv 1901.08204](https://arxiv.org/pdf/1901.08204) | 공개 데이터셋 논문 | 부품이 안 붙은 기판(bare board)의 불량 데이터셋 | 우리는 부품이 붙은 기판이라 직접 쓰기는 어렵다. 비교용 |

### 2-3. 검사 + 로봇 선별 + 이력 관리

| 자료 | 출처 성격 | 내용 | 우리 프로젝트에서 쓸 곳 |
| --- | --- | --- | --- |
| [Santa Clara Univ. 졸업 논문](https://scholarcommons.scu.edu/idp_senior/103) | 학부 졸업 논문 | 컴퓨터 비전으로 PCB 를 집기 -> 검사 -> 양품 / 불량 / 재검으로 선별하는 로봇 셀 | 셀 전체 흐름이 우리와 거의 같다. 구성 비교용 |
| [Robotic Vision Based PCB Inspection with IoT Interface, IEEE 2018](https://vufind-test.katalog.k.utb.cz/SummonRecord/FETCH-LOGICAL-i175t-d34fb0e3fc3fd2985c9810a716a6096bddc55ac08587dcc004b71434fa44165c3) (DOI 10.1109/CRC.2018.00014) | 학술 논문(학회) | 비전 검사 후 집어서 분리. 설비 사이 정보 전달과 작업 이력 추적을 IoT 로 한다 | 이력 관리 기능의 선행 사례 |
| [Chalmers 석사 논문 (UR3 협동로봇)](https://odr.chalmers.se/bitstreams/27720646-4802-4246-a7ab-9e3925e34f74/download) | 석사 논문 | 협동로봇으로 PCB 집기, 시험 시작, 선별. 위 카메라로 보드 방향을 잡는다. 불량 분류는 다루지 않는 것으로 보인다 | 협동로봇 셀 배치, 카메라 보정 참고 |
| [IPC-A-610J (2024)](https://blog.ansi.org/ansi/acceptability-electronic-assemblies-ipc-a-610j-2024/) | 산업 표준 | 전자 조립품의 육안 합격 기준. 제품을 3 개 등급으로 나눈다 | "불량"의 기준을 말할 때 드는 표준 |
| [IPC-1782](https://www.electronics.org/TOC/IPC-1782.pdf) | 산업 표준 | 제조·공급망 추적성 표준. 4 단계(기본 / 표준 / 고급 / 종합)이고 제품 등급과 대응시킬 수 있다. 최신판은 1782B(2023)로 보인다 | 이력 관리(식별 코드, 검사 시각, 판정, 불량 위치)를 어느 수준까지 할지 정하는 기준 |

### 2-4. 디지털 트윈 / 합성 데이터

| 자료 | 출처 성격 | 내용 | 우리 프로젝트에서 쓸 곳 |
| --- | --- | --- | --- |
| [NVIDIA PAIDF Simulation](https://catalog.ngc.nvidia.com/orgs/nvidia/-/containers/paidf-simulation/-) | 업체 자료(제품 문서). 원문 확인 | Isaac Sim + Omniverse Replicator 로 AOI 용 PCB 합성 사진을 만든다. shift, tombstone, sideflip, reverse-polarity, missing-component 불량을 일부러 만들어 넣는다. 조명(씬 조명 / 링 조명 / 흰 돔), 불량 비율과 각도 범위 등을 바꿀 수 있다. 정확도 결과는 없다 | Isaac Sim 에서 불량 보드를 찍어 YOLO 를 학습·시험하는 우리 방식의 직접적인 선례 |
| [Siemens SynthAI](https://blogs.nvidia.com/blog/siemens-omniverse-replicator-aws-synthetic-data-generation/) | 업체 자료(블로그, 2022). 원문 확인 | PCB CAD 모델을 불러와 불량의 크기·위치, 조명, 색, 질감을 바꿔 가며 합성 데이터를 만든다. 글에 나온 PCB 사례는 부품에 바르는 방열 페이스트 검사이고, 구체적인 불량 이름은 없다 | 위치·조명·불량 유형을 무작위로 바꾸는 반복 검증(프로젝트 목표 3)의 선례 |
| [Delta Electronics 사례](https://www.nvidia.com/en-us/case-studies/delta-electronics-industrial-innovation/) | 업체 자료(사례) | 합성 데이터로 물체 검출 정확도 90 %. PCB 가 아니라 조립 라인 검사다 | 합성 데이터만으로 어느 정도까지 되는지의 참고치 |
| [MDPI Sensors 2025](https://www.mdpi.com/1424-8220/25/22/6908) | 학술 논문 | 디지털 트윈 스마트 공장용 합성 불량 생성 (Nerfstudio + YOLO). PCB 전용은 아니다 | 디지털 트윈 + 합성 불량의 학술 근거 |

Isaac Sim, 디지털 트윈, 무작위화, PCB 불량 검출을 **모두** 다룬 학술 논문은 이번 검색에서 찾지 못했다.

## 3. 비즈니스 모델에 쓸 자료

### 3-1. 문제의 크기 (왜 필요한가)

| 자료 | 출처 성격 | 내용 | 쓸 곳 |
| --- | --- | --- | --- |
| [Sandia 연구소 브리핑 (Judi See, 2014)](https://www.osti.gov/servlets/purl/1142011), 원 보고서는 Visual Inspection: A Review of the Literature (SAND2012-8590) | 국립 연구소 보고서 | 1950 년대부터의 검사 연구를 정리. 사람이 하는 육안 검사의 **오류율은 20 ~ 30 % 가 흔하다**. 불량을 놓치는 쪽이 잘못 불량으로 보는 쪽보다 많고, 사람마다 차이가 크다 | "육안 검사는 놓치기 쉽고 사람에 따라 다르다"는 문제 정의의 수치 근거 |
| [Sandia 2015: 정밀 부품 육안 검사 신뢰도](https://www.osti.gov/biblio/1236203) | 국립 연구소 논문 | 산업 평균 검출률을 80 % 로 든다 | 위와 같은 주장의 보조 근거 |
| [Siemens Rastatt 사례](https://resources.sw.siemens.com/en-US/case-study-siemens-rastatt) | 업체 자료(사례) | 기존 AOI 의 첫 통과율이 60 % 였고, 걸러진 40 % 가운데 **97.5 % 가 오검출**이었다. AI 오검출 저감 소프트웨어 도입 후 첫 통과율이 42 % 개선됐다고 한다 | 기존 장비가 있어도 남는 문제(오검출 -> 사람이 다시 확인). AI 판정의 가치 |
| [Siemens 백서: 오검출 줄이기](https://resources.sw.siemens.com/en-US/white-paper-smarter-false-call-reduction-electronics-manufacturing) | 업체 자료(백서) | AOI 오검출이 많아 사람의 재확인 부담과 경보 피로가 생긴다는 설명 | 위와 같음 |

특허 문서들에도 "AOI 가 낸 불량의 80 ~ 99 % 가 오검출"이라는 서술이 있으나, 발명자의 배경 설명이지 측정 결과가 아니라서 근거로 쓰기에는 약하다.

### 3-2. 시장 규모

조사 기관마다 정의가 달라 숫자 차이가 크다. 인용할 때는 기관 이름과 대상(장비만인지, 시스템 전체인지)을 같이 적는다.

| 조사 기관 | 수치 |
| --- | --- |
| [Market Research Future](https://www.marketresearchfuture.com/ko/reports/automated-optical-inspection-system-market-5979) | 2024 년 약 11.0 억 달러, 2025 년 약 12.9 억 달러 -> 2035 년 약 65 억 달러 (연 17.5 % 성장) |
| [Global Info Research](https://marketresearch.com/GlobalInfoResearch-v4117/Global-Automated-Optical-Inspection-AOI-39290489) (장비만) | 2024 년 13.76 억 달러 -> 2031 년 약 27.3 억 달러 (연 10.4 % 성장) |
| [MarketsandMarkets](https://www.marketsandmarkets.com/Market-Reports/automated-optical-inspection-system-market-179056156.html) | 2024 년 18 ~ 21 억 달러 -> 2036 년 약 55 ~ 65 억 달러 (연 9 ~ 11 % 성장) |
| [Technavio](https://www.technavio.com/report/3d-automated-optical-inspection-equipment-market-industry-analysis) (3D AOI) | 성장의 62 % 가 아시아·태평양에서 나온다 |

AOI 는 설비 투자 품목이라 반도체·PCB·디스플레이 투자 주기를 따라 수요가 오르내린다는 점도 보고서에 언급된다.

### 3-3. 기존 업체의 사업 방식

| 자료 | 출처 성격 | 내용 | 쓸 곳 |
| --- | --- | --- | --- |
| [고영테크놀러지 KSMART](https://kohyoung.com/en/ksmart-solutions/) | 업체 자료 | 3D 검사 장비(SPI, AOI) 위에 AI 플랫폼을 얹는다: 프로그래밍, 판정 검토, 공정 최적화, 유지보수. 검사 결과를 분석해 공정 개선으로 연결한다. 오검출을 걸러 주는 Smart Review 도 있다. 고객 3,500 곳 이상, 설치 2 만 대 이상이라고 밝힌다 | 장비 판매 + 데이터·소프트웨어로 이어지는 수익 구조의 참고 사례 |
| [Siemens Opcenter AOI FCR](https://plm.sw.siemens.com/en-US/opcenter/manufacturing-intelligence/aoi-fcr) | 업체 자료 | 기존 AOI 장비에 붙여 오검출을 줄이는 AI 소프트웨어 | 장비를 새로 팔지 않고 소프트웨어만 얹는 방식의 사례 |
| [Roboflow PCB 검사](https://roboflow.com/ai/pcb-defect-detection) | 업체 자료 | 비전 AI 를 서비스로 제공. 누락, 극성 오류, 톰스톤 등을 대상으로 든다 | 모델·학습 도구를 구독으로 파는 방식의 사례 |

## 4. 정리하면서 든 생각 (작성자의 해석)

**환경 구성**
- 우리 셀의 흐름(컨베이어 -> 박스 안 카메라 촬영 -> 판정 -> 로봇 선별 -> 이력 기록)은 2-3 의 선행 사례들과 같은 구조다. 새로 발명한 구성이 아니라 검증된 구성을 따른다고 말할 수 있다.
- 불량 종류를 맞춰야 한다. 팀 문제 정의는 **누락 / 위치 틀어짐 / 극성 반대**이고, 지금 에셋과 팀 라벨은 **파손 / 누락 / 조립 불량**이다. 논문(2-2)의 정의로는 틀어짐과 극성 반대가 조립 오류에 들어가므로 "조립 불량 = 틀어짐 + 극성 반대"로 설명하면 두 문서가 이어진다. 파손은 문제 정의 문서에 없으니 추가하거나 설명이 필요하다.
- 프로젝트 목표 3(위치·방향·조명·불량을 무작위로 바꿔 반복 검증)은 2-4 의 NVIDIA / Siemens 사례가 하는 일과 같다. 지금 셀은 불량 유형은 무작위로 섞을 수 있지만(`--pcb mixed`), 보드가 놓이는 위치·방향과 조명은 고정이다. 이 목표를 하려면 위치·방향·조명 무작위화를 넣어야 한다.
- 이력 관리는 IPC-1782 의 단계 가운데 어디를 목표로 하는지 정하면 기록할 항목이 정해진다.

**비즈니스 모델**
- 내세울 문제는 두 가지다: 육안 검사는 20 ~ 30 % 를 틀리고(3-1 Sandia), 기존 AOI 는 오검출이 많아 결국 사람이 다시 본다(3-1 Siemens).
- 차별점 후보: 실제 라인을 세우지 않고 **디지털 트윈에서 먼저 검증**한다는 점. 2-4 처럼 업체 사례는 있지만 학술 논문은 찾지 못했으니, 흔한 접근은 아니다.
- 수익 구조는 3-3 의 세 가지 가운데 고르게 된다: 장비 + 소프트웨어(고영), 기존 장비에 얹는 소프트웨어(Siemens), 구독형 서비스(Roboflow).

**더 찾아야 할 것**
- 국내 자료 (국내 EMS / SMT 업체 수, 중소 제조사의 검사 자동화 도입률, 스마트공장 지원 사업). 이번 검색은 영어 자료 위주였다.
- 불량 한 장이 뒤 공정으로 넘어갔을 때의 비용 (리콜·재작업 비용). 투자 대비 효과 계산에 필요하다.
- 사람이 AOI 결과를 다시 확인할 때의 정확도를 잰 독립 연구.

## 5. 자료에 나온 불량 종류 (원문을 열어 확인한 것)

### 5-1. 부품이 붙은 기판의 실장 불량 (Pico W 가 여기에 해당)

| 불량 | 영어 이름 | 어떤 모습인가 | 나온 자료 |
| --- | --- | --- | --- |
| 부품 누락 | missing component | 부품이 있어야 할 자리에 없다 (패드만 보인다) | ICAE 2025, NVIDIA PAIDF |
| 위치 틀어짐 | shift | 부품이 패드에서 옆으로 밀려 있다 | NVIDIA PAIDF |
| 기울어짐 | tilted component | 부품이 기울거나 비뚤게 붙어 있다 | ICAE 2025 |
| 한쪽이 들림 | tombstone | 부품이 한쪽 패드에만 붙어 서 있다 | NVIDIA PAIDF |
| 옆으로 뒤집힘 | sideflip | 부품이 옆면으로 누워 있다 | NVIDIA PAIDF |
| 극성 반대 | reverse-polarity | 방향이 정해진 부품이 180 도 돌아가 있다 | NVIDIA PAIDF |

- ICAE 2025 는 누락과 기울어짐의 정의를 직접 적었다. 누락은 집어 놓는 공정의 실수나 부품 부족, 기판 손상으로 부품이 떨어진 경우이고,
  기울어짐은 부품과 패드 모양이 안 맞거나 리드가 휘었거나 납이 잘못 놓여 생긴다고 한다.
- NVIDIA PAIDF 는 불량 이름만 나열하고 각각의 정의는 적지 않았다. 위 표의 "어떤 모습인가"에서 PAIDF 항목은 업계에서 통용되는 뜻을 작성자가 적은 것이다.
- IEEE DataPort 데이터셋 소개 글은 불량을 "board, lifting, flipping" 이라고만 적었다. 부품을 놓고 납땜할 때 받는 힘 때문에 생긴다고 한다. 각각이 정확히 무엇인지는 소개 글에 없다.

### 5-2. 부품이 없는 기판의 패턴 불량 (구리 배선의 불량)

[Huang & Wei 2019](https://arxiv.org/abs/1901.08204) 가 정의한 6 종류. "부품이 없는 기판"이 대상이라고 논문에 적혀 있다.
기판 10 장을 바탕으로 포토샵으로 불량을 그려 넣은 합성 데이터셋이고, 사진 1,386 장에 한 장당 불량 3 ~ 5 개가 있다.
[YOLO-pdd](https://arxiv.org/abs/2407.15427) 도 같은 6 종류(PKU-Market-PCB 데이터셋)를 쓴다.

| 불량 | 영어 이름 | 어떤 모습인가 | 사진 수 (불량 수) |
| --- | --- | --- | --- |
| 구멍 누락 | missing hole | 뚫려 있어야 할 구멍이 없다 | 115 (497) |
| 패턴 파임 | mouse bite | 배선 가장자리가 파먹힌 듯 패였다 | 115 (492) |
| 단선 | open circuit | 배선이 끊겼다 | 116 (482) |
| 단락 | short | 떨어져 있어야 할 배선이 붙었다 | 116 (491) |
| 돌기 | spur | 배선에서 구리가 뾰족하게 튀어나왔다 | 115 (488) |
| 잔류 구리 | spurious copper | 없어야 할 자리에 구리가 남았다 | 116 (503) |

논문은 불량 이름과 개수만 적고 각각의 모습은 설명하지 않았다. "어떤 모습인가"는 업계에서 통용되는 뜻을 작성자가 적은 것이다.

### 5-3. 읽지 못한 자료

- [J. of Intelligent Manufacturing 2025](https://link.springer.com/article/10.1007/s10845-025-02748-5), [Springer 2023 AOI 서베이](https://link.springer.com/10.1007/s44163-023-00081-5): 로그인 화면으로 넘어가 본문을 못 읽었다. 앞의 것이 조립 오류를 "누락, 잘못 놓임, 극성 반대"로 설명한다는 것은 검색 요약에서 본 내용이다.
- [MDPI Make 2026 리뷰](https://www.mdpi.com/2504-4990/8/1/5): 접근이 거부됐다(403).
- IEEE Access 서베이 2 편: 열어 보지 않았다.

## 6. 불량 PCB 를 만들 때 (작성자의 해석)

- **Pico W 로 만들 수 있는 것은 5-1 의 실장 불량이다.** STEP 모델은 기판과 부품 덩어리로 되어 있어서(정상 보드 기준 솔리드 24 개) 부품을 빼거나 옮기거나 돌리는 것은 CAD 에서 바로 된다.
- **5-2 의 패턴 불량은 지금 모델로는 만들기 어렵다.** 구리 배선이 형상으로 들어 있지 않은 것으로 보인다. 하려면 기판 윗면에 배선 그림(텍스처)을 입혀야 한다.
- 지금 있는 에셋과 맞춰 보면:

| 지금 에셋 | 자료의 불량 | 비고 |
| --- | --- | --- |
| `PicoW_missing1 ~ 6` | 부품 누락 | 그대로 대응 |
| `PicoW_AssembleError1 ~ 3` | 위치 틀어짐 / 기울어짐 | STEP 좌표 범위로 보면 1 번과 3 번은 부품이 기판 밖으로 2 ~ 4 mm 나와 있다. 2 번은 범위가 정상과 같아서 어떤 불량인지는 모델을 열어 봐야 안다 |
| `PicoW_Break1 ~ 5` | 확인한 자료에는 없음 | 기판이 깨지는 불량은 위 자료의 분류에 나오지 않는다. 넣는 근거를 따로 찾거나 "취급 중 파손"으로 설명해야 한다 |
| (없음) | 한쪽이 들림, 옆으로 뒤집힘, 극성 반대 | 새로 만들 후보 |

- 새로 만들 후보별로 CAD 에서 할 일:
  - **한쪽이 들림**: 저항·커패시터 같은 작은 2 단자 부품 하나를 한쪽 끝을 축으로 세운다. 위에서 찍으면 부품이 짧게 보이고 한쪽 패드가 드러난다.
  - **옆으로 뒤집힘**: 작은 부품 하나를 긴 축으로 90 도 돌린다. 위에서 보면 폭이 달라진다.
  - **극성 반대**: IC, LED, 다이오드처럼 방향이 있는 부품을 180 도 돌린다. 모델에 1 번 핀 표시나 방향 표시가 있어야 사진에서 구분된다. 표시가 없으면 YOLO 가 정상과 구분할 수 없다.
  - **기울어짐**: 부품을 기판 면에서 10 ~ 30 도 돌린다. 지금의 조립 불량 에셋에 이 경우가 있는지 확인해 보고, 없으면 추가한다.
- 검사 카메라는 위에서 수직으로 찍는다 (1 픽셀 = 0.355 mm). 작은 부품의 한쪽 들림이나 옆 뒤집힘은 몇 픽셀 차이라서 지금 해상도로는 구분이 어려울 수 있다. 만들기 전에 큰 부품부터 시험해 보는 것이 안전하다.
- 불량 종류를 늘리면 팀 라벨(0 정상 / 1 파손 / 2 누락 / 3 조립 불량)과 트레이 수도 같이 정해야 한다. 새 불량을 모두 "3 조립 불량"에 넣으면 라벨은 그대로 둘 수 있다.

## 7. Pico W 에서 실제로 생길 수 있는 불량 (작성자의 추정)

Pico W 의 공장 불량을 다룬 자료나 사진은 찾지 못했다. 검색에서 나온 것은 사용자가 납땜하다 낸 납 브리지 사례 정도다
(예: [Pimoroni 포럼](https://forums.pimoroni.com/t/pimoroni-pico-plus-2-w-gpio-16-defunct/27409), 자매 보드의 이웃 핀 사이 납 브리지).
아래 표는 Pico W 에 실린 부품 종류와 일반적인 SMT 불량 원리로 **추정**한 것이다. 통계나 실제 사례가 아니다.

| 자리 | 생길 수 있는 불량 | 왜 생기나 | 위에서 찍은 사진으로 보이나 |
| --- | --- | --- | --- |
| 작은 칩 부품 (저항, 커패시터) | 누락, 한쪽이 들림, 틀어짐 | 양쪽 패드의 납이 녹는 시점이나 양이 다르면 표면 장력이 한쪽으로 당긴다. 부품이 작을수록 잘 생긴다 | 누락·틀어짐은 보인다. 한쪽 들림은 부품이 짧아 보이는 정도 |
| RP2040 (가운데 칩) | 틀어짐, 돌아감, 핀 사이 납 붙음 | 부품을 놓는 위치 오차, 납 풀이 너무 많이 찍힘 | 틀어짐은 보인다. 칩 아래의 납은 안 보인다 (X 선 검사 대상) |
| 방향이 있는 부품 (IC, LED) | 180 도 돌아가 붙음 | 부품 공급 방향이나 프로그램 오류 | 방향 표시가 있어야 보인다 |
| USB 커넥터 | 비뚤어짐, 한쪽 들뜸 | 크고 무거운 부품이라 납이 녹을 때 움직일 수 있다 | 비뚤어짐은 보인다. 들뜸은 높이를 재야 안다 |
| 무선 모듈 덮개 (금속 캔) | 비뚤어짐, 들뜸, 누락 | 큰 부품의 위치 오차 | 비뚤어짐·누락은 보인다 |
| 가장자리 핀 | 이웃 핀과 납이 붙음, 도금 뜯김 | 기판을 낱장으로 잘라 낼 때의 손상, 사용자가 납땜할 때의 실수 | 윗면에서는 일부만 보인다 |
| 기판 | 모서리 깨짐, 균열, 긁힘 | 낱장으로 자를 때나 옮길 때의 충격 | 크면 보인다 |

- 불량 원리의 출처: [Altium: 흔한 SMT 불량](https://resources.altium.com/pcb-design-blog/common-smt-process-defects-to-avoid-during-soldering), [Cadence: SMT 납땜 불량과 원인](https://resources.pcb.cadence.com/blog/2022-smt-soldering-defects-examples-causes). 둘 다 업체 블로그다.
- Raspberry Pi 공장 자료([TechRepublic 공장 사진](https://www.techrepublic.com/pt/pictures/raspberry-pi-inside-the-pi-factory/), [Raspberry Pi 잡지](https://magazine.raspberrypi.com/articles/where-raspberry-pis-are-made))에는 공정 곳곳에서 자동·수동 검사를 하고, 틀어진 칩은 대개 다시 맞출 수 있다는 언급이 있다. Pico 전용 내용은 아니다.
- **기판 파손(Break)은 이 표의 "기판" 줄로 설명할 수 있다.** 납땜 공정이 아니라 자르기·취급에서 생기는 불량이라는 점을 밝히면 된다.
- Pico W 데이터시트는 파일이 커서 열어 보지 못했다. 부품 이름(RP2040, CYW43439 무선 칩, W25Q16JV 플래시, 승강압 전원)은 검색 요약에서 확인한 것이고, 부품 위치는 우리 보드 모델을 위에서 찍은 사진을 보고 적었다.

## 8. 실제 검사 장비는 기판을 어떻게 찍나

| 질문 | 답 | 출처 |
| --- | --- | --- |
| 기본 촬영 방향 | 위에서 수직으로 내려다보고 찍는다. 2D 검사는 이 사진만으로 판단한다 | [JLCPCB: 3D AOI 설명](https://jlcpcb.com/blog/3d-aoi-inspection-explained) |
| 높이는 어떻게 아나 | 비스듬한 방향에서 줄무늬를 여러 번 비추고, 줄무늬가 휘는 정도로 높이를 계산한다 (3D 검사). 그림자를 줄이려고 여러 방향에서 비춘다. 고영은 8 방향 | [고영: 3D AOI 안내](https://kohyoungamerica.com/3d-aoi-guide-optical-inspection-for-pcb-quality/) |
| 왜 높이가 필요한가 | 위에서 찍은 사진만으로는 리드가 들떴는지 믿을 만하게 알 수 없다. 높이를 재면 바로 드러난다 | [iConnect007: 들뜬 부품 찾기](https://iconnect007.com//article/43735/identify-lifted-objects-using-zaxis-measurement-and-3d-aoi/43738/smt) |
| 뒷면도 찍나 | 양면에 부품이 있는 기판만 찍는다. 위·아래 카메라로 한 번에 찍는 장비가 있고, 뒤집지 않아도 돼서 기판에 힘이 덜 간다고 한다 | [Mek PowerSpector BTL](https://iconnect007.com//article/111505/mek-launches-powerspector-btl-for-simultaneous-bottom-and-top-inline-aoi/111508/smt), [ViTrox V510Ai DST](https://iconnect007.com/article/146381/vitrox-unveils-smart-3d-aoi-solutions-pioneering-dualsided-inspection-and-robotic-vision-solutions-for-backend-assembly-processes/146378/smt) |
| 옆면도 찍나 | 기판 옆면을 따로 찍는다는 내용은 찾은 자료에 없다. 옆에서 비추는 것은 부품 높이를 재기 위한 것이다 | (자료 없음) |
| 칩 아래처럼 안 보이는 곳 | 광학으로는 못 보고 X 선 검사를 쓴다 | [Cadence](https://resources.pcb.cadence.com/blog/2022-smt-soldering-defects-examples-causes) |

장비 자료는 대부분 업체가 낸 것이다.

**우리 셀에 대입하면 (작성자의 해석)**
- Pico W 는 부품이 윗면에만 있는 것으로 알고 있다 (데이터시트로 확인하지는 못했다). 그렇다면 지금처럼 **위에서 한 장만 찍는 구성이 실제 2D 검사와 같은 방식**이고, 뒷면·옆면 카메라는 필요 없다.
- 지금 카메라는 높이를 재지 못한다. 그래서 누락·틀어짐·돌아감·방향 반대는 잡을 수 있지만, 한쪽 들림과 들뜸은 원리상 약하다. 이 불량까지 다루려면 비스듬한 조명이나 옆 카메라를 추가해야 한다.
- 발표에서는 "2D 검사로 잡을 수 있는 불량 범위를 대상으로 한다"고 범위를 밝히는 것이 정확하다.

## 9. 옆에서 볼 때만 드러나는 불량

자료가 있다. 다만 대부분 특허와 업체·업계지 글이고, 최근 학술 논문은 한 편만 찾았다. 모두 검색 요약으로 확인한 내용이다.

| 불량 | 왜 위에서는 안 보이나 | 실제로는 어떻게 잡나 | 출처 |
| --- | --- | --- | --- |
| 리드 들뜸 (lifted lead) | 위에서 찍은 사진에는 높이 정보가 없다. 2D 검사는 납 필렛 모양으로 짐작할 뿐이라 필렛이 작으면 믿기 어렵다 | 높이를 재는 3D 검사 | [iConnect007: 들뜬 부품 찾기](https://iconnect007.com//article/43735/identify-lifted-objects-using-zaxis-measurement-and-3d-aoi/43738/smt), [iConnect007: 2D 냐 3D 냐](https://iconnect007.com/article/113923/altus-axis-2d-or-not-2dthat-is-the-question/113926/pcb) |
| 부품 밑으로 말린 리드(J 리드)의 접합 불량 | 리드가 부품 가장자리 밑으로 들어가 있어 위에서는 접합부가 가려진다 | 옆 거울이나 비스듬한 카메라. 수직에서 약 30 도 기울인 카메라 4 대가 한 점을 보는 설계가 있다 | [특허 US4795237](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/4795237), [특허 US7075565](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/7075565) |
| 납 필렛 부족 / 모양 불량 | 필렛의 높이와 기울기는 옆에서 봐야 드러난다 | 옆 카메라 + 옆 조명, 또는 레이저로 필렛 높이와 각도를 잰다. 낮은 각도의 조명에서는 납이 안 붙은 리드가 어둡게 보인다 | [특허 US5166753](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/5166753), [특허 US5247344](https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/5247344) |
| 칩 밑에 숨은 접합 (QFN, BGA) | 옆에서도 안 보인다 | X 선 검사 | [JLCPCB: 3D AOI 설명](https://jlcpcb.com/blog/3d-aoi-inspection-explained) |

- 한쪽 들림(tombstone)과 옆으로 섬(billboard)은 2D 검사 기능으로도 잡는다고 적은 자료가 있다([iConnect007: 3D AOI 세미나](https://iconnect007.com/article/448/an-inside-look-3d-aoi-of-electronic-assemblies-seminar/451/smt?page=2)). 위에서 봐도 부품 모양이 달라지기 때문이다. "옆에서만 보이는 불량"은 아니다.
- 학술 논문: [Int. J. of Advanced Manufacturing Technology 2025](https://link.springer.com/article/10.1007/s00170-025-15460-8). 납 접합부의 **정면 사진과 옆면 사진을 함께** 써서 딥러닝으로 불량을 잡고, 실제 생산 라인에 적용했다. 원문을 읽고 10 절에 자세히 정리했다.
- 옆에서 봐도 한계가 있다. 부품 몸체가 필렛을 가려 못 보는 각도가 생긴다는 지적이 있다 ([MVA 1996 논문](https://www.cvl.iis.u-tokyo.ac.jp/mva/proceedings/CommemorativeDVD/1996/papers/1996261.pdf)).
- 3D 검사 업체가 낸 자료가 많아서 2D 의 약점이 강조되어 있다는 점은 감안해야 한다.

**Pico W 에 대입하면 (작성자의 추정)**

| Pico W 의 자리 | 옆에서만 드러날 수 있는 불량 | 비고 |
| --- | --- | --- |
| USB 커넥터 | 핀이나 고정 다리가 패드에서 떠 있음 | 위에서는 정상 위치로 보인다 |
| 작은 칩 부품 | 한쪽 납 필렛이 없거나 얇음, 살짝 떠 있음 | 크게 들리면 위에서도 보인다 |
| 무선 모듈 덮개 | 한쪽이 떠 있음 | 위에서는 사각형 그대로 보인다 |
| 버튼, 인덕터 등 높이가 있는 부품 | 한쪽이 떠서 기울어짐 | 높이 차이가 몇 분의 1 mm |
| RP2040 (칩 밑에 접합부) | 납 부족, 납 붙음 | 옆에서도 안 보인다. X 선 대상 |

**우리 셀에서 다루려면 (작성자의 해석)**
- 검사 박스에 **비스듬한 카메라**를 추가하면 된다. 자료의 예는 수직에서 약 30 도다. 박스 안 높이가 0.30 m 라 옆벽 위쪽에 달 자리는 있다.
- 불량 보드 모델도 그에 맞게 만들어야 한다. 부품을 한쪽 끝을 축으로 몇 도 들거나 0.2 ~ 0.5 mm 띄운 모델이다. 위에서 찍으면 정상과 거의 같고 비스듬히 찍으면 그림자와 틈이 보인다.
- 납 필렛은 지금 보드 모델에 없다 (STEP 에는 기판과 부품만 있다). 필렛 불량을 하려면 납 모양을 따로 모델링해야 해서 일이 크다. 들뜸 쪽이 만들기 쉽다.
- 카메라 한 대를 늘리면 YOLO 입력도 두 장이 된다. 위 사진과 옆 사진을 따로 판정해 합칠지, 한 모델에 같이 넣을지 정해야 한다 (위 2025 논문이 두 사진을 함께 쓰는 예).

## 10. 논문 정리: 정면 + 옆면 사진으로 납 접합 불량 잡기 (원문 확인)

Mendizabal-Arrieta, Álvarez 외, "Deep learning-based solder joint defect detector",
The International Journal of Advanced Manufacturing Technology 137, 5133–5147 (2025년 4월 2일). [공개 논문](https://link.springer.com/article/10.1007/s00170-025-15460-8).
본문은 모두 읽었다. 표 1 ~ 5 의 내용은 화면 글자에 안 잡혀서 본문에 적힌 숫자만 옮겼다.

### 무엇을 풀려고 했나
- AI 로 납 접합부를 검사하는 연구는 많지만 대부분 실험실 수준이고 실제 생산 라인에 넣은 사례가 드물다.
- 기존 연구의 공통점 두 가지를 문제로 본다: 사진이 모두 **정면**(기판에 수직)이고, 정상과 불량 수가 비슷한 **균형 잡힌 데이터**로 학습했다. 실제 라인에서는 불량이 드물어 그런 데이터를 만들 수 없다.

### 장비
| 구성 | 내용 |
| --- | --- |
| 카메라 2 대 | 같은 카메라(Alvium C 1800U-507C), 초점 거리 25.5 mm 렌즈. 하나는 정면, 하나는 기판에 수직이 아닌 **옆 방향**. 사람이 여러 각도로 들여다보는 방식을 흉내 냈다 |
| 조명 | 카메라 바로 아래 LED 링 조명 (방사각 60 도, 어두운 배경 조명 방식) |
| 빛 가림 | 바깥 빛을 막는 덮개. 조명이 일정하면 카메라 설정을 고정할 수 있고, 모델이 단순해지고, 오검출이 준다고 설명 |
| 이동 | 카메라를 직교 로봇(Igus)에 실어 접합부마다 옮겨 가며 찍는다 |
| 컨베이어 | 시판 검사용 컨베이어를 개조. 기판 받침이 검사 자리에 왔는지 감지하고 끝나면 신호를 보낸다 (SMEMA 규격) |
| 컴퓨터 | 산업용 PC (i7-9700TE, 메모리 16 GB). **GPU 가 없어** CPU 로 추론한다 |
| 검사 설정 파일 | 제품마다 로봇이 설 자리, 어느 카메라로 찍을지, 접합부 영역, 쓸 모델을 적은 파일. 만드는 도구를 따로 만들었다 |

### 판정 방법 (3 단계)
1. **접합부 찾기**: 사진에서 접합부 주변을 넉넉하게 잘라 낸 뒤, YOLOv4-tiny 로 접합부의 정확한 테두리를 찾는다. 로봇 위치가 매번 조금씩 달라서 필요한 단계다.
2. **이상 탐지**: 정상 사진만으로 학습한 모델이 "정상과 얼마나 다른가"를 점수로 낸다. 불량 종류를 나누지 않고 정상 / 불량만 가린다.
   불량이 드물고, 종류가 많고, 일부는 한 번도 안 나올 수 있어서 이 방식을 골랐다고 한다.
3. **정면 + 옆면 합치기**: 두 사진의 점수를 각각 4 단계(정상 / 정상 같음 / 불량 같음 / 불량)로 나눈 뒤 표로 합쳐 최종 판정한다.

### 데이터
- 실제 라인에서 장비로 직접 찍었다. 작업자가 불량 기판을 골라내 표시했다.
- 접합부 5 곳(SJ1 ~ SJ5)을 대상으로 했다. 종류마다 정상 사진 약 6,300 장으로 학습, 정상 약 1,050 장 + 불량 22 ~ 55 장으로 시험.
- 색 변화, 잡음, 뒤집기, 흐림으로 사진을 2 배로 늘렸다.
- 데이터와 코드는 공개하지 않았다.

### 결과
- 접합부 찾기: 정답과 겹치는 정도(IoU)가 정상 93.2 ~ 95.5 %, 불량 88.2 ~ 94.8 %.
- 이상 탐지 모델 8 종(CFA, DSR, Reverse Distillation, FastFlow, STFPM, EfficientAD, PaDiM, IGD)을 비교해 IGD 와 Reverse Distillation 을 골랐다.
- 정면·옆면을 합쳤을 때 (본문 6.2.2 의 평균값):

| 모델 | 불량을 잡는 비율 (recall) | F1 | 정상을 불량으로 잘못 본 비율 |
| --- | --- | --- | --- |
| Reverse Distillation, 따로 | 0.702 | 0.410 | 0.0485 |
| Reverse Distillation, 합침 | 0.789 | 0.656 | 0.017 |
| IGD, 따로 | 0.908 | 0.508 | 0.064 |
| IGD, 합침 | 0.913 | 0.895 | 0.029 |

- 기존 방법(β-VAE)의 F1 0.56 과 비교해 IGD 합침이 0.90 이라고 한다.
- 같은 문단 안에서 합친 모델의 수치가 다르게도 적혀 있다 (Reverse Distillation F1 0.656 과 0.72, 오검출 비율 0.017 과 0.07). 표를 못 봐서 어느 쪽이 무엇의 평균인지 확인하지 못했다.

### 위치 오차 분석 (논문의 절반 가까이를 차지)
- 로봇 축이 살짝 비뚤어져 100 mm 움직이면 0.39 mm(88 픽셀) 어긋난다.
- 로봇과 컨베이어 방향이 0.49 도 어긋나 293 mm 이동에 2.5 mm(220 픽셀) 차이가 난다.
- 기판 받침이 멈추는 자리가 매번 다르다: 진행 방향으로 평균 6.0 mm, 표준편차 1.4 mm (100 회). 기판의 기준 표시(지름 2.5 mm)를 찾아 보정한다.
- 보정할 수 없는 무작위 오차는 대부분 0.8 mm 아래이고 최대 2 mm. 그래서 접합부 영역에 ±177 픽셀 여유를 둔다.
- 이 숫자로 계산하면 **1 mm 가 약 88 픽셀** (1 픽셀 약 0.011 mm)이다.

### 논문이 밝힌 한계
- 조명, 기판 색, 납 재료가 고정된 조건에서만 확인했다. 달라지면 다시 맞추거나 데이터를 늘려야 할 수 있다.
- 앞으로 할 일: 로봇 위치 보정, 더 큰 모델과 GPU 추론, 색·조명 변화에 대한 적응.

### 우리 프로젝트에 주는 점 (작성자의 해석)
- **구성이 우리 셀과 닮았다.** 컨베이어에서 자리에 오면 세우고, 빛을 가린 공간에서 찍고, 끝나면 보낸다. 검사 박스와 고정 조명을 둔 근거로 인용할 수 있다.
- **해상도 차이가 크다.** 논문은 1 픽셀이 약 0.011 mm, 우리 검사 카메라는 0.355 mm 로 약 30 배 거칠다. 논문은 접합부 하나를 크게 찍고 우리는 보드 전체를 한 장에 담기 때문이다.
  납 접합 수준의 불량을 다루려면 카메라를 가까이 대거나 해상도를 올려야 한다.
- **판정 방식이 다르다.** 논문은 정상만 학습하는 이상 탐지이고, 우리는 불량 종류를 나누는 YOLO 다. 실제 라인은 불량 사진이 없어서 이상 탐지를 쓴다.
  우리는 시뮬레이션에서 불량을 원하는 만큼 만들 수 있다는 점이 다르고, 이것이 디지털 트윈의 장점으로 내세울 수 있는 부분이다.
- **옆 카메라의 효과가 숫자로 나와 있다.** 불량을 잡는 비율은 조금 오르고, 정상을 불량으로 잘못 보는 비율이 절반 아래로 준다. 옆 카메라를 추가할 때 근거로 쓸 수 있다.
- **멈추는 위치 오차를 다룬다.** 기준 표시로 위치를 보정하고 영역에 여유를 둔다. 우리 셀도 보드가 멈추는 자리가 1 ~ 2 mm 달라지므로 같은 고려가 필요하다.
- **카메라는 컨베이어 아래에 있고 기판 밑면을 올려다본다** (그림 1, 6, 7 로 확인). 컨베이어 아래 판금에 구멍을 내고, 그 밑의 직교 로봇에 카메라 묶음을 실었다.
  한 받침대에 카메라 두 대를 나란히 달았는데, 하나는 수직이고 하나는 기울여서 둘이 같은 점을 보게 했다. 링 조명은 카메라 아래쪽에서 위로 비춘다.
  기운 각도는 본문에 숫자가 없다. 그림 6 으로 보면 수직에서 30 도 안팎이다 (작성자의 눈대중).
- 우리 셀은 부품이 있는 윗면을 보므로 위아래만 반대로 하면 같은 구성이 된다: 박스 천장의 수직 카메라 옆에 기울인 카메라를 하나 더 달아 같은 촬영 위치를 보게 한다.

## 11. 실제 라인과 우리 Isaac 씬의 차이 (무엇을 바꾸면 실제에 가까워지나)

실제 라인 쪽 내용은 검색 요약으로 확인했다. 장비 업체의 제품 소개가 대부분이고, 학술 자료는 10 절의 논문뿐이다.
"우리 씬"은 cell_config.py 의 설명을 읽고 적었다. "바꿀 것"은 작성자의 제안이다.

### 영향이 큰 것

| 항목 | 실제 라인 | 우리 씬 | 바꿀 것 |
| --- | --- | --- | --- |
| 정상 / 불량이 가는 길 | 정상(OK)은 그대로 다음 공정이나 라인 끝 언로더로 간다. 의심 보드(NG)만 옆으로 빼서 NG 버퍼에 모으고 작업자가 다시 확인한다 | **반대다.** 정상을 분기 문으로 밀어 경사 벨트 끝에서 상자에 떨어뜨리고, 불량이 직진해 로봇 앞으로 간다 | 정상이 직진해 라인 끝에서 차곡차곡 쌓이게 하고, 불량 쪽을 빼낸다. 완성 기판을 상자에 떨어뜨려 쌓는 것은 실제로는 하지 않는다 |
| 보드를 나르는 단위 | 작은 보드는 한 장씩 흘리지 않는다. 여러 장이 붙은 판(패널)이나 받침(캐리어)에 실어 나른다. 10 절 논문도 8 장이 든 받침을 쓴다 | 21 x 51 mm 보드가 폭 0.45 m 벨트 위에 낱장으로 놓여 간다 | 받침 하나에 보드 여러 장(또는 한 장)을 올려 받침째로 흘린다. 검사도 받침 단위로 멈춰 찍는다 |
| 검사 자리에서 세우는 방법 | 검사기 안에서 스토퍼로 세우고 고정한 뒤, 기판의 기준 표시를 카메라로 찾아 위치를 보정한다. 논문에서 멈추는 자리는 평균 6 mm, 표준편차 1.4 mm 씩 달랐다 | 시뮬레이션의 정답 위치를 보고 벨트를 세운다. 박스 안에 스토퍼도 기준 표시도 없다 | 박스 안에 올라오는 스토퍼 핀을 두고, 받침에 기준 표시를 넣어 사진에서 위치를 계산한다 |
| AMR 의 역할 | 매거진, 트레이, 상자를 라인의 로더 / 언로더와 창고 사이에서 나른다. 장비에 붙어 넘겨받는 높이와 정밀도가 정해져 있다 (예: 넘겨받는 높이 550 mm, 도킹 오차 ±5 mm) | 로봇 옆에 서서 트레이 받침대 노릇을 한다. 트레이가 차면 시뮬레이션이 그냥 비운다 | 가득 찬 트레이(또는 매거진)를 싣고 출하장으로 가고, 빈 것을 가져온다. 팀 규약 ⑬ 과 Nav2 주행이 필요하다 |

### 중간

| 항목 | 실제 라인 | 우리 씬 | 바꿀 것 |
| --- | --- | --- | --- |
| 불량 보드의 다음 단계 | NG 버퍼는 종류별로 나누지 않고 모아 둔다 (약 12 장). 작업자가 다시 보고 오검출이면 라인으로 되돌린다 | 로봇이 종류별 트레이 3 개에 나눠 담는다 | 종류별 분류는 프로젝트의 특징으로 두되, "재확인" 자리를 하나 더 둔다. 판정 신뢰도가 낮은 보드가 가는 곳이다 |
| 기계 사이 신호 | SMEMA: 앞 기계의 "보드 있음"과 뒤 기계의 "받을 준비 됨" 두 신호로 넘긴다. 뒤를 잇는 Hermes 는 보드 ID 까지 같이 넘겨서 장비마다 바코드를 읽지 않아도 추적이 된다 | 벨트 켬 / 끔, 스토퍼 도착 알림. 보드 ID 는 Isaac 이 소환할 때 붙여 메시지로 넘긴다 | 지금 방식이 Hermes 의 "첫 장비가 ID 를 만들고 이후로 전달"과 같은 구조라는 점을 문서에 밝힌다. 구간 사이에 "받을 준비 됨" 조건을 넣으면 더 가깝다 |
| 컨베이어 모양 | 양쪽 레일의 가는 벨트가 기판 가장자리만 받친다. 앞쪽 레일은 고정, 폭 조절, 높이 900 mm 안팎, 정전기 방지 벨트 | 폭 0.45 m 평벨트, 높이 0.89 m | 높이는 맞다. 받침을 쓰게 되면 레일 두 줄 모양으로 바꾸는 것이 자연스럽다 |
| 라인 앞 공정 | 로더 -> 납 인쇄 -> 납 검사 -> 부품 장착 -> 리플로(가열) -> 검사 -> NG 분리 -> 언로더 | "투입 장비" 상자 하나에서 보드가 나온다 | 투입 장비를 리플로 오븐 출구 + 식히는 컨베이어로 이름과 모양을 정한다. 우리 검사 박스는 리플로 뒤 검사에 해당한다 |

### 보기에만 영향

| 항목 | 실제 라인 | 바꿀 것 |
| --- | --- | --- |
| 정전기 방지 구역 | 바닥재의 접지 저항이 정해진 범위(10^6 ~ 10^9 옴)여야 하고, 신발·교육까지 묶인 관리 체계다. 습도 관리는 표준의 필수 항목이 아니다 | 물리로 재현할 수는 없다. 구역 표시선과 표지, 검은 정전기 방지 트레이 정도 |
| 검사 조명 | 논문은 링 조명 + 빛 가림 덮개 | 지금 바 조명 2 개 + 박스로 같은 목적은 이미 충족 |

### 순서 제안 (작성자의 의견)
1. **정상 / 불량 경로 뒤집기.** 실제와 방향이 반대인 유일한 항목이고, 보는 사람이 가장 먼저 어색해할 부분이다. 다만 구간 이름(MAIN / PICK / BRANCH)이 팀 규약 v0.3 에 들어 있어서 팀과 먼저 정해야 한다.
2. **검사 자리의 스토퍼 + 기준 표시.** Isaac 쪽만 고치면 되고, 논문의 수치(멈춤 오차)를 그대로 근거로 쓸 수 있다.
3. **받침(캐리어) 도입.** 효과는 크지만 보드 소환, 팔이 집는 위치, 트레이 포켓까지 영향이 간다.
4. **AMR 운반.** 팀 규약 ⑬ 이 먼저다.

### 출처
- 라인 구성: [Yamaha SMT 라인 사례](https://global.yamaha-motor.com/business/smt/concept/oss/line/quality/), [I.C.T SMT 라인 구성 자료](https://smtnet.com/library/files/upload/I.C.T%20SMT%20Line%20Solution%20%20V1.0..pdf), [SEMI: 표면 실장 라인](https://www.semi.org/en/technology-trends/topic/surface-mount-assembly-lines)
- NG 버퍼: [Promation: 검사 후 분류 버퍼](https://promation-inc.squarespace.com/pcb-post-aoi-sorting-buffer), [SEM-EQ: NG 버퍼 컨베이어](https://sem-eq.com/services/sid/36571), [Manncorp: 검사 컨베이어](https://www.manncorp.com/collections/pcb-conveyors/products/pcb-inspection-conveyor-aoi-spi), [YJ-Link](https://directindustry.com/prod/yj-link-co-ltd/product-178879-2702262.html)
- 패널 / 받침: [Cadence: 패널화란](https://resources.pcb.cadence.com/home/what-is-pcb-panelization-and-why-is-it-important-3), [All About Circuits: 작은 기판 다루기](https://www.allaboutcircuits.com/technical-articles/depaneling-handling-fragile-irregular-pcb-processing-testing-machines/), [JLCPCB: 패널화](https://jlcpcb.com/blog/pcb-panelization)
- 컨베이어: [ASYS 컨베이어 (DirectIndustry)](https://www.directindustry.com/prod/asys/product-14201-1323225.html), [SMEMA (위키백과)](https://en.wikipedia.org/wiki/SMEMA)
- 신호 / 추적: [IPC: CFX 와 Hermes](https://ipc.org/ipc-cfx-and-hermes-work-together), [Hermes 프로토콜 (위키백과)](https://en.wikipedia.org/wiki/Hermes_protocol), [iConnect007: Hermes 가 IPC 표준이 되다](https://iconnect007.com/article/112314/the-hermes-standard-becomes-ipchermes9852/112317/smt)
- AMR: [ASYS 운반 솔루션](https://www.asys-group.com/en/products/smart-factory/material-logistics/transport-solutions), [MiR: PCB 매거진 운반](https://mobile-industrial-robots.com/products/mir-go/cts-rgtlm-lp), [iRAYPLE 사례](https://www.automatedwarehouseonline.com/chinese-electronics-factory-successfully-deploys-irayple-mobile-robots/)
- 정전기: [ESD 협회: 습도 FAQ](https://esda.org/assets/Documents/e280ccf3ff/Humidity-FAQ-final.pdf), [Construction Specifier: S20.20 맞추기](https://www.constructionspecifier.com/achieving-compliance-with-ansi-esd-s20-20/)
- 확인하지 못한 것: SMEMA 표준 원문의 높이 값(찾은 제품들은 900 mm ±20 ~ 30 이 많았다), Hermes 가 기판의 코드 표시 방법까지 정하는지.

