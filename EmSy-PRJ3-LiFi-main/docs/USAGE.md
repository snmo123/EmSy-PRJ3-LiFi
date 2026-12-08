# 사용법 한 장 정리

자세한 내용: 빌드 [BUILD_RUN.md](BUILD_RUN.md), 배선 [WIRING.md](WIRING.md), 실험 [EXPERIMENTS.md](EXPERIMENTS.md), **스캔 지도·AI 분류·HDMI [SCAN_HDMI.md](SCAN_HDMI.md)**.

## 1. 코드를 바꾼 뒤 보드에 올리기

| 보드 | 어디서 | 명령 | 결과 |
|---|---|---|---|
| Zybo (C만 바뀜) | Windows, **XSCT 창** (시작 메뉴 → Xilinx Software Command Line Tool 2022.2) | `source C:/work/PRJ3/zybo/vitis/build_sw.tcl` | `zybo/build/sd/BOOT.BIN` → SD 루트에 복사, JP5 = SD, 전원 다시 켬 |
| Zybo (RTL·블록 디자인도 바뀜) | Windows, Vivado Tcl Console → 그다음 XSCT 창 | `source C:/work/PRJ3/zybo/vivado/build_hw.tcl` → 위 명령 | 〃 |
| Nucleo | Mac 터미널 (USB 연결) | `cd ~/Desktop/EmSy/PRJ3/nucleo && make && ./flash.sh` | `** Verified OK **` (NODE_F103RB 드라이브가 안 보여도 됨) |
| Uno | Arduino IDE | 스캐너: `uno/lifi_scan_uno/lifi_scan_uno.ino` (그림 송신은 이전 `uno/lifi_uno/`) 업로드 | 시리얼 `h` |

Zybo가 정상 부팅하면 LD0이 1초마다 깜빡인다.

## 2. 켜는 순서

| 순서 | 할 일 |
|---|---|
| 1 | GND 공통 확인 (Zybo, Nucleo, 레이저 −, MCP6022) |
| 2 | (Uno가 있으면) Uno 전원 |
| 3 | Zybo 전원 (SD 부팅) |
| 4 | PC 뷰어 실행: `python pc/lifi_viewer.py --zybo COMx` (Mac: `--zybo /dev/tty.usbserial-XXXX1`, 끝이 **1**인 포트) |
| 5 | Nucleo 전원 → 로그 `link up` → 그림이 한 줄씩 채워짐 |

## 3. 뷰어 화면

| 위치 | 보는 것 |
|---|---|
| 왼쪽 위 | 받은 그림 |
| 왼쪽 가운데 | 보낸 그림(기준)과 비교: 빨강 = 틀림, 회색 = 못 받음, 프레임 0~15 상태 띠 |
| 왼쪽 아래 | 통계: rate, ok, crc, abort, thr, amp |
| 오른쪽 맨 위 | **레이저 시험 버튼**, **수광 값 실시간** (평균 = 빛 세기, 보라 띠 = 깜빡임 폭), `0점 잡기` |
| 그 아래 | **거리 칸**: 기준 거리 입력(보정 기록), 추정 거리 |
| 오른쪽 가운데 | 2분 그래프: B/s, FER, CPU, thr, amp |
| 오른쪽 아래 | 로그, 명령 입력창, 버튼 (help, stat, selftest, cap, clear) |

저장 위치 `pc/logs/`: `session_*.log`(모든 줄), `stats_*.csv`(1초 통계), `mon_*.csv`(수광 값 0.1초), `capture_*.txt`(cap).

## 4. 자주 쓰는 명령 (뷰어 입력창 → Zybo)

| 명령 | 동작 |
|---|---|
| `rate N` | 송신 속도 (다음 그림부터): 0 = 500, 1 = 1000, **2 = 2000(기본)**, 3 = 4000, 4 = 5000, 5 = 8000 bps |
| `laser on` / `laser off` | 레이저 계속 켬 / 끔 (시험 중에는 link lost가 정상) |
| `laser HZ` | 레이저를 HZ(1~253)로 깜빡임. 1 Hz는 눈으로 보임 |
| `laser data` | 평소 데이터 송신으로 복귀 (Nucleo 리셋해도 복귀) |
| `mon 0` / `mon 1` | 수광 값 `M` 줄 끔 / 켬 |
| `minamp N` | 신호 있음 판단 최소 깜빡임 폭 (기본 8) |
| `thr auto` / `thr V` | 적응 임계값 / 고정 임계값 |
| `dec pl` / `dec ps` / `dec nn` | 복호기: FPGA / CPU 소프트웨어 / 퍼셉트론(AI) |
| `arq 0` / `arq 1` | 재전송 끔 / 켬 |
| `w N` | 윈도우 크기 1~8 |
| `hdmi on` / `off` / `bar` | HDMI 출력 켬 / 끔 / 색 막대 시험 |
| `selftest` | 레이저 없이 PL 내부 루프백으로 그림 수신 시험 |
| `cap` | 파형 1024 샘플 캡처 → 파형 창 |
| `stat` / `clear` | PL 카운터 보기 / 통계 초기화 |

Nucleo 쪽 PC 터미널(115200)에서도 `laser on|off|HZ|data`를 쓸 수 있다 (최대 2000 Hz).

## 5. 수광부 점검 (신호가 안 들어올 때)

| 순서 | 할 일 | 정상 |
|---|---|---|
| 1 | BPW34 가리고 `0점 잡기` | |
| 2 | `laser 1` | 레이저가 1초마다 깜빡임 (안 깜빡이면 S핀이 PA8(D7)이 아님 / 펌웨어) |
| 3 | 레이저를 BPW34에 직접 고정 | 수광 평균이 0.5초마다 크게 오르내림 (안 움직이면 BPW34 방향, Rf 위치) |
| 4 | `laser 50` → `laser 200` | 보라 띠(깜빡임 폭) 유지 (줄면 Rf·Cf 대역폭) |
| 5 | `laser data` | `S` 줄 `lock=1`, `ok` 증가, 그림 채워짐 |

기준값 (예상): 깜빡임 폭 100 이상이면 안정, 10~50이면 오류 잦음, 8 미만이면 신호 없음 처리.

## 6. 수중 바닥 거리 측정 (M7)

| 순서 | 할 일 |
|---|---|
| 1 | 레이저와 BPW34를 아래로 고정, 바닥에 흰 판, 뷰어 `50 Hz` |
| 2 | `기준 거리(cm)` 칸에 3 → 5 → 7 → 10 → 15를 넣고 각 10초 이상 유지, 끝나면 `지움` |
| 3 | `python pc/depth_calib.py pc/logs/mon_*.csv` → `pc/depth_calib.json`, `.png` |
| 4 | 뷰어 `보정 다시 읽기` → `추정 거리 N cm` 실시간 표시 |

보드 없이 시험: `python pc/depth_calib.py --synthetic`.

**스캔 이미지**: 뷰어 `스캔 모드` → 칸 수·간격 설정 → 칸마다 센서를 옮기고 **스페이스**(1초 측정, Backspace = 되돌리기) → `저장` → `pc/logs/scan_*.csv`, `scan_*.png` (반사 지도, 보정이 있으면 깊이 지도). 자세히는 [EXPERIMENTS.md](EXPERIMENTS.md) M7-2.

## 7. 스캔 지도 → Zybo AI → PC·HDMI

Uno 시리얼에서 `s`(1회), `l`(연속), 또는 D2 버튼을 쓴다. 뷰어 왼쪽에 16×16 지도가 채워지고, 다 차면 `AI 분류`가 나온다. HDMI TX에 모니터를 꽂으면 같은 내용이 나온다. 가중치 학습과 업로드는 [SCAN_HDMI.md](SCAN_HDMI.md) 4절을 본다.
