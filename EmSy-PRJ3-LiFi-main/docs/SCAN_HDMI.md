# 스캔 지도 전송 · Zybo AI 분류 · HDMI 출력

Uno가 서보로 레이저를 움직여 16×16 반사 지도를 잰다. 이 지도를 Nucleo가 레이저 광통신(LiFi)으로 Zybo에 보낸다. Zybo PS(FreeRTOS)는 CNN으로 지도를 분류하고, 결과를 PC 뷰어와 HDMI 모니터에 보여 준다. 스캐너 코드는 `EMB/arduino/register_freertos`(레지스터 드라이버, FreeRTOS 단일 앱 태스크)를 그대로 가져와 Nucleo 연결만 덧붙였다.

```
Uno (서보 2 + 레이저 D8 + DM2007 A0) --SPI/I2C--> Nucleo --레이저 LiFi--> Zybo PL 복호 --> PS: 지도 조립 → CNN
                                                                                      ├─ PC 뷰어 (G·K 줄)
                                                                                      └─ HDMI 640×480 (PL hdmi_scan_out)
```

## 1. 무엇이 바뀌었나

| 보드 | 파일 | 내용 |
|---|---|---|
| Uno | `uno/lifi_scan_uno/` (`.ino`, `register_freertos.h`, `lifi_link_slave.h`) | 참고 스케치 + SPI 슬레이브(35 B 조각 = 지도 1행) + I2C 0x42 상태. `l` 연속 스캔, D2 버튼 1회 스캔 |
| Nucleo | `nucleo/src/main.c`, `common/lifi_proto.h` | I2C 상태 `st[1]` bit7로 스캐너 인식 → 그림마다 `LINK_IMG_KIND`(0x31)로 종류 알림. 전송 경로는 그대로 (512 B = 16 프레임) |
| Zybo PS | `zybo/sw/src/main.c`, `scan_cnn.c/.h`, `scan_cnn_weights.h` | 지도 조립, `G` 줄 출력, ScanAI 태스크(CNN 추론 → `K` 줄), HDMI 메모리 갱신, `hdmi` 명령 |
| Zybo PL | `zybo/rtl/hdmi_scan_out.v`, `vivado/build_hw.tcl`, `constraints/zybo_z7_lifi.xdc` | HDMI TX(자체 MMCM 25/125 MHz, TMDS 인코더, OSERDES 10:1), AXI 주소 0x43C1_0000 |
| PC | `pc/lifi_viewer.py`, `pc/scan_ml/` | 뷰어 = 스캔 AI 화면: `G`(광통신으로 받은 지도)·`K`(추론 결과, 클래스별 확률 막대, 최근 목록) 표시, 스캔 버튼. 지도 완성 시 `logs/zscan_*.csv`, 추론마다 `logs/ai_*.csv`. 학습·가중치 변환 스크립트 |

## 2. 배선 (Uno 스캐너)

| Uno 핀 | 연결 | 비고 |
|---|---|---|
| D5 (PD5) | 서보 A 신호 (가로) | 서보 전원은 별도 5 V 권장, GND 공통 |
| D6 (PD6) | 서보 B 신호 (세로) | |
| D8 (PB0) | 스캔용 레이저 S | LiFi 레이저(Nucleo PA8)와 다른 레이저 |
| A0 (PC0) | DM2007 AO | AVcc 5 V 기준 ADC |
| D2 | 버튼 → GND | 내부 풀업, 누르면 스캔 1회 / 연속 스캔 중이면 멈춤 |
| D10 / D11 / D12 / D13 | Nucleo PB12 / PB15 / PB14 / PB13 | 기존 SPI 배선 그대로 |
| A4 / A5 | Nucleo PB9 / PB8 | **선택**. 없어도 된다: Nucleo가 SPI 조각 첫 바이트 0x5B로 스캐너를 알아보고, 행 요청·스캔 명령도 SPI MOSI로 보낸다. 빼 두면 Uno 내부 풀업이 선을 붙잡아 둔다 |

이전 스케치(`lifi_uno`)의 D7 상태 LED는 쓰지 않는다. HDMI는 Zybo **HDMI TX** 단자(J11)에 모니터를 꽂으면 된다.

## 3. 실행 순서

| 순서 | 할 일 | 확인 |
|---|---|---|
| 1 | Uno: Arduino IDE로 `uno/lifi_scan_uno/lifi_scan_uno.ino` 업로드 | 시리얼 모니터 115200, `h` 도움말 |
| 2 | Zybo: RTL이 바뀌었으므로 **Vivado `build_hw.tcl` → XSCT `build_sw.tcl`** → BOOT.BIN | 부팅 로그 `L HDMI out ready`, `L scan CNN: ...` |
| 3 | Nucleo: `make && ./flash.sh` | Nucleo 로그 `src: Uno source = 16x16 scan map` |
| 4 | 뷰어를 `--nucleo` (또는 `--uno`)와 함께 실행하고 그림 아래 **스캔 1회 / 연속 / 정지** 버튼 (Uno 시리얼 `s`/`l`, D2 버튼도 됨) | 뷰어 왼쪽 캔버스에 16×16 칸이 채워짐, HDMI 왼쪽 큰 격자 |
| 5 | 지도가 256칸 다 차면 | 뷰어 `AI 분류: …`, HDMI 오른쪽 분류 색 상자 + 확신도 막대 |

전송 시간 (예상): 지도 한 장 = 16 프레임. 500 bps에서 약 10초, 2000 bps에서 약 3초. 스캔 한 장(256칸 × 100 ms)은 약 26초이다. 그래서 스캔하는 동안 몇 번에 나눠 보내며, 아직 안 잰 칸은 회색으로 나온다.

### 3.1 PC에서 스캔 시작

PC에는 **Zybo만** 연결한다. 뷰어 스캔 버튼(1회 / 연속 / 정지)이 명령을 아래 경로로 보낸다.

```
PC 뷰어 --USB-UART--> Zybo PS 콘솔 "scan once|loop|stop"
        --PL AXI UART-lite (기존 ACK 역방향 선)--> Nucleo USART1  LINK_SCAN_CMD(0x24, 0 정지 / 1 1회 / 2 연속)
        --SPI MOSI 0x40|a (I2C가 연결돼 있으면 I2C 05 a)--> Uno  → 서보 D5·D6 스캔 시작
        → 지도는 다시 레이저 LiFi로 Zybo에
```

| 단계 | 확인할 로그 |
|---|---|
| Zybo | `scan once -> Nucleo -> Uno` |
| Nucleo (USB를 꽂았을 때만 보임) | `scan: request 1 from Zybo`, `scan: once -> Uno` |
| Uno (USB를 꽂았을 때만 보임) | `PC: one scan`, `===== SCAN START =====` |
| 결과 | 뷰어 지도 칸이 채워짐, 다 차면 AI 결과 |

명령은 UART로 가므로 레이저 링크가 끊겨 있어도 전달된다. Nucleo는 링크 대기 중에도, 그림 송신 중(조각마다)에도 요청을 확인해 I2C로 넘긴다. PL은 바뀌지 않았다(기존 UART-lite 5바이트 프레임에 새 종류만 추가). 시험할 때 `python3 pc/lifi_viewer.py --uno <Uno 포트>`로 실행하면 버튼이 Uno USB로 바로 간다.

## 4. AI 가중치 (학습 → 업로드)

### 4.1 받은 가중치 적용 (`~/Desktop/weight`, 2026-12-08)

`register_freertos/qqq.py` + `scan_ml/train_cnn.py --input-kind display`로 만든 `model_int8.onnx`(QDQ int8)와 `metadata.json`을 적용했다.

| 항목 | 내용 |
|---|---|
| 명령 | `python3 pc/scan_ml/export_weights.py ~/Desktop/weight --check` |
| 변환 | int8 가중치 → `(q - zp) × scale` float (채널별 scale). PS는 float로 계산 |
| 클래스 | 0 `car`, 1 `empty` |
| 입력 | `ROI Highlight · synthetic background` 표시값 / 1023. Zybo도 같은 전처리를 한다: 윤곽(탱크 모양 20점) 안은 5~95 백분위로 600~1023에 다시 맞추고, 밖은 고정 시드 난수 배경(0~300)과 경계 깃털 |
| 확인 | C 추론 = numpy 계산 (로짓 차이 4×10⁻⁷), onnxruntime int8과 분류 같음 (로짓 차이 0.015 이내, 활성값 양자화 때문) |
| 주의 | 학습 데이터가 클래스당 1장이라 모델이 거의 학습되지 않았다. 받은 표시값 6장(car 3, empty 3)을 onnxruntime으로 넣으면 **모두 `empty`**(로짓 차이 0.1 정도, 확률 약 53 %)로 나온다. metadata의 시험 정확도도 50 %이다. 보드에서도 항상 `empty`가 나올 것으로 예상하며, 라벨당 수십 장을 모아 다시 학습해야 의미 있는 분류가 된다 |

다시 학습한 뒤에도 같은 명령으로 넣는다 (폴더에 `model_fp32.pt`, `model_fp32.onnx`, `model_int8.onnx` 중 하나 + `metadata.json`).

### 4.2 직접 학습

| 순서 | 명령 (PC, `pc/scan_ml/`) | 결과 |
|---|---|---|
| 1 | `python3 capture_scans.py --port <Uno 포트> --label empty --group setup_01 --count 5` | `scan_dataset/*.npz` (라벨·배치별로 반복, 라벨당 그룹 3개 이상) |
| 2 | `python3 train_cnn.py --data scan_dataset --out model_out --epochs 40` | `model_out/model_fp32.pt`, `metadata.json` |
| 3 | `python3 export_weights.py model_out --check` | `zybo/sw/src/scan_cnn_weights.h` 덮어씀, C 추론과 PyTorch 결과 비교 |
| 4 | Windows XSCT: `source C:/work/PRJ3/zybo/vitis/build_sw.tcl` | BOOT.BIN → SD. **PL은 다시 빌드할 필요 없음** |

수집은 Uno USB 시리얼을 쓰므로 뷰어나 시리얼 모니터에서 Uno 포트를 닫고 한다. 가중치가 없으면 Zybo는 `K tag -1 0 untrained`를 보내고, 뷰어는 "가중치 없음"이라고 표시한다. 지도 전송과 HDMI 표시는 가중치가 없어도 동작한다. 모델은 float 파라미터 2천여 개(약 8 KB)로 작다. PS에서 추론 한 번에 1 ms 미만이 걸릴 것으로 예상한다. 실제 시간은 `K` 줄 마지막 값(µs)으로 확인한다.

## 5. 새 출력 줄과 명령

| 줄 / 명령 | 형식 | 의미 |
|---|---|---|
| `G` | `G tag 완료칸수 hex768` | 16×16 ADC, 행 우선, 칸마다 16진 3자리, `FFF` = 아직 안 잰 칸 |
| `K` | `K tag cls 확률% 이름 추론µs [이름=확률% ...]` | CNN 결과. `cls = -1`은 가중치 없음. 뒤 항목은 클래스별 확률 (예: `car=47 empty=53`) |
| `hdmi on` / `off` / `bar` | 뷰어 입력창 | HDMI 켬 / 검정 / 색 막대 시험 화면 (모니터 연결 확인용) |
| `linktest` | Zybo 콘솔 (뷰어 "연결 점검" 버튼), Nucleo 콘솔도 됨 | Zybo → Nucleo PING(0x27, UART) → Nucleo가 PONG(0x32)과 Uno SPI 16조각 읽기 결과(0x33)를 보냄. 로그: `linktest: UART Zybo<->Nucleo OK (… ms)`, `linktest: SPI Nucleo<->Uno OK: 16/16 chunks ok, scanner Uno (0x5B)`. 2초 안에 PONG이 없으면 `UART FAIL` |
| `ai car` / `ai auto` | Zybo 콘솔 (뷰어 "car 고정" / "모델 결과") | AI 출력 고정. **기본은 `car` 고정**(현재 가중치는 항상 empty로 나와, 시연 구성에 맞춰 출력만 고정). 고정 중에도 `K` 줄 끝 `cnn=이름:확률`로 실제 CNN 결과를 보내고, 뷰어는 "출력 고정 (CNN 결과 …)"으로 함께 표시한다 |
| `range A0 A1 B0 B1` | Zybo 콘솔 (뷰어 "스캔 범위" 칸), Nucleo 콘솔도 됨 | 1회·연속 스캔 범위(도). D5는 A0→A1, D6은 B0→B1을 16칸으로 나눈다(기본 0~180). Zybo `LINK_RANGE_A0..B1`(0x28~0x2B) → Nucleo → SPI MOSI `0x49, A0, A1, B0, B1` → Uno. 다음 스캔부터 적용, Uno를 껐다 켜면 0~180으로 돌아간다 |
| `servo A B` | Zybo 콘솔 (뷰어 서보 각도 슬라이더), Nucleo 콘솔도 됨 | Uno D5·D6 각도(0~180도 → 500~2500 µs). Zybo `LINK_SERVO_A/B`(0x25/0x26) → Nucleo → SPI MOSI `0x48, A, B` → Uno. 스캔 중이면 스캔이 끝난 뒤 적용 |
| `scan once` / `loop` / `stop` | Zybo 콘솔 (뷰어 스캔 버튼), Nucleo 콘솔도 됨 | Uno에 스캔 1회 / 연속 / 정지 요청 (Zybo → Nucleo `LINK_SCAN_CMD` → I2C `05 a`) |

Uno 시리얼 명령은 참고 스케치(README)와 같다. 추가된 명령은 `l`(연속 스캔 켬/끔), `L`(연속 스캔 켬), `n`(Nucleo 읽기 횟수), `w`(스캔 범위 전환)이다. 스캔 범위 기본값은 **D5·D6 모두 0~180도(500~2500 µs)** 를 16칸으로 나눈 전체 범위이고, `w`를 보내면 참고 스케치의 수조 보정 범위(모서리·좌우 끝)로 바뀐다. 부팅하면 USB에 `boot: ...` 단계 줄이 나오고, 멈추면 `FATAL: ...`로 원인을 알린다. 연속 스캔 중에는 `x` 외 입력을 버린다.

## 6. PC 뷰어 화면

| 위치 | 내용 |
|---|---|
| 왼쪽 위 | 광통신으로 받은 16×16 지도 (칸마다 ADC 값, 회색 = 아직 안 받은/안 잰 칸) + 받은 칸 진행 막대 |
| 왼쪽 가운데 | 스캔 제어 버튼 1회 / 연속 / 정지, 스캔 범위 D5·D6 시작/끝 각도 + "전체 0~180"·"가운데 45~135"·"가운데 60~120"·"범위 적용" |
| 왼쪽 아래 | Zybo AI 추론 결과: 클래스 이름(HDMI와 같은 클래스 색), 확률·추론 시간, 클래스별 확률 막대, HDMI 상태, 최근 추론 목록, 광통신 링크 통계 |
| 오른쪽 | 수광 값 실시간, 레이저 시험, 통계 그래프, 로그, 명령 입력창 (이전과 같음) |

추론은 HDMI와 상관없이 Zybo ScanAI 태스크가 지도 완성 때마다 하고, 결과(`K` 줄)는 항상 PC로 보낸다. HDMI 모니터가 없거나 HDMI가 없는 비트스트림이어도 PC 뷰어에는 결과가 나온다. 예전 그림(64×64 비트맵) 비교 화면은 없앴다. 스캐너가 아닌 Uno가 그림을 보내면 지도 아래에 안내 문구만 나온다.

### 6.1 지도 합치기와 ROI 강조 표시

- **합치기 (Zybo):** 스캔 지도는 그림(tag)이 바뀌어도 지우지 않는다. 새로 받은 칸 중 잰 값(≠FFFF)만 덮어쓰고, 광통신에서 빠진 행이나 아직 안 잰 칸은 이전 값을 유지한다. 그래서 몇 장에 걸쳐 256칸이 채워진다. 256칸이 다 차고 마지막 추론 뒤로 바뀐 칸이 있으면 추론한다(`scan: map 256/256 -> inference`). PC의 `scan once`/`loop` 때만 지도를 비운다.
- **ROI 강조 (뷰어 기본, HDMI):** `qqq.py`의 "ROI Highlight"와 같은 계산이다(`pc/scan_roi.py`, `scan_cnn.c scan_display_444`). 탱크 윤곽 안은 백분위 5~95 %를 600~1023으로 다시 맞춰 주황~빨강으로 보이고, 밖은 바닥(0~300, Zybo와 같은 고정 난수) 남색~청록으로 보인다. 경계는 halo/core 가중치로 이어진다. 뷰어는 칸 색을 이중 선형 보간해 부드럽게 그리고, HDMI는 같은 색을 16×16 칸으로 그린다. "원본 ADC 격자·값"을 고르면 이전처럼 칸마다 값을 표시한다.
- **서보 각도 (Uno):** PC 각도 명령은 한 번에 뛰지 않고 약 1.8도씩(180도에 약 1.5초) 옮긴다. 두 서보가 크게 한꺼번에 움직일 때 생기는 전류 급증으로 5 V가 흔들리는 것을 줄인다.

## 7. HDMI 화면 (640×480, 60 Hz)

| 위치 | 내용 |
|---|---|
| 왼쪽 448×448 | 스캔 지도 16×16 (칸 28 px, 최솟값~최댓값 색 지도, 회색 = 안 잰 칸) |
| 오른쪽 위 128×128 | 일반 그림 모드일 때 받은 64×64 그림 (2배) |
| 오른쪽 가운데 | 분류 색 상자 (클래스 0 파랑, 1 빨강, 2 초록, 3 주황, …) |
| 오른쪽 아래 | 확신도 막대 (초록 길이 = 확률) |

화면이 안 나오면 다음 순서로 확인한다.

1. 뷰어에서 `hdmi bar`를 입력한다. 색 막대가 보이면 HDMI 출력은 정상이다.
2. 로그의 `mmcm locked`와 `monitor connected`를 확인한다.
3. 모니터의 입력 소스가 HDMI인지 확인한다.
4. 이 HDMI 출력은 25.0 MHz 픽셀 클럭을 쓴다. 표준 값 25.175 MHz와 조금 달라 일부 모니터가 받지 못할 수 있다.

### 7.1 Uno 메모리 (2026-12-08 보드에서 확인)

처음 올린 스케치는 부팅 직후 멈췄다. 원인은 두 가지였다.

| 원인 | 증상 | 조치 |
|---|---|---|
| 지도 512 B 때문에 RAM 부족 (스케줄러 시작 전 남은 힙 429 B, FreeRTOS idle 태스크 + 타이머 태스크·큐에 약 470 B 필요) | 스케줄러 시작 때 `malloc` 실패, 기본 훅이 D13(SPI SCK)을 깜빡이며 정지. USB 출력 없음 | 지도를 8비트(ADC/4, 256 B)로 저장. USB `X,Y,ADC` 줄은 10비트 그대로(학습 데이터 영향 없음), LiFi 지도는 `v×4+2`(±2) |
| I2C(A4/A5) 선이 없는데 TWI를 켜고 내부 풀업을 끔 | 떠 있는 선 잡음으로 TWI 인터럽트 반복 가능 | 내부 풀업 켬, 버스 오류 반복 시 TWI 재시작 |

이제 부팅하면 USB에 `boot: ...`와 남은 힙(바이트)을 찍고, 메모리 부족·스택 넘침은 `FATAL: ...`로 알린다.

## 8. 검증 범위

| 항목 | 방법 | 결과 |
|---|---|---|
| Uno 스케치 빌드 | Arduino IDE 내장 arduino-cli, `arduino:avr:uno` | 플래시 64 %, 전역 RAM 869 B (42 %) |
| Nucleo 빌드 | `make` | 통과 |
| Zybo PS 문법 | 호스트 clang + Xilinx 헤더 대체 파일, HDMI 있음·없음 두 경우 | 경고·오류 없음 (FreeRTOS 포트 asm 제외) |
| TMDS 인코더 | iverilog, 무작위 2만 개 → 복호 | 복호 오류 0, 누적 불균형 ±8 이내 |
| HDMI 블록 레지스터·타이밍 | iverilog (`-DSIM`) | ID·쓰기·읽기 정상, 1프레임 = 800×525 |
| CNN C 추론 | `export_weights.py --check`, 무작위 모델 | PyTorch 대비 로짓 차이 4×10⁻⁷ |
| 받은 int8 가중치 + ROI 전처리 | `export_weights.py ~/Desktop/weight --check` | C = numpy (3.7×10⁻⁷), onnxruntime과 분류 일치 |
| 스캔 제어 (보드) | Zybo 콘솔 `scan once` → Nucleo → SPI → Uno | Uno가 180×180도 스캔 시작, `scan stop`으로 중단 확인 (I2C 선 없이) |
| 뷰어 | 가짜 `G`/`K`/HDMI 로그를 `--replay` | 지도·진행 막대, 추론 상자·확률 막대·최근 목록, HDMI 상태 표시, `zscan_*.csv`·`ai_*.csv` 저장 |
| **미검증** | Vivado 합성·배치, 실제 모니터 출력, 보드 3개 연동 | 보드에서 확인 필요 |
