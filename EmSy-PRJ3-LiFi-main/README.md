# LiFi 광통신: 빛으로 그림을 보낸다

Uno에 저장한 64×64 흑백 그림(512 B)을 Nucleo가 패킷으로 나눠 LED 빛(맨체스터 부호)으로 보내고, Zybo Z7-20의 PL 수신기가 XADC로 받아 복호해 PC 화면에 복원한다. 오류 검사·재전송·흐름 제어는 세 보드의 FreeRTOS 객체로 구현했다.

```
 Uno (그림 원본) ──SPI·I2C──▶ Nucleo-F103RB (송신기) ──빛──▶ Zybo Z7-20 (PL 수신 + PS FreeRTOS) ──USB-UART──▶ PC 뷰어
                                     ▲                                   │
                                     └──────── UART ACK/NAK ─────────────┘
```

## 문서

| 문서 | 내용 |
|---|---|
| [docs/USAGE.md](docs/USAGE.md) | **사용법 한 장 정리**: 보드에 올리기, 켜는 순서, 뷰어, 명령, 수광부 점검, 거리 측정 |
| [docs/SCAN_HDMI.md](docs/SCAN_HDMI.md) | **스캔 지도 → LiFi → Zybo CNN 분류 → PC·HDMI**: Uno 스캐너, 가중치 학습·업로드, HDMI 화면 |
| [docs/WIRING.md](docs/WIRING.md) | **배선**: 핀 표, BPW34+MCP6022 수광부, 2N7000 LED 구동, 점검표 |
| [docs/BUILD_RUN.md](docs/BUILD_RUN.md) | **빌드와 켜는 법**: Windows TCL 원클릭 빌드, SD 부팅, Nucleo/Uno 기록, 켜는 순서, 문제 해결, 명령 |
| [docs/PROTOCOL.md](docs/PROTOCOL.md) | 빛 프레임, 링크 UART, Uno SPI/I2C, 콘솔 줄 형식, PL 레지스터 맵 |
| [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md) | M1~M6 실험 절차와 지표 |
| [docs/EXPANSION.md](docs/EXPANSION.md) | 자원 여유, 확장 지점, 추천 AI 연산 |

## 빠른 시작

| 순서 | 할 일 |
|---|---|
| 1 | Windows: Zybo Z7-20 보드 파일 설치 후 `zybo\build_all.bat` → `zybo\build\sd\BOOT.BIN` |
| 2 | BOOT.BIN을 FAT32 SD 루트에 복사, JP5 = SD |
| 3 | `cd nucleo && make` → `build/lifi_nucleo.bin`을 `NODE_F103RB` 드라이브에 복사 |
| 4 | Arduino IDE에 FreeRTOS(feilipu) 라이브러리 설치 → `uno/lifi_uno/lifi_uno.ino` 업로드 |
| 5 | [WIRING.md](docs/WIRING.md)대로 배선, GND 공통 |
| 6 | Uno → Zybo → `python pc/lifi_viewer.py --zybo COMx` → Nucleo 순서로 켬 |

## 폴더

| 폴더 | 내용 | 검증 |
|---|---|---|
| `common/` | 프레임·CRC·링크 코덱, 소프트웨어 맨체스터 복호기 (세 곳 공용 C) | 호스트 시험 통과 |
| `zybo/rtl/` | PL 수신기 Verilog: XADC 샘플러, 적응 임계값, DPLL 클럭 복원, 맨체스터 복호, 퍼셉트론, 캡처, 시험 신호 발생기, AXI-Lite | Icarus 시뮬레이션 통과, Verilator lint |
| `zybo/vivado/build_hw.tcl` | 블록 디자인 → 비트스트림 → XSA (Vivado 2022.2 배치 모드) | Windows에서 실행 필요 |
| `zybo/vitis/build_sw.tcl` | FSBL + FreeRTOS BSP + 앱 + BOOT.BIN (XSCT) | Windows에서 실행 필요 |
| `zybo/sw/src/` | Zybo PS FreeRTOS 앱 (태스크 8개) | 문법 검사만 (BSP 필요) |
| `nucleo/` | Nucleo FreeRTOS 송신기 (레지스터 직접 제어, Makefile, FreeRTOS 10.3.1 포함) | arm-none-eabi-gcc 빌드 경고 0 |
| `uno/lifi_uno/` | Uno Arduino_FreeRTOS 스케치 (SPI·I2C 슬레이브 레지스터 직접 제어) | avr-gcc 컴파일 확인 |
| `pc/` | 뷰어(tkinter + pyserial), 퍼셉트론 학습 | 합성 데이터로 확인 |
| `tools/` | 그림 → `images.h` 생성기 | |

## FreeRTOS 기능 사용처

| 기능 | Nucleo | Zybo PS | Uno |
|---|---|---|---|
| 선점 우선순위 (rate-monotonic) | TxFeed 5 > LinkRx·Arq 4 > Src 3 > MidLoad·Ui 2 > Stats 1 | RxFrame 5 > AckTx·LinkRx 4 > ImageAsm 3 > Cmd·Display 2 > Logger 1 | SpiSrc 3 > Cfg 2 > Led 1 |
| 뮤텍스 + 우선순위 상속 | 통계 블록 (TxFeed·Stats), VCP 콘솔 | 그림 버퍼, 콘솔 UART (잠금 순서 그림 → 콘솔) | Serial 출력 |
| 우선순위 역전 재현 | `LOCK_BINSEM=1` 빌드 + MidLoad (M1) | | |
| 이진 세마포어 | 버튼 EXTI → MidLoad | PL 프레임 IRQ → RxFrame | SPI 청크 완료(SS 상승) → SpiSrc, INT0 버튼 → Cfg |
| 카운팅 세마포어 | 슬라이딩 윈도우 W칸 | | |
| 큐 | 송신 대기열 (재전송은 `xQueueSendToFront`), ARQ 사건 | ACK 큐, 그림 조각 큐 | I2C 명령·이벤트 |
| 태스크 알림 | DMA 반/완료 IRQ → TxFeed | 1초 타이머 → Logger | |
| 이벤트 그룹 | ACK·NAK·타임아웃 OR 대기, 링크 수립 AND, `xEventGroupSync` 랑데부 | 시스템 상태 (링크, 자가 시험) | |
| 스트림 버퍼 | USART1 수신 → LinkRx | PC 명령 수신, UART Lite 수신 | |
| 메시지 버퍼 | | 가변 길이 로그 → Logger | |
| 소프트웨어 타이머 | 재전송 one-shot × 8 | ACK 지연 주입 one-shot × 8, 1초 통계 auto-reload | |
| FromISR 규칙 | 모든 ISR `...FromISR` + `portYIELD_FROM_ISR`, NVIC 우선순위 ≥ 5 | GIC 우선순위 0xA0 | `...FromISR` |
| 레지스터 주변장치 | TIM2+DMA→BSRR, SPI2, I2C1, ADC1+DMA, TIM3 PWM, EXTI | XADC, AXI-Lite, UART1 보레이트 | SPI·TWI 슬레이브, PCINT, PORT |

## 설계안에서 바꾼 점

| 항목 | 설계안 | 구현 | 이유 |
|---|---|---|---|
| 수광 소자 | 포토트랜지스터 + 10 kΩ | **BPW34 포토다이오드 + MCP6022 TIA** (PRJ2 부품) | 응답이 빠르고 선형, Rf로 감도 조절 |
| 광원 구동 | LED + NPN 2N2222 + 1 kΩ, PA0 | **레이저 모듈**, PA8 푸시풀로 S 직결 또는 **2N7000** 경유 (저항 0개) | PRJ2 부품, 저항 최소화 |
| I2C 풀업 | 3.3 V | **5 V** | Uno VIH 3.5 V. PB8/PB9가 5 V 허용 핀 |
| Nucleo 빌드 | CubeIDE | Makefile + FreeRTOS 소스 포함 (CubeIDE로 옮겨도 됨) | 명령 한 줄 빌드, 생성 코드 덮어쓰기 방지 |
| 속도 | 1~5 kbps | 0.5~8 kbps 6단계 | M3에서 PS 복호기 한계를 넘는 구간 확보 |
| 추가 | — | PL 퍼셉트론 복조기, 캡처, 시험 신호 발생기, 예비 IRQ | 확장·AI 실험 대비 ([EXPANSION.md](docs/EXPANSION.md)) |

## 검증 상태

| 항목 | 상태 |
|---|---|
| 코덱·소프트웨어 복호기 (호스트, ±1 % 클럭 오차·주변광·잡음, 6개 속도) | 통과 |
| PL 수신기 RTL 시뮬레이션 (ID, 루프백, 퍼셉트론, 캡처, 외부 신호 4프레임) | 통과 |
| Nucleo 펌웨어 빌드 (뮤텍스/이진 세마포어 두 가지) | 경고 0, 플래시 약 19 KB, RAM 약 11.8 KB |
| Uno 스케치 컴파일 (avr-gcc, FreeRTOS 헤더 대체) | 통과 |
| Vivado/Vitis TCL | **Windows에서 아직 실행하지 않음** (Mac에서 실행 불가) |
| 실제 보드 동작 | **하드웨어 시험 전** — 수치는 모두 예상값 |
