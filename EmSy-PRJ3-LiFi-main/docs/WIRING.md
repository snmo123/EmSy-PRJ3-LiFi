# 배선 가이드

세 보드(Uno → Nucleo → Zybo)와 광 송수신 회로를 연결하는 방법이다. **전원을 모두 끈 상태에서** 배선하고, 마지막에 GND 공통 연결을 확인한 뒤 전원을 넣는다.

## 0. 전체 연결 요약

| 연결 | 신호 | 보내는 쪽 | 받는 쪽 | 전압 | 비고 |
|---|---|---|---|---|---|
| Uno → Nucleo | SPI (그림 조각 35 B) | Uno D12 MISO | Nucleo PB14 | 5 V → FT 핀 | Nucleo가 마스터 |
| Nucleo → Uno | SPI SCK / MOSI / NSS | PB13 / PB15 / PB12 | Uno D13 / D11 / D10 | 3.3 V → Uno | Uno VIH 3.0 V 이상이라 3.3 V로 인식 |
| Nucleo ↔ Uno | I2C 100 kHz (설정·상태) | PB8 SCL / PB9 SDA | Uno A5 / A4 | **5 V 풀업** | 4.7 kΩ × 2 → 5 V |
| Nucleo → Zybo | 빛 (데이터) | PA8 → 레이저 모듈 (직결 또는 2N7000) | BPW34 → MCP6022 → JA1 | — | 2장 |
| Zybo → Nucleo | UART 115200 (ACK/NAK) | JE1 (V12) TX | PA10 RX | 3.3 V | 직결 |
| Nucleo → Zybo | UART 115200 (HELLO, IMG_DONE) | PA9 TX | JE2 (W16) RX | 3.3 V | 직결 |
| Zybo → PC | USB-UART 921600 | PROG/UART micro-USB | PC | — | 그림·통계 |
| Nucleo → PC | ST-LINK VCP 115200 | USB mini-B | PC | — | 송신 통계 `N ...` |
| Uno → PC | USB 115200 | USB-B | PC | — | 로그 (선택) |
| **GND** | 공통 | Uno GND, Nucleo GND, Zybo JA/JE GND | | | **반드시 연결** |

Uno와 Zybo는 직접 연결하지 않는다. 5 V 신호가 Zybo(3.3 V, 5 V 비허용)로 들어갈 길이 없다.

## 1. 핀 표

### 1.1 NUCLEO-F103RB

| 기능 | MCU 핀 | 헤더 위치 | 상대 | 설정 |
|---|---|---|---|---|
| 광 송신 | PA8 | Arduino D7 (CN9-8) / CN10-23 | 레이저 모듈 S 또는 2N7000 게이트 | TIM2 갱신 → DMA1 Ch2 → GPIOA->BSRR, **푸시풀 3.3 V** |
| USART1 TX | PA9 | Arduino D8 (CN5-1) | Zybo JE2 (W16) | 115200 8N1 |
| USART1 RX | PA10 | Arduino D2 (CN9-3) | Zybo JE1 (V12) | RXNE 인터럽트 → 스트림 버퍼 |
| SPI2 NSS | PB12 | CN10-16 | Uno D10 | GPIO 출력 (소프트웨어 NSS) |
| SPI2 SCK | PB13 | CN10-30 | Uno D13 | 250 kHz, 모드 0 |
| SPI2 MISO | PB14 | CN10-28 | Uno D12 | FT 핀 (5 V 입력 허용) |
| SPI2 MOSI | PB15 | CN10-26 | Uno D11 | |
| I2C1 SCL (리맵) | PB8 | Arduino D15 (CN5-10) | Uno A5 | 오픈드레인, 4.7 kΩ → 5 V |
| I2C1 SDA (리맵) | PB9 | Arduino D14 (CN5-9) | Uno A4 | 오픈드레인, 4.7 kΩ → 5 V |
| 가변저항 (속도) | PA4 | Arduino A2 (CN8-3) | 가변저항 와이퍼 | ADC1_IN4 + DMA1 Ch1, 양 끝은 3V3 / GND |
| RGB LED R / G / B | PA6 / PA7 / PB0 | D12 / D11 / A3 | 220 Ω → RGB LED | TIM3 CH1/2/3 PWM |
| 사용자 버튼 | PC13 | 보드 B1 (파란 버튼) | — | EXTI13 → MidLoad 켜고 끄기 |
| 콘솔 | PA2 / PA3 | ST-LINK VCP | PC | USART2 115200 |

> 주의: 보조 보드의 가변저항을 쓰면 와이퍼가 PA4(A2)에 오도록 꽂는다. 다른 핀이면 `board.c`의 `adc_init()` 채널을 바꾼다.

### 1.2 Arduino Uno

스캐너 스케치(`uno/lifi_scan_uno`)를 쓰면 D5/D6 서보, D8 스캔 레이저, A0 DM2007, D2 버튼이 추가되고 D7 LED는 쓰지 않는다. 핀 표는 [SCAN_HDMI.md](SCAN_HDMI.md) 2절에 있다. SPI/I2C 배선은 아래와 같다.


| 기능 | 핀 | 상대 | 비고 |
|---|---|---|---|
| SPI SS | D10 (PB2) | Nucleo PB12 | 내부 풀업, PCINT2로 상승 감지 |
| SPI MOSI | D11 | Nucleo PB15 | 사용 안 하지만 연결 (Nucleo는 0x00 송신) |
| SPI MISO | D12 | Nucleo PB14 | 그림 조각 출력 |
| SPI SCK | D13 | Nucleo PB13 | D13 내장 LED는 SCK라 깜박임 |
| I2C SDA | A4 | Nucleo PB9 | 슬레이브 0x42 |
| I2C SCL | A5 | Nucleo PB8 | |
| 그림 선택 버튼 | D2 (INT0) | 버튼 → GND | 내부 풀업, 누르면 다음 그림 |
| 상태 LED | D7 | 220 Ω → LED → GND | 그림 번호만큼 깜박임 |

### 1.3 Zybo Z7-20

| 기능 | Pmod 핀 | FPGA 핀 | 상대 | 비고 |
|---|---|---|---|---|
| XADC VAUX14 P | **JA1** | N15 | 수광부 출력 (분압 후, 0~0.9 V) | 아날로그 전용 Pmod |
| XADC VAUX14 N | **JA7** | N16 | GND | 단극 입력 기준 |
| 수광부 전원 3.3 V | JA6 (또는 JA12) | — | MCP6022 VDD (8번) | |
| GND | JA5 (또는 JA11) | — | 수광부 GND, 공통 GND | |
| UART TX (AXI UART Lite) | **JE1** | V12 | Nucleo PA10 | |
| UART RX (AXI UART Lite) | **JE2** | W16 | Nucleo PA9 | |
| GND | JE5 | — | Nucleo GND | |
| 디버그 출력 | JB1..JB4 | V8 / W8 / U7 / V7 | 오실로스코프 | s(슬라이서), bit_toggle, in_frame, locked |
| LED0..3 | 보드 LED | M14 / M15 / G14 / D18 | — | 하트비트, 링크, 수신 중, 최근 오류 |
| HDMI TX | J11 단자 | H16/H17, D19/D20, C20/B20, B19/A20, HPD E18 | 모니터 | 640×480 60 Hz DVI (`hdmi_scan_out.v`) |
| SW0 / SW1 | 보드 스위치 | G15 / P15 | — | SW0 = PS 복호기, SW1 = 퍼셉트론 복호기 |
| BTN0 / BTN1 | 보드 버튼 | K18 / P16 | — | BTN0 = 통계 초기화, BTN1 = 자가 시험 |

Pmod 핀 번호: 위쪽 줄 1·2·3·4·5(GND)·6(VCC 3.3 V), 아래쪽 줄 7·8·9·10·11(GND)·12(VCC 3.3 V). 1번 핀은 보드 실크의 네모 패드 쪽이다.

## 2. 광 송수신 회로

### 2.1 송신부 (Nucleo PA8 → 레이저 모듈)

PA8은 **푸시풀 3.3 V 출력**이다 (High = 켜짐, Low = 꺼짐). 풀업 저항은 쓰지 않는다. 두 방법 중 하나를 쓴다.

**A. 레이저 모듈 직결 (PRJ2 방식, 저항 0개)**

```
 Nucleo PA8 (D7) ──── 레이저 모듈 S
 Nucleo GND      ──── 레이저 모듈 −
                      레이저 모듈 가운데 핀: 연결 안 함
```

- 레이저 모듈(KY-008 등)은 전류 제한 저항이 내장되어 있다. 핀 하나가 내는 전류(약 20 mA)로 켜지므로 5 V에 직접 연결했을 때보다 조금 어둡다.

**B. 2N7000으로 5 V 구동 (더 밝음, 저항 0개)**

```
 +5V (Nucleo 5V 핀) ── 레이저 모듈 S
                       레이저 모듈 − ── 2N7000 Drain (D)
                                        2N7000 Source (S) ── GND
 Nucleo PA8 (D7) ──────────────────────  2N7000 Gate (G)
```

| 부품 | 설명 |
|---|---|
| 2N7000 다리 | 평평한 면을 정면으로, 다리 아래: **S – G – D** (왼쪽부터). 제조사마다 다를 수 있으니 데이터시트로 확인 |
| 게이트 3.3 V | 문턱 0.8~3 V라 레이저 모듈 전류(수십 mA)는 대개 충분히 켜진다. 어두우면 A로 바꿔 비교 |

- 확인: 모듈의 S에 5 V를 직접 넣으면 켜져야 한다 (모듈 정상).
- 동작 중에는 데이터가 초당 수천 번 깜빡여 **계속 켜진 것처럼** 보이는 것이 정상이다. 휴대폰 카메라로 보면 가로 줄무늬가 생긴다.
- 이전 펌웨어(오픈드레인)는 10 kΩ → 5 V 풀업이 있어야만 High가 나왔다. **지금 펌웨어에서는 풀업을 빼야 한다** (3.3 V 출력 핀에 5 V가 걸림).
- LED를 쓸 때는 B에서 레이저 모듈 대신 `5 V → 100 Ω → LED(+) → LED(−) → Drain`.

### 2.2 수신부 (BPW34 + MCP6022 TIA → 분압 → JA1)

```
            Cf 1 nF (LED 47 pF)
             ┌────||────┐
             │ Rf 4.7 kΩ (LED 100 kΩ)
             ├───/\/\/──┤
             │           │
 BPW34 K ────┴── 2 (−IN) │
                 U1A ──── 1 (OUT) ── R_a 27 kΩ ──┬── Zybo JA1 (N15, VAUX14P)
 (Vref) ──────── 3 (+IN)                         ├── R_b 10 kΩ ── GND
 BPW34 A ── GND                                  └── C_in 1 nF ── GND (선택)
                                                      Zybo JA7 (N16, VAUX14N) ── GND
 MCP6022: 8 (VDD) = Zybo JA6 3.3 V, 4 (VSS) = GND, 8–4 사이 100 nF + 1 µF
 미사용 U1B: 5 (+IN) = GND, 6 (−IN) ─ 7 (OUT) 연결 (팔로워)
```

| MCP6022 핀 | 이름 | 연결 |
|---|---|---|
| 1 | U1A OUT | Rf∥Cf 한쪽, R_a 27 kΩ |
| 2 | U1A −IN | Rf∥Cf 다른 쪽, BPW34 캐소드 |
| 3 | U1A +IN | GND (기본) 또는 Vref 0.3 V (선택, 아래) |
| 4 | VSS | GND |
| 5 | U1B +IN | GND |
| 6 / 7 | U1B −IN / OUT | 서로 연결 |
| 8 | VDD | Zybo JA6 (3.3 V) |

| 부품 | 값 | 설명 |
|---|---|---|
| BPW34 | 포토다이오드 | **캐소드(K) = 표시가 있는 쪽 / 짧은 다리 → −IN**, 애노드(A) → GND. 출력 = Vref + Iph × Rf |
| Rf | **레이저: 4.7 kΩ** (PRJ2와 같음) / LED: 100 kΩ | 레이저에 100 kΩ를 쓰면 출력이 3.3 V에 붙어(포화) 깜빡임이 사라진다 |
| Cf | **레이저: 1 nF** / LED: 47 pF | Rf × Cf ≈ 4.7 µs → 대역 약 34 kHz (8 kbps 칩 16 kHz까지 통과). 발진 방지용이니 빼지 않는다 |
| R_a / R_b | 27 kΩ / 10 kΩ | 0~3.3 V → 0~0.89 V. XADC 단극 입력 범위 0~1 V |
| C_in (선택) | 1 nF | 분압 출력(약 7.3 kΩ)과 함께 약 22 kHz 저역 통과, XADC 샘플링 전하 공급. 8 kbps를 쓸 때는 470 pF 이하 |
| Vref (선택) | 3.3 V → 100 kΩ / 10 kΩ 분압 + 1 µF ≈ 0.3 V | 어두울 때 출력이 0 V 레일에 붙지 않게 한다. 없어도 적응 임계값으로 동작한다 |

**Rf 조정 (중요)**: 처음 켠 뒤 Zybo 콘솔 `S` 줄의 `amp`(진폭)와 `thr`(문턱)을 본다.

| 증상 (S 줄) | 원인 | 조치 |
|---|---|---|
| `amp` < 40, `lock=0` | 빛이 약함 | Rf 100 k → 220 kΩ (Cf 22 pF), 거리 줄이기, LED·수광부 축 맞추기 |
| `thr` ≈ 4000 이상, `amp` 작음 | 포화 (레이저에 Rf 100 k, 주변광, 너무 가까움) | 레이저면 Rf 4.7 kΩ ∥ 1 nF, 그래도 포화면 1 kΩ ∥ 4.7 nF, 차광 튜브 |
| 빛을 비춰도 `thr`이 0 근처 그대로 | BPW34 방향 반대 | 다이오드를 뒤집는다 |
| `amp` 충분한데 `viol` 급증 | 대역 부족 또는 발진 | Cf 확인, C_in 제거, 속도 낮추기 |

> `thr`, `amp`는 XADC 12비트 코드(0~4095 = 0~1 V)다. 칩 켜짐/꺼짐 차이가 200 코드(약 50 mV) 이상이면 안정적이다.

- 주변광: BPW34 앞에 검은 빨대나 종이 튜브(2~3 cm)를 씌운다. 형광등 100/120 Hz 깜박임과 느린 밝기 변화는 PL의 적응 임계값(EMA)이 제거한다.
- MCP6022는 3.3 V 단일 전원 rail-to-rail이라 출력이 3.3 V를 넘지 않고, 분압 후 0.89 V 이하이므로 XADC에 안전하다. **5 V로 구동하지 않는다.**
- JA는 XADC 전용 Pmod라 보드 위에 직렬 저항·커패시터가 있다. 디지털 신호를 꽂지 않는다.

### 2.2.1 임시 대체: DM2007 포토다이오드 모듈 (4핀, BPW34 회로를 빼고 시험)

BPW34 + MCP6022 회로를 잠시 빼고, 시판 포토다이오드 모듈(DM2007: 포토다이오드 + LM393 비교기, 핀 VCC·GND·DO·AO)을 같은 자리에 꽂는다.
**분압 저항 27 kΩ / 10 kΩ 는 그대로 쓴다.** 모듈 출력이 0~3.3 V라 분압 없이 JA1에 넣으면 XADC 범위(1 V)를 넘는다.

```
 Zybo JA6 (3.3 V) ─── 모듈 VCC
 Zybo JA5 (GND)   ─── 모듈 GND
 모듈 AO (또는 DO) ── 27 kΩ ──┬── Zybo JA1 (VAUX14P)
                              10 kΩ
                               │
                              GND ── Zybo JA7 (VAUX14N)
```

| 모듈 핀 | 연결 | 비고 |
|---|---|---|
| VCC | Zybo JA6 **3.3 V** | 5 V 금지 (출력이 5 V가 되면 분압 후 1.35 V로 XADC 범위 초과) |
| GND | Zybo JA5, 공통 GND | |
| AO | 27 kΩ → JA1 (10 kΩ → GND) | **먼저 이것으로 시험**: 아날로그, 빛 세기 비례 |
| DO | (AO 대신) 같은 분압으로 JA1 | 비교기 디지털 출력. 모듈 가변저항으로 문턱 조절, 약한 빛(반사)에 유리할 수 있음 |

| 항목 | 내용 |
|---|---|
| 극성 | 이런 모듈은 대개 **빛이 많을수록 AO 전압이 내려가고**, 빛이 문턱을 넘으면 DO가 LOW(모듈 LED 켜짐). 뷰어 **`극성 반전 켬 (DM2007)`** (= `invert 1`) |
| 극성 확인 | 뷰어 `켜기` / `끄기`로 수광 평균을 비교: 켰을 때 평균이 **내려가면** 반전 켬, 올라가면 반전 끔 |
| 감도 | AO는 포토다이오드 + 고정 저항(보통 10 kΩ) 구조로 예상 → 직접 비춤은 충분, 반사광은 BPW34 + 100 kΩ TIA보다 약할 수 있음 |
| DO 쓸 때 | `laser on` 상태에서 모듈 LED가 켜지고 `laser off`에서 꺼지도록 가변저항을 맞춘 뒤 데이터 송신 |
| 되돌리기 | 모듈을 빼고 BPW34 회로 복귀 → 뷰어 `반전 끔 (BPW34)` (`invert 0`) |

### 2.3 배치

| 항목 | 권장 |
|---|---|
| 거리 | 10~30 cm, 처음엔 10 cm에서 시작해 늘린다 |
| 축 | LED와 BPW34가 마주 보게, 같은 높이 |
| 차광 | 수광부 튜브 2~3 cm, 시연 장소의 조명 바로 아래는 피한다 |
| 고정 | 둘 다 브레드보드에 고정, 케이블 장력으로 축이 틀어지지 않게 |

## 3. 보드 간 신호선

### 3.1 Uno ↔ Nucleo (SPI + I2C)

```
 Uno D10 ───── Nucleo PB12 (CN10-16)   NSS
 Uno D13 ───── Nucleo PB13 (CN10-30)   SCK
 Uno D12 ───── Nucleo PB14 (CN10-28)   MISO (Uno → Nucleo, 5 V)
 Uno D11 ───── Nucleo PB15 (CN10-26)   MOSI
 Uno A4  ──┬── Nucleo PB9  (D14)       SDA
           └── 4.7 kΩ ── +5 V
 Uno A5  ──┬── Nucleo PB8  (D15)       SCL
           └── 4.7 kΩ ── +5 V
 Uno GND ───── Nucleo GND
```

- **I2C 풀업을 5 V로 하는 이유**: Uno(ATmega328P) I2C 입력 High 기준은 0.7 × 5 V = 3.5 V라서 3.3 V 풀업은 경계값이다. PB8/PB9는 5 V 허용(FT) 핀이라 5 V 풀업이 안전하다 (설계안의 3.3 V 풀업에서 바꿈). Uno 쪽 내부 풀업은 스케치에서 끈다.
- PB12~PB15는 모두 FT 핀이다. Uno가 Nucleo로 내보내는 5 V(D12 MISO)는 문제없다.
- 선 길이는 20 cm 이하. SPI 250 kHz라 여유가 크다.
- 5 V 풀업 전원은 Nucleo 5V 핀이나 Uno 5V 핀 어느 쪽이든 된다 (GND가 공통이므로).

### 3.2 Nucleo ↔ Zybo (UART)

```
 Nucleo PA9  (D8) ───── Zybo JE2 (W16)  Nucleo TX → Zybo RX
 Nucleo PA10 (D2) ───── Zybo JE1 (V12)  Zybo TX → Nucleo RX
 Nucleo GND       ───── Zybo JE5 (GND)
```

- 둘 다 3.3 V 로직이라 직결한다. **TX ↔ RX 교차**를 확인한다.
- Zybo JE 쪽에는 5 V 신호가 절대 들어가면 안 된다. Uno 선을 JE에 꽂지 않는다.

### 3.3 GND

| 연결 | 방법 |
|---|---|
| Uno GND ↔ Nucleo GND | SPI 묶음과 함께 |
| Nucleo GND ↔ Zybo JE5 | UART 묶음과 함께 |
| Zybo JA5 ↔ 수광부 GND | 수광부 전원과 함께 |
| 송신부 GND (2N7000 S) | Nucleo GND |

세 보드를 각각 USB로 같은 PC에 연결하면 USB GND로도 이어지지만, 신호선 옆에 GND 선을 반드시 따로 둔다.

## 4. 전원

| 보드 | 전원 | 비고 |
|---|---|---|
| Zybo Z7-20 | 5 V 외부 어댑터(JP6 = WALL) 권장, 또는 USB(JP6 = USB) | USB 전원은 PL 사용 시 부족할 수 있다 |
| Nucleo | ST-LINK USB | LED 20~30 mA는 5 V 핀으로 충분 |
| Uno | USB | |
| 수광부 | Zybo JA6 3.3 V | MCP6022 전류 < 1 mA |

## 5. 배선 점검표 (전원 넣기 전)

| 확인 | 방법 | 기준 |
|---|---|---|
| GND 공통 | 멀티미터 저항 측정: Uno GND – Zybo JE5 | 0 Ω 부근 |
| JA1 전압 범위 | 수광부만 연결, Zybo 전원 켠 뒤 손전등을 비춤 | 0~0.9 V, 1 V 넘으면 안 됨 |
| 레이저 모듈 | S에 5 V를 잠깐 직접 넣음 | 켜짐 (이후 PA8로 연결) |
| I2C 풀업 | 전원 켠 뒤 SDA, SCL 전압 | 약 5 V (유휴) |
| UART 교차 | PA9 ↔ JE2, PA10 ↔ JE1 | |
| Zybo 핀에 5 V 없음 | JA·JE 모든 핀 전압 | 3.3 V 이하 |
