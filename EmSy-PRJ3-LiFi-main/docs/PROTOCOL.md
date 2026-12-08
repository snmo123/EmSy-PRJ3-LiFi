# 프로토콜과 레지스터

공통 정의는 `common/lifi_proto.h`, 계산은 `common/lifi_proto.c` 하나로 세 곳(Nucleo, Zybo, 호스트 시험)이 같이 쓴다.

## 1. 빛 프레임 (Nucleo → Zybo)

| 필드 | 크기 | 값 |
|---|---|---|
| 프리앰블 | 2 B | 0x55 0x55 |
| SFD | 1 B | 0xD5 |
| SEQ | 1 B | (tag << 4) \| idx — tag: 그림 번호 0~15 순환, idx: 조각 0~15 |
| LEN | 1 B | 0~32 |
| PAYLOAD | LEN B | 그림 4줄 (64 px × 4줄 = 32 B) |
| CRC16 | 2 B | CRC-16/CCITT-FALSE (다항식 0x1021, 초기값 0xFFFF), SEQ..PAYLOAD, 상위 바이트 먼저 |

- 비트 순서: 바이트마다 MSB 먼저. 맨체스터: **1 = 꺼짐→켜짐, 0 = 켜짐→꺼짐** (칩 2개).
- 보낼 프레임이 없을 때는 0x55를 계속 보낸다 (수신기 클럭 유지, 평균 밝기 일정).
- 그림 1장 = 64 × 64 1bpp = 512 B = 프레임 16개. 프레임 39 B = 312비트.

| 속도 코드 | 0 | 1 | 2 (기본) | 3 | 4 | 5 |
|---|---|---|---|---|---|---|
| bps | 500 | 1000 | 2000 | 4000 | 5000 | 8000 |
| 칩 주파수 (TIM2) | 1 kHz | 2 kHz | 4 kHz | 8 kHz | 10 kHz | 16 kHz |
| 프레임 송출 | 624 ms | 312 ms | 156 ms | 78 ms | 62 ms | 39 ms |
| 반 버퍼(64칩) 마감 | 64 ms | 32 ms | **16 ms** | 8 ms | 6.4 ms | 4 ms |
| PL 샘플 간격 (32/비트) | 62.5 µs | 31.3 µs | 15.6 µs | 7.8 µs | 6.25 µs | 3.9 µs |

## 2. 링크 UART 프레임 (Zybo ↔ Nucleo, 115200 8N1)

`AA 55 TYPE ARG CRC8` (5 B). CRC8: 다항식 0x07, 초기값 0, TYPE·ARG 두 바이트.

| TYPE | 이름 | 방향 | ARG |
|---|---|---|---|
| 0x01 | ACK | Z → N | SEQ |
| 0x02 | NAK | Z → N | 받은 SEQ 바이트 (손상됐을 수 있음: Nucleo는 보낸 칸과 맞을 때만 재전송, 아니면 타임아웃이 처리) |
| 0x10 | HELLO | N → Z | 속도 코드 |
| 0x11 | READY | Z → N | 속도 코드 (수신기가 맞춘 값) |
| 0x20 | SET_W | Z → N | 윈도우 1~8 |
| 0x21 | SET_ARQ | Z → N | 0/1 |
| 0x22 | SET_RATE | Z → N | 0~5, 0xFF = 가변저항 |
| 0x23 | SET_TEST | Z → N | 레이저 시험: 0 데이터, 255 계속 켬, 254 계속 끔, 1~253 깜빡임 Hz (Nucleo 콘솔 `laser ...`로도 가능, 최대 2000 Hz) |
| 0x24 | SCAN_CMD | Z → N | Uno 스캐너: 0 정지, 1 스캔 1회, 2 연속. Nucleo가 I2C `05 a`로 Uno에 전달 (Zybo 콘솔 `scan once|loop|stop`) |
| 0x25 / 0x26 | SERVO_A / SERVO_B | Z → N | Uno D5 / D6 각도 0~180. B를 받으면 Nucleo가 SPI MOSI `0x48, A, B`로 Uno에 전달 (Zybo 콘솔 `servo A B`) |
| 0x27 | PING | Z → N | 연결 점검 id. Nucleo가 PONG(0x32, N → Z, 같은 id)과 SPI_TEST(0x33, N → Z: bit0-4 정상 조각 0~16, bit5 스캐너 0x5B, bit6 I2C 응답, bit7 Uno 응답)로 답함 |
| 0x28 ~ 0x2B | RANGE_A0 / A1 / B0 / B1 | Z → N | 스캔 범위 D5 시작·끝, D6 시작·끝(도). B1을 받으면 Nucleo가 SPI MOSI `0x49, A0, A1, B0, B1`로 Uno에 전달 (Zybo 콘솔 `range A0 A1 B0 B1`) |
| 0x30 | IMG_DONE | N → Z | tag |

### 2.1 링크 수립과 ARQ

| 단계 | Nucleo | Zybo |
|---|---|---|
| 1 | Uno 상태 확인(I2C) → `LNK_UNO_OK` | |
| 2 | 속도 설정 후 HELLO(rate) 300 ms마다 | HELLO 받으면 TICK_DIV 설정, READY 응답 |
| 3 | READY → `LNK_ZYBO_OK`, AND 대기(UNO·ZYBO·TX), Src ↔ Arq `xEventGroupSync` 랑데부 | |
| 4 | 윈도우 세마포어 take → 프레임 → 송출 끝나면 재전송 타이머(250 ms, one-shot) 시작 | CRC 맞으면 ACK, 틀리면 NAK. 이미 받은 SEQ면 그림 반영 없이 ACK만 |
| 5 | ACK → 타이머 정지, 세마포어 give. NAK/타임아웃 → `xQueueSendToFront` (재전송 우선) | |
| 6 | 16개 모두 ACK → IMG_DONE(tag), 2초 쉬고 다음 그림 | 그림 완성 `D tag ms` |
| 끊김 | 연속 타임아웃 → `LNK_LOST` → 1단계부터 | 1초간 프레임 없으면 `L link lost` |

### 2.2 그림 종류 (LINK_IMG_KIND = 0x31, N→Z)

ARG = (kind << 4) | tag. Nucleo가 그림마다 첫 빛 프레임 전에 보낸다. kind 0은 64×64 1bpp 그림이다. kind 1은 Uno 스캐너의 16×16 uint16 LE 지도로, 조각 번호가 스캔 행이고 0xFFFF는 아직 안 잰 칸이다. 이 메시지를 모르는 이전 Zybo 소프트웨어는 무시한다. 스캐너 Uno는 I2C 상태 2번째 바이트를 0x81(bit7 = 스캐너)로 보낸다. 자세한 내용은 [SCAN_HDMI.md](SCAN_HDMI.md).

## 3. Uno 인터페이스 (Nucleo가 마스터)

### 3.1 I2C (주소 0x42, 100 kHz)

| 동작 | 바이트 | 뜻 |
|---|---|---|
| 읽기 4 B | `C3 n sel idx` | 0xC3 = 표지, n = 그림 수, sel = 선택 그림(bit7 = 시험 패턴), idx = 다음 조각 |
| 쓰기 `01 n` | SELECT | 그림 n 선택, 조각 0부터 |
| 쓰기 `02 n` | TESTPAT | 시험 패턴 n (0 세로 줄무늬, 1 가로 줄무늬, 2 전부 켬, 3 바이트 카운터) |
| 쓰기 `04 i` | SEEK | 다음 조각을 i로 (순서 복구) |
| 쓰기 `05 a` | SCAN (I2C 없으면 SPI MOSI 둘째 바이트 `0x40|a`로 같은 명령, 첫 바이트 `0x80|행` = 이 행 요청, 스캐너 응답 첫 바이트 0x5B) | 스캐너(`lifi_scan_uno`)만: a = 0 정지, 1 스캔 1회, 2 연속 스캔. PC 뷰어 스캔 버튼 → Nucleo 콘솔 `scan once/loop/stop` → 이 명령 |

### 3.2 SPI (250 kHz, 모드 0, NSS = PB12 GPIO)

NSS를 내리고 80 µs 뒤 35 B를 바이트마다 60 µs 간격으로 읽는다.

| 바이트 | 값 |
|---|---|
| 0 | 0x5A (준비됨 표지) |
| 1 | (img << 4) \| idx |
| 2..33 | 그림 데이터 32 B |
| 34 | 합계: 바이트 1..33의 8비트 합 |

검사 실패 시 Nucleo는 최대 6번 다시 읽고(필요하면 SEEK), 그래도 실패하면 내장 시험 그림으로 그 조각을 채운다 (`spi=재시도/실패`).

## 4. Zybo 콘솔 (PS UART1, 921600 8N1)

| 줄 | 형식 | 뜻 |
|---|---|---|
| I | `I tag` | 새 그림 시작 |
| R | `R row hex16` | 그림 한 줄 (8 B) |
| D | `D tag ms` | 그림 완성, 첫 조각부터 걸린 시간 |
| S | `S ok= crc= abort= dup= Bps= fer_ppm= ber_ppm= cpu= swload_permil= proc_us= dec= rate= delay= thr= amp= lock= viol= sfd= link= img= img_ms=` | 1초 통계 |
| M | `M lvl= min= max= thr= amp=` | 0.1초마다, 2 ms 동안 읽은 XADC 원시값(0~4095 = JA1 0~1 V)의 평균·최소·최대 (`mon 0`으로 끔) |
| L | `L text` | 로그 |
| C / CE | `C n w0 .. w15` (16비트 hex) / `CE` | 캡처 64줄 = 1024 샘플 |

캡처 워드: `[15] 슬라이서 s, [14] 비트 결정 시점, [13] locked, [12] in_frame, [11:0] LPF 샘플`.

| `S` 항목 | 뜻 |
|---|---|
| ok / crc / abort / dup | CRC 맞은 프레임 / CRC 오류 / 프레임 중 동기 상실 / 중복 SEQ |
| Bps | 최근 1초 그림 바이트 처리량 |
| fer_ppm | 프레임 오류율 = (crc + abort) / 전체 |
| ber_ppm | 비트 오류 추정 = fer_ppm / 288 (오류 프레임당 1비트 오류로 본 하한값) |
| cpu / swload_permil / proc_us | PS CPU 점유율 % / PS 복호기 ISR 부하 ‰ / 프레임 처리 최대 시간 |
| thr / amp / lock | 현재 문턱, 진폭 (XADC 코드), 클럭 잠금 |

### 4.1 스캔 지도 줄

`G tag 완료칸수 hex768`(지도, 칸마다 3자리, FFF = 안 잰 칸), `K tag cls 확률% 이름 추론µs [이름=확률% ...]`(CNN 결과, cls = -1 가중치 없음, 뒤 항목은 클래스별 확률).

## 5. PL 레지스터 (AXI-Lite, 기본 주소 0x43C0_0000)

실제 주소는 빌드 때 `zybo/build/lifi_addrmap.h`로 나오며 앱이 그대로 쓴다.

| 오프셋 | 이름 | 내용 |
|---|---|---|
| 0x000 | ID | 0x4C494649 ('LIFI') |
| 0x008 | CTRL | [0] en, [1] 고정 임계값, [2] invert, [3] irq_en, [4] 퍼셉트론, [6] 루프백, [8] 카운터 초기화 |
| 0x00C | TICK_DIV | 100 MHz / (32 × bps), 리셋값 1562 (2 kbps) |
| 0x010 | THR_CFG | [11:0] 고정 문턱, [15:12] EMA k, [27:16] 최소 진폭 |
| 0x014 | STATUS | [0] locked, [1] carrier, [2] in_frame, [6:4] FIFO 개수, [27:16] 현재 문턱 |
| 0x018 | SAMPLE | [27:16] LPF 샘플 (PS 복호기 입력) |
| 0x01C | AMP | [11:0] 진폭, [31:16] 마지막 퍼셉트론 출력 |
| 0x020~0x03C | 카운터 | frames, abort, badlen, sfd, overflow, viol, bits, raw samples |
| 0x040 / 0x044 / 0x048 | FIFO_INFO / FIFO_TS / POP | 프레임 FIFO(4칸 × 64 B) 상태, 타임스탬프, 꺼내기 |
| 0x04C | TIME_US | 자유 µs 카운터 |
| 0x050~0x05C | GEN | 시험 신호 발생기: CTRL(시작, 길이), LEVEL(꺼짐/켜짐 레벨), NOISE(잡음·ISI), DIV(칩 분주 = 클럭 오차 시험) |
| 0x060 / 0x064 | CAP_CTRL / CAP_WPTR | 캡처 무장·트리거 / 쓰기 위치 |
| 0x068 | BIAS | 퍼셉트론 바이어스 (int16) |
| 0x06C | SCRATCH | 읽기·쓰기 시험 |
| 0x070 | CAPS | 0x00200407 기능 비트 (확장 시 버전 확인용) |
| 0x100~0x13C | FIFO 데이터 | 맨 앞 프레임 바이트 |
| 0x200~0x27C | 가중치 | w[0..31] int8 |
| 0x300~0x33C | 발생기 버퍼 | 64 B |
| 0x1000~0x1FFC | 캡처 | 1024 워드 |

인터럽트 (IRQ_F2P): 61 = lifi_rx (레벨, FIFO 비어 있지 않음), 62 = UART Lite, 63 = GPIO, 64 = 예비(확장용).
