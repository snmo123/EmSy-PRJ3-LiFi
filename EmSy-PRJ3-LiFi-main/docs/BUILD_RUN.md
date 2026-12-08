# 빌드와 실행 가이드

순서: **(1) Zybo 빌드(Windows) → (2) SD 카드 → (3) Nucleo 기록 → (4) Uno 기록 → (5) 배선 → (6) 켜는 순서 → (7) PC 뷰어**.
배선은 [WIRING.md](WIRING.md)를 먼저 끝낸다.

## 1. Zybo Z7-20 (Windows, Vivado/Vitis 2022.2)

### 1.1 처음 한 번: 보드 파일 설치

`build_hw.tcl`은 Zybo Z7-20 보드 파일로 PS7(DDR, MIO, 클럭)을 설정한다. 없으면 바로 멈춘다. 아래 셋 중 하나만 하면 된다.

| 방법 | 내용 |
|---|---|
| A. Board Store (인터넷, 가장 쉬움) | Vivado Tcl Console에 `xhub::refresh_catalog [xhub::get_xstores xilinx_board_store]` → `xhub::install [xhub::get_xitems *zybo-z7-20*]` |
| B. 저장소 안에 복사 (관리자 권한 불필요) | GitHub Digilent/vivado-boards → Code → Download ZIP → `new/board_files/zybo-z7-20` 폴더를 `zybo/boards/zybo-z7-20` 으로 복사. 스크립트가 자동으로 찾는다 |
| C. Vivado 설치 폴더에 복사 | 같은 폴더를 `<Vivado 설치>/2022.2/data/boards/board_files/` 아래에 복사 후 Vivado 재시작 |

B·C 결과로 `...\zybo-z7-20\A.0\board.xml` 이 있어야 한다.

### 1.2 한 번에 빌드

저장소를 Windows로 가져온 뒤(예: `C:\work\PRJ3`, **경로에 한글·공백이 없게**), 명령 프롬프트에서:

```bat
cd C:\work\PRJ3\zybo
build_all.bat
```

| 옵션 | 방법 |
|---|---|
| 설치 경로가 다름 | `set XILINX_ROOT=D:\Xilinx` 후 실행 |
| 병렬 작업 수 | `build_all.bat 8` (기본 4) |
| 하드웨어만 다시 | `%XILINX_ROOT%\Vivado\2022.2\bin\vivado.bat -mode batch -source vivado\build_hw.tcl` |
| 소프트웨어만 다시 (C 수정 후) | `%XILINX_ROOT%\Vitis\2022.2\bin\xsct.bat vitis\build_sw.tcl` |

자동으로 하는 일:

| 단계 | 스크립트 | 산출물 (`zybo/build/`) | 시간(예상) |
|---|---|---|---|
| 블록 디자인 (PS7 + lifi_rx + UART Lite + GPIO + 인터럽트) | `vivado/build_hw.tcl` | `vivado/` 프로젝트 | 1분 |
| 합성 · 구현 · 비트스트림 | 〃 | `lifi_zybo.bit`, `reports/*.txt` | 10~20분 |
| XSA 내보내기, 주소 헤더 | 〃 | `lifi_zybo.xsa`, `lifi_addrmap.h` | |
| 플랫폼 (FSBL + FreeRTOS 10 BSP) | `vitis/build_sw.tcl` | `vitis_ws/lifi_plat` | 2~3분 |
| 앱 (`sw/src` + `common` 복사, Release) | 〃 | `vitis_ws/lifi_rx/Release/lifi_rx.elf` | 1분 |
| BOOT.BIN (FSBL + 비트스트림 + 앱) | 〃 (bootgen) | **`sd/BOOT.BIN`** | |

끝에 `DONE: ...\build\sd\BOOT.BIN` 이 나오면 성공이다. 실패하면 `build/vivado.log`, Vitis 출력의 첫 `ERROR`를 본다.

| 자주 나는 오류 | 원인 | 조치 |
|---|---|---|
| `board files are not installed` | 1.1 미완료 | 1.1 수행 |
| `Vivado not found` | 설치 경로 다름 | `set XILINX_ROOT=...` |
| 타이밍 위반 (`reports/timing.txt`의 WNS < 0) | 거의 없음 (100 MHz, 논리 작음) | 리포트 확인 후 알려 주기 |
| `bootgen failed` | PATH에 bootgen 없음 | 출력된 bootgen 명령을 Vitis Shell에서 직접 실행 |
| Vitis 템플릿 이름 오류 | 버전 차이 | 스크립트가 "FreeRTOS Hello World"로 자동 대체, 그래도 실패하면 로그 전달 |

### 1.2.1 GUI 명령창에서 직접 실행 (bat 대신)

경로 구분자는 Tcl 안에서 **`/`** 를 쓴다 (`\` 는 Tcl 이스케이프 문자). 명령창에서 실행하면 끝나도 창이 닫히지 않는다.

| 단계 | 어디서 | 입력 |
|---|---|---|
| 1 | Vivado 2022.2 실행 → 아래 **Tcl Console** | `source C:/work/PRJ3/zybo/vivado/build_hw.tcl` |
| 2 | 시작 메뉴 → **Xilinx Software Command Line Tool 2022.2** (XSCT 창) | `source C:/work/PRJ3/zybo/vitis/build_sw.tcl` |

- 1단계가 끝나면 Vivado에 `zybo/build/vivado_proj` 프로젝트가 열린 채로 남는다 (블록 디자인 확인 가능).
- 2단계는 Vitis GUI의 XSCT Console에서도 되지만, Vitis가 다른 워크스페이스를 열고 있으면 충돌할 수 있어 독립 XSCT 창을 권장한다.
- 병렬 작업 수를 바꾸려면 1단계 전에 `set argc 1; set argv 8` 을 입력한다.

### 1.3 개발 중 빠른 실행 (SD 없이 JTAG)

JP5를 **JTAG**에 두고 USB(PROG/UART)만 연결한 뒤:

```bat
%XILINX_ROOT%\Vitis\2022.2\bin\xsct.bat vitis\run_jtag.tcl
```

비트스트림을 올리고 ps7_init 후 ELF를 실행한다. C 코드만 바꿨을 때는 `vitis\build_sw.tcl` → `run_jtag.tcl` 순서로 1~2분이면 된다.

## 2. SD 카드 부팅

| 단계 | 내용 |
|---|---|
| 1 | microSD를 **FAT32**로 포맷 (32 GB 이하 권장) |
| 2 | `zybo\build\sd\BOOT.BIN` 을 SD **루트**에 복사 (폴더 안에 넣지 않음, 파일 하나뿐) |
| 3 | Zybo 뒷면 microSD 슬롯에 꽂는다 |
| 4 | 부팅 모드 점퍼 **JP5 = SD** |
| 5 | 전원 점퍼 **JP6 = WALL**(외부 5 V 어댑터) 또는 USB |
| 6 | 전원 스위치 ON → 녹색 DONE LED가 켜지면 PL 구성 완료, LED0이 1초마다 깜박이면 FreeRTOS 동작 |

부팅 메시지(PC 뷰어 또는 921600 bps 터미널):

```
L PL id=4C494649 caps=00200407
L commands: dec pl|ps|nn  w N  arq 0|1  delay MS  rate N|pot  thr auto|V
L           k N  minamp N  invert 0|1  selftest [noise] [isi]  cap  wt i v  bias v  stat  clear  mon 0|1
S ok=0 crc=0 ...   (1초마다)
```

`L ERROR: PL receiver not found` 가 나오면 BOOT.BIN에 비트스트림이 빠졌거나 다른 XSA로 만든 것이다. 1.2를 다시 한다.

## 3. Nucleo-F103RB (Mac 또는 Windows)

### 3.1 빌드

`arm-none-eabi-gcc`만 있으면 된다 (CubeIDE 불필요). FreeRTOS 10.3.1과 CMSIS는 `nucleo/third_party/`에 들어 있다.

```bash
cd nucleo
make                 # build/lifi_nucleo.bin   (통계 잠금 = 뮤텍스, 기본)
make LOCK_BINSEM=1   # build_binsem/lifi_nucleo.bin (M1 우선순위 역전 실험용)
```

크기(확인값): 플래시 약 19 KB / 128 KB, RAM 약 11.8 KB / 20 KB (FreeRTOS 힙 10 KB 포함).

### 3.2 기록

| 방법 | 명령 |
|---|---|
| 드래그 앤 드롭 (가장 쉬움) | USB를 꽂으면 생기는 `NODE_F103RB` 드라이브에 `.bin` 복사 |
| 스크립트 | `make flash` 또는 `./flash.sh build_binsem/lifi_nucleo.bin` (st-flash → openocd → 드라이브 복사 순으로 시도) |
| STM32CubeProgrammer | `.bin` 을 0x08000000 에 기록 |

### 3.3 동작 확인 (ST-LINK VCP 115200)

| 출력 | 뜻 |
|---|---|
| `src: Uno not answering on I2C -> built-in test pattern` | Uno가 없거나 I2C 배선 문제. 내장 시험 그림으로 계속한다 |
| `src: HELLO rate=2000 bps, waiting for Zybo READY` | Zybo 응답 대기 (RGB 빨강 깜박임) |
| `src: link up (Uno OK, Zybo READY, TX DMA running)` | 세 보드 준비 완료 (RGB 파랑 = 송신 중, 초록 = 그림 사이 휴지) |
| `N t=.. img=.. fr=.. ack=.. retx=.. und=.. lockwait_us=.. inh=.. W=4 rate=2000 lock=MUTEX cpu=..` | 1초 통계 |

## 4. Arduino Uno

| 단계 | 내용 |
|---|---|
| 1 | Arduino IDE → 라이브러리 관리 → **"FreeRTOS" (Richard Barry, feilipu 판)** 설치 → `Arduino_FreeRTOS.h` |
| 2 | (그림을 바꿀 때만) `python3 tools/make_images.py` → `uno/lifi_uno/images.h` 다시 생성 |
| 3 | `uno/lifi_uno/lifi_uno.ino` 열기 → 보드 Arduino Uno → 업로드 |
| 4 | 시리얼 모니터 115200: `LiFi Uno ready: images=5 I2C 0x42, SPI slave` |

업로드 중에는 SPI 선(D10~D13)을 빼 두는 것이 안전하다 (ISP 핀과 겹친다). 업로드가 실패하면 D13·D12 선을 뽑고 다시 한다.

## 5. 켜는 순서

| 순서 | 동작 | 확인 |
|---|---|---|
| 1 | 모든 배선 확인 ([WIRING.md](WIRING.md) 5절 점검표) | GND 공통 |
| 2 | **Uno** USB 연결 | D7 LED가 1번 깜박이고 쉼 (그림 0) |
| 3 | **Zybo** SD 부팅 (JP5 = SD, 전원 ON) | DONE LED, LED0 깜박임 |
| 4 | PC 뷰어 실행 (7절) — Zybo 포트 | `L PL id=4C494649 ...` |
| 5 | **Nucleo** USB 연결 (또는 리셋 버튼) | RGB 빨강 → 파랑, 뷰어에 그림이 한 줄씩 채워짐 |
| 6 | (선택) 뷰어에 Nucleo 포트도 연결 | `[nucleo] N t=...` 통계 |

순서가 바뀌어도 동작한다: Nucleo는 Zybo의 READY가 올 때까지 300 ms마다 HELLO를 반복하고, Zybo가 재부팅되면 링크 끊김(`LNK_LOST`)을 감지해 다시 HELLO부터 시작한다.

정상 동작 기준 (2 kbps, W = 4):

| 항목 | 기대값 (예상) |
|---|---|
| 그림 1장 | 약 2.5~3 s (`D tag ms`) |
| `S` 줄 | `ok` 증가, `crc`·`abort` 0 근처, `lock=1`, `link=1` |
| Zybo LED | LED0 하트비트, LED1 링크, LED2 수신 중, LED3 최근 오류 |
| Nucleo `N` 줄 | `und=0`(DMA 언더런 없음), `retx` 작음 |

## 6. 첫 실행 문제 해결

| 증상 | 확인 | 조치 |
|---|---|---|
| 뷰어에 `S` 줄만 나오고 `ok=0`, `lock=0` | `amp` 값 | 빛이 안 들어옴: 축·거리·BPW34 방향, [WIRING.md](WIRING.md) 2.2 Rf 표 |
| `lock=1`인데 `crc`만 증가 | 잡음, 속도 | `rate 0`(500 bps)으로 낮춰 확인 후 올리기, 차광 |
| Nucleo가 계속 HELLO (READY를 못 받음) | Zybo 로그 `link: HELLO rate=... -> READY` | HELLO/READY는 UART로만 오간다 → PA9↔JE2, PA10↔JE1 교차, GND 확인 |
| 링크는 올라왔는데 `ok`가 안 늘고 Nucleo `tmo`·`retx` 증가 | Zybo `amp`, `lock` | 빛 경로 문제 → 위 첫 줄 |
| Nucleo `spi=0/16` 처럼 오류 증가 | SPI 배선 | D12 ↔ PB14, D13 ↔ PB13 확인. 오류면 내장 그림으로 대신 보낸다 |
| Nucleo `i2c_err` 증가 | 풀업 | 4.7 kΩ → 5 V 두 개, A4/A5 순서 |
| 속도가 제멋대로 바뀜 | 이전 펌웨어 + 가변저항 미연결 (PA4 부유) | 지금 펌웨어는 기본 2 kbps 고정. 가변저항은 `rate pot` 을 보냈을 때만 사용 |
| 그림이 줄 단위로 비어 있음 | ARQ 꺼짐 | `arq 1` |
| 뷰어에 아무것도 안 나옴 | 포트·속도 | Zybo USB-UART 포트(보통 두 개 중 번호가 큰 쪽), 921600 bps |

**자가 시험**: 배선 없이 Zybo만으로 PL 수신기를 확인할 수 있다. 뷰어에서 `selftest`(또는 BTN1)를 누르면 PL 안의 시험 신호 발생기가 16개 프레임을 루프백으로 보내 그림이 그려진다. `selftest 4 2`는 잡음 4, ISI 2를 섞는다.

## 7. PC 뷰어

```bash
pip install -r pc/requirements.txt
python pc/lifi_viewer.py --zybo COM5                           # Windows
python pc/lifi_viewer.py --zybo /dev/tty.usbserial-XXXX1 --nucleo /dev/tty.usbmodemYYYY
python pc/lifi_viewer.py --replay pc/logs/session_YYYYmmdd_HHMMSS.log   # 기록 다시 보기
```

| 화면 | 내용 |
|---|---|
| 왼쪽 위 | 받은 64×64 그림 (한 줄씩 채워짐), 그림 완성 시간 |
| 왼쪽 가운데 | **기준 그림**(보낸 그림: Nucleo 내장 / selftest / Uno 그림, 자동 선택) + **비교 그림**(빨강 = 틀린 픽셀, 회색 = 못 받은 줄), 프레임 0~15 상태 띠, 틀린 비트 수 |
| 왼쪽 아래 | 현재 통계 (rate, ok, crc, abort, thr, amp ...) |
| 오른쪽 맨 위 | **레이저 시험 버튼** (켜기, 끄기, 1/5/50/200 Hz, 원하는 Hz, 데이터 송신) 아래 **수광 값 실시간** (`M` 줄, 0.1초마다): 평균(파랑), 최소~최대 띠(보라 = 깜빡임), thr(주황). 세로축 자동이면 작은 변화도 크게 보임. `0점 잡기`: BPW34를 가리고 누르면 이후 변화량(+) 표시. 레이저를 비추면 평균이 오르고, 깜빡이면 보라 띠가 두꺼워짐 |
| 오른쪽 위 | 최근 2분 그래프: 처리량 B/s, FER ppm, Zybo CPU % |
| 오른쪽 아래 | 로그 (`L` 줄, Nucleo `N` 줄), 명령 입력창 + 버튼 (help, stat, selftest, cap, clear) |
| 거리 칸 | `기준 거리(cm)` 입력(보정 기록용 라벨), `추정 거리` 표시, `보정 다시 읽기` ([EXPERIMENTS.md](EXPERIMENTS.md) M7) |
| 저장 | `pc/logs/session_*.log`(모든 줄), `stats_*.csv`(1초 통계), `mon_*.csv`(수광 값 0.1초: lvl, min, max, swing, thr, amp, label_cm, swing_1s, est_cm = 실시간 추정 높이), `capture_*.txt`(`cap` 결과) |

## 8. Zybo 명령 (뷰어 입력창)

| 명령 | 뜻 | 기본 |
|---|---|---|
| `dec pl` / `dec ps` / `dec nn` | 복호기: PL 하드웨어 / PS 소프트웨어(TTC 인터럽트) / PL 퍼셉트론 | pl |
| `w N` | 슬라이딩 윈도우 크기 1~8 (Nucleo로 SET_W 전달) | 4 |
| `arq 0` / `arq 1` | 재전송 끄기/켜기 | 1 |
| `delay MS` | ACK 지연 주입 0~2000 ms (M2) | 0 |
| `rate N` / `rate pot` | 속도 코드 0~5 = 500/1000/2000/4000/5000/8000 bps 고정 / 가변저항 | 2 (2000 bps 고정) |
| `thr auto` / `thr V` | 적응 임계값 / 고정 임계값 V (0~4095) (M5) | auto |
| `k N` | 임계값 EMA 시정수 2^-N | 5 |
| `minamp N` | 최소 진폭 (이보다 작으면 lock 해제) | 8 |
| `invert 0|1` | 빛 극성 반전 | 0 |
| `selftest [noise] [isi]` | PL 루프백 자가 시험 | |
| `laser on` / `laser off` / `laser HZ` / `laser data` | Nucleo 레이저 시험: 계속 켬 / 끔 / HZ(1~253)로 깜빡임 / 평소 데이터 송신으로 복귀. 시험 중에는 프레임이 멈춰 link lost가 뜨는 게 정상 | data |
| `mon 0|1` | 수광 값 `M` 줄 (0.1초마다) 끄기/켜기 | 1 |
| `cap` | 1024 샘플 캡처 덤프 (SFD 트리거, 3초 안에 없으면 수동) | |
| `wt i v` / `bias v` | 퍼셉트론 가중치 (i = 0~31, v = −128~127) / 바이어스 | 정합 필터 |
| `stat` | PL 카운터 출력 | |
| `clear` | 통계 초기화 | |
| 보드 SW0 / SW1 | PS 복호기 / 퍼셉트론 복호기 (둘 다 내리면 PL) | |
| BTN0 / BTN1 | 통계 초기화 / 자가 시험 | |

## 9. 끄는 순서

Nucleo → Zybo(전원 스위치 OFF) → Uno 순서로 USB/전원을 뺀다. SD 카드는 전원을 끈 뒤 뺀다.
