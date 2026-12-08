# Arduino 16×16 ADC 스캔 수집과 CNN 학습

기존 Arduino Uno 스케치의 USB 시리얼 출력을 PC에 저장하고, PyTorch에서 CNN을 학습해 FP32와 INT8 ONNX로 내보낸다. 예제는 물체 유무 또는 종류를 라벨로 붙이는 분류다. 좌표별 깊이나 미검출 픽셀을 복원하려면 좌표가 정렬된 정답 맵과 별도의 학습 목표가 필요하다.

수조의 실제 크기는 20 cm × 20 cm이고 측정 격자는 16×16이다. 바닥에서 광원까지 11 cm로 맞춘 뒤, 수집 전에 펌웨어의 `f 0`~`f 3`으로 두 서보의 모서리 펄스를 기록하고 `f 4`로 저장한다. 보정 후 새 데이터를 모을 때는 `--output scan_dataset_tank20`처럼 별도 폴더를 지정하고, 학습의 `--data`에도 같은 폴더를 지정한다. 이전 배치 데이터도 배열 크기가 같으므로 장착 위치나 스캔 범위가 바뀐 데이터는 폴더로 구분해 둘 수 있다.

## 스캔 데이터 저장

이 폴더에서 Python 3.10 이상으로 실행한다. 수집에는 NumPy와 pySerial이 필요하다.

```bash
python3 -m pip install numpy pyserial
python3 -m serial.tools.list_ports -v
```

Uno에 기존 스케치를 올리고, Arduino IDE 시리얼 모니터나 기존 Python GUI에서 시리얼 연결을 닫는다. 예제의 포트 번호는 목록에 표시된 Uno 포트로 바꾼다. Windows에서는 `COM4` 같은 형식이다.

```bash
python3 capture_scans.py --port /dev/cu.usbmodem111301 --label empty --group setup_01 --count 5
python3 capture_scans.py --port /dev/cu.usbmodem111301 --label car   --group setup_01 --count 5
```

각 명령은 115200 baud로 연결하고 `s`를 보내 스캔을 시작한다. `--count` 횟수만큼 같은 라벨과 그룹으로 반복한다. 기본 저장 폴더는 `scan_dataset/`이다. 256개 좌표가 각각 한 번씩 들어오고 Arduino가 완료 신호를 보낸 스캔만 파일로 저장한다. 중단·좌표 누락·중복 프레임은 제외한다. Ctrl+C로 중단하면 보드에 `x`를 보내고 저장된 파일은 남긴다.

이미 저장한 전체 시리얼 로그도 읽을 수 있다. 스캔 시작·좌표·완료 줄이 포함되어야 한다.

```bash
python3 capture_scans.py --replay scan.log --label car --group setup_02
```

| NPZ 필드 | 형식 | 의미 |
| --- | --- | --- |
| `adc` | `uint16[16,16]` | 센서 ADC 원시값 0~1023. 인덱스는 `[Y,X]` |
| `measure_us` | `uint32[16,16]` | 각 셀의 측정 소요 시간. 모델 입력에서는 제외 |
| `label` | 문자열 | 사람이 지정한 정답 클래스 |
| `group` | 문자열 | 같은 배치 조건이나 반복 측정을 함께 묶는 ID |

`setup_01`에서 같은 환경으로 여러 번 측정한 데이터에는 같은 그룹을 사용한다. 물체 위치나 배치를 새로 잡고 다음 세션을 측정할 때 그룹을 `setup_02`, `setup_03` 등으로 바꾼다. 학습·검증·테스트에 각 라벨이 나타나려면 라벨당 독립 그룹이 최소 3개 필요하다. 같은 맵을 여러 번 복제해 그룹 이름만 바꾸면 실제 테스트 성능을 추정하기 어렵다.

## PyTorch 학습과 ONNX 내보내기

```bash
python3 -m pip install "torch>=2.6" onnx onnxruntime
python3 train_cnn.py --data scan_dataset --out model_out --epochs 40
```

CNN은 합성곱 2개와 출력층으로 구성된다. ADC 맵을 `float32(ADC) / 1023.0`으로 정규화하고 입력 모양을 NCHW `[1,1,16,16]`으로 맞춘다. 학습은 그룹을 분리해서 진행하고, 검증 손실이 가장 낮은 모델을 선택한다. INT8 캘리브레이션은 학습 그룹만 사용한다.

| 출력 | 용도 |
| --- | --- |
| `model_fp32.pt` | PyTorch 가중치 |
| `model_fp32.onnx` | FP32 추론 모델 |
| `model_int8.onnx` | 정적 INT8 QDQ 모델. 활성값과 가중치는 INT8, ONNX 외부 입출력은 float32 |
| `metadata.json` | 클래스 순서, 전처리, 그룹 분할, 같은 테스트 그룹의 두 ONNX 모델 정확도와 혼동행렬 |

## STM32로 옮길 때

Arduino→STM32 SPI 데이터는 ADC 원시값 `uint16`을 유지한다. 모델이 INT8이어도 ADC 값 0~1023을 SPI에서 1바이트로 잘라 보내면 입력이 달라진다. 스캔 완료 후 기존 맵을 행 순서로 보내면 256셀 × 2바이트 = 512바이트다. SPI 송수신을 구현할 때는 바이트 순서를 little-endian으로 맞추고, 프레임 식별자·버전·스캔 번호·길이·CRC를 정해 누락이나 손상 프레임을 걸러낸다. Uno SRAM을 아끼려면 기존 맵에서 직접 송신한다. 이번 코드는 USB 데이터 수집과 PC 학습을 구현한다. SPI 송수신 코드는 Arduino와 STM32의 역할 및 핀 연결을 정할 때 추가한다.

STM32용 C 코드 생성 전 [ST Edge AI Core의 QDQ 지원과 옵션](https://dev.st.com/edge-ai-docs/st-edge-ai-core/4.1.0/en/docs/user-manual/core-quantization.html)을 확인하고, 실제 대상 MCU 설정으로 모델의 연산 지원과 Flash/RAM을 분석한다. 생성된 입력 버퍼가 float32이면 PC와 같은 정규화를 적용한다. INT8 입력이면 정규화한 값에 생성 도구가 제공하는 입력 scale과 zero point를 적용하고 모델이 요구하는 배치를 따른다. 현재 Nucleo F103RB에서 생성 또는 추론이 가능한지는 별도로 확인해야 한다.
