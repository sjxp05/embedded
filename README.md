
- **프로젝트명:** 부스러기
- **팀명:** 헨젤과 그레텔
- **멤버:** 2024920017 김지연(하드웨어 및 문서 작성), 2024920063 황지인(소프트웨어)
- **개발 보드:** Raspberry Pi 5, Arduino Uno
- **주요 언어 및 환경:** Python, OpenCV, Arduino C++

## 1. 프로젝트 개요 및 주요 기능

라즈베리 파이 카메라로 주행 경로의 검은색 라인을 인식하고, PID 제어와 좌우 바퀴의 차동 구동을 통해 트랙을 따라 주행하는 라인트레이서이다. 횡단보도 패턴 감지, 라인 재탐색, 온도 기반 감속 기능을 추가하여 다양한 주행 상황에 대응 가능하다.

- **카메라 기반 라인 트레이싱:** Pi Camera 영상에서 검은색 라인을 검출하고, 라인의 위치에 따라 좌우 모터 속도를 조절한다.
- **3개 지점 라인 검출:** 화면의 먼 곳, 가운데, 가까운 곳에서 라인을 확인한다. 조향 계산 시 먼 곳과 가까운 곳은 가중치 1, 가운데는 가중치 2를 적용해 주행 방향을 결정한다.
- **PID 조향 제어:** 현재 오차(P), 누적 오차(I), 오차 변화량(D)을 반영해 조향값을 계산한다. 미세한 변화에 따른 불필요한 조향을 줄이기 위해 D 항에 필터를 적용한다.
- **횡단보도 감지 및 정지:** 여러 개의 평행한 줄무늬를 횡단보도 패턴으로 판단한다. 패턴이 연속 프레임에서 확인되면 3초간 정지한 뒤, 다시 출발한다.
- **라인 재탐색:** 라인을 잠시 놓치면 직전 조향값을 유지하고, 계속 찾지 못하면 제자리에서 회전하며 라인을 탐색한다. 한 바퀴 회전할 동안 라인을 찾지 못하면 정지한다.
- **온도 기반 자동 감속:** Arduino에 연결된 온습도 센서의 온도를 확인한다. 40도를 넘으면 모터 출력에 감속 배율을 적용하고, 38도 밑으로 온도가 내려가면 정상 상태로 복귀한다.
- **주행 모니터링 및 데이터 저장:** Flask 웹 화면에서 카메라 영상과 이진화 결과를 확인하고, 주행 시작/정지, 녹화, 주행 파라미터 조정을 할 수 있다. 녹화 데이터는 이미지와 조향·속도 라벨을 함께 저장한다.

## 2. 시스템 구성도

### 2.1 하드웨어 구성

<p align="center">
  <img src="images/top.jpg" width="30%">
  <img src="images/back.jpg" width="30%">
  <img src="images/front.jpg" width="30%">
</p>
<p align="center">
  <img src="images/left.jpg" width="30%">
  <img src="images/right.jpg" width="30%">
</p>

```mermaid
flowchart LR
    CAM[Pi Camera] -->|카메라 영상| PI[Raspberry Pi 5]
    PI <-->|USB 시리얼 통신| UNO[Arduino Uno]
    UNO -->|PWM 출력| DRIVER[L9110S 모터 드라이버]
    DRIVER --> LM[왼쪽 DC 모터]
    DRIVER --> RM[오른쪽 DC 모터]
    DHT[DHT11 온습도 센서] -->|온도·습도| UNO
    UNO -->|시리얼 출력| LCD[16x2 시리얼 LCD]
    BROWSER[PC / 스마트폰 브라우저] <-->|Wi-Fi / LAN| PI
    PIPOWER[라즈베리 파이 전원] -.-> PI
    MOTORPOWER[모터 구동용 배터리팩] -.-> UNO
```

| 구성 요소 | 역할 |
|---|---|
| Raspberry Pi Camera | 전방 주행 경로 촬영 |
| Raspberry Pi 5 | 영상 처리, 라인 및 횡단보도 인식, PID 조향 계산, 웹 서버 실행 |
| Arduino Uno | Raspberry Pi에서 받은 시리얼 명령 처리, 모터 PWM 출력, 온습도 센서 처리 및 온도 기반 감속 |
| L9110S 모터 드라이버 | 좌우 DC 모터 구동 |
| DHT11 | 센서가 설치된 위치의 온도와 습도 측정 |
| 16x2 시리얼 LCD | 온도, 습도, 모터 명령 속도 및 배터리 정보 표시(배터리 측정 설정을 켠 경우) |
| 전원부 | 라즈베리 파이와 모터 구동부에 전원 공급. 프로젝트 구성에 따라 전원을 분리해 사용 |

### 2.2 소프트웨어 구성 및 데이터 흐름

```mermaid
flowchart TD
    subgraph PI_SW[라즈베리 파이 - Python]
        A[Picamera2 영상 캡처] --> B[OpenCV 전처리\nROI 자르기 / 흑백 변환 / 블러 / 이진화]
        B --> C[3개 지점 라인 검출]
        C --> D[라인 오차 계산]
        C --> E[횡단보도 패턴 판별]
        D --> F[PID 조향값 계산]
        E --> G[정지 / 재출발 상태 판단]
        F --> H[좌우 바퀴 속도 계산]
        G --> H
        H --> I[USB 시리얼 명령 전송]
        WEB[Flask 웹 서버\n영상 스트리밍 / 출발·정지 / 파라미터 조정 / 녹화] <--> A
        WEB <--> H
    end
    subgraph ARDUINO_SW[Arduino Uno - C++]
        J[시리얼 명령 수신] --> K[모터 명령 처리]
        L[DHT11 온도 측정] --> M[온도 기준 및 감속 상태 확인]
        M --> N[온도 감속 배율 적용]
        K --> N
        N --> O[PWM 출력]
    end
    I --> J
    O --> P[L9110S 및 좌우 모터]
    M --> Q[LCD 상태 표시]
```

## 3. 하드웨어 연결

| Arduino Uno 핀 | 연결 대상 | 설명 |
|---|---|---|
| D2 | DHT11 DATA | 온습도 센서 데이터 |
| D9, D10 | L9110S 왼쪽 채널 A-IA, A-IB | 왼쪽 모터 제어 |
| D3, D11 | L9110S 오른쪽 채널 B-IA, B-IB | 오른쪽 모터 제어 |
| D1 (TX) | 시리얼 LCD RX | LCD 데이터 전송. LCD TX는 연결하지 않음 |
| USB | Raspberry Pi 5 | 모터 명령 수신을 위한 시리얼 통신, 9600 baud |
| A0 (선택) | 배터리 전압 분압 회로 | 배터리 측정 기능을 활성화할 경우에만 연결 |

### 배터리 전압 측정

배터리 고장 문제로 인해 측정 기능은 기본 설정에서 꺼져 있다.

## 4. 빌드 및 실행 방법

### 4.1 저장소 및 파일 구성

프로젝트 저장소

- https://github.com/sjxp05/embedded.git


```text
embedded/
├── README.md
├── pi/
│   └── cv_lab.py
│   └── check_cv.py
├── arduino/
│   └── motor_serial/
│       └── motor_serial.ino
└── doc/
│   └── 2_헨젤과그레텔.ppts
│   └── 헨젤과그레텔-설계초안서.pdf
│   └── 헨젤과그레텔-최종보고서.pdf
```

### 4.2 Raspberry Pi 원격 접속 및 실행 환경 설정

1. Raspberry Pi 5의 전원을 켜고 PC와 Raspberry Pi를 동일한 네트워크에 연결한다.
2. PC에서 TigerVNC Viewer를 실행한다.
3. Raspberry Pi의 IP 주소를 입력하고 접속한다.
4. Raspberry Pi의 사용자 이름과 비밀번호를 입력하여 원격 데스크톱에 접속한다.
5. 접속이 완료되면 Raspberry Pi의 데스크톱 화면에서 터미널(Terminal)을 실행한다.
6. 프로그램 실행에 필요한 패키지를 설치한다.
```bash
sudo apt update
sudo apt install -y python3-venv python3-picamera2 python3-opencv python3-numpy python3-flask python3-serial
```
7. Python 가상 환경을 생성하고 활성화한다.
```bash
cd ~/embedded/src/pi
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
```

### 4.3 Arduino 코드 업로드

1. Arduino Uno를 Raspberry Pi의 USB 포트에 연결한다.
2. Raspberry Pi 데스크톱에서 Arduino IDE를 실행한다.
3. src/arduino/motor_serial/motor_serial.ino 파일을 연다.
4. 보드를 Arduino Uno로 선택하고 연결된 포트를 지정한다.
5. 코드 컴파일 후 Arduino 보드에 업로드한다.

### 4.4 프로그램 실행

```bash
python3 cv_lab.py
```

프로그램이 정상적으로 실행되면 터미널에 웹 화면 접속 주소가 출력된다.
해당 주소에 접속한다.

### 4.5 웹 화면 조작

| 조작 | 기능 |
|---|---|
| 출발 / 정지 버튼 또는 `Space` 키 | 자동 주행 시작 및 정지 |
| 녹화 / 녹화 중지 버튼 또는 `R` 키 | 주행 이미지 및 라벨 저장 시작·중지 |
| `thresh` | 검은색 라인을 추출하는 이진화 임계값 조정 |
| `roi_top` | 영상 위쪽에서 제외할 영역 비율 조정 |
| `look` | 라인을 확인할 기준 위치 조정 |
| `kp`, `ki`, `kd` | PID 제어 계수 조정 |
| `speed` | 기본 주행 속도 조정 |

## 5. 주행 데이터 저장

웹 화면에서 녹화를 켜면 주행 중 라인이 정상적으로 검출된 프레임을 초당 최대 10장 간격으로 저장한다. 데이터 폴더는 실행 시각을 기준으로 자동 생성된다.

```text
data/
└── YYYYMMDD_HHMMSS_lab/
    ├── images/
    │   ├── 000001.jpg
    │   ├── 000002.jpg
    │   └── ...
    └── labels.csv
```

`labels.csv`에는 다음 항목이 저장된다.

| 필드 | 의미 |
|---|---|
| `image` | 이미지 파일 상대 경로 |
| `steering` | 해당 프레임의 조향값 |
| `throttle` | 해당 프레임에 사용한 기본 속도값 |
| `time` | 저장 시각(Unix timestamp) |

## 6. 주요 설정값

주행 환경과 하드웨어 특성에 따라 `cv_lab.py`, `motor_serial.ino`의 설정을 조정할 수 있다.

| 파일 | 설정 | 기본값 | 설명 |
|---|---|---:|---|
| `cv_lab.py` | `SIZE` | `(320, 240)` | 카메라 처리 해상도 |
| `cv_lab.py` | `thresh` | `80` | 이진화 임계값 |
| `cv_lab.py` | `roi_top` | `0.1` | 영상 위쪽 제외 비율 |
| `cv_lab.py` | `kp`, `ki`, `kd` | `1.0`, `0.1`, `0.5` | PID 계수 |
| `cv_lab.py` | `speed` | `0.4` | 기본 주행 속도 설정값 |
| `cv_lab.py` | `CROSSWALK_STOP_SEC` | `3.0`초 | 횡단보도 감지 시 정지 시간 |
| `cv_lab.py` | `CROSSWALK_FRAMES` | `3` | 연속 감지해야 하는 프레임 수 |
| `cv_lab.py` | `SEARCH_360_SEC` | `4.0`초 | 라인 재탐색 회전 한 바퀴의 기준 시간 |
| `motor_serial.ino` | `TEMP_LIMIT_C` | `40.0`℃ | 감속을 시작하는 온도 기준 |
| `motor_serial.ino` | `TEMP_HYST_C` | `2.0`℃ | 감속 해제 시 적용하는 히스테리시스 |
| `motor_serial.ino` | `HOT_SPEED_SCALE` | `0.4` | 과열 상태에서 모터 명령에 곱하는 배율 |
| `motor_serial.ino` | `MIN_PWM` | `125` | 모터가 회전하기 위한 최소 PWM 보정값 |
| `motor_serial.ino` | `RIGHT_BOOST` | `10` | 직진 시 오른쪽 모터 보정값 |

## 7. 시연 영상
http://youtube.com/shorts/BWLv21PcXYU?feature=share