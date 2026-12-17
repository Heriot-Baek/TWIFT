# 웨어러블 장치와 펌웨어

## 실제 패널에서 쓰는 연결

| 패널 | 서보 | Uno FSR | TSF-85 | MuJoCo | 출력 목표 상한 |
| --- | --- | --- | --- | --- | --- |
| Thumb · Motor 2 | CH1 | A1 | Finger 0 | 왼쪽 패드 | 129 ADC ≈ 4.74 N |
| Forefinger · Motor 1 | CH0 | A0 | Finger 1 | 오른쪽 패드 | 374 ADC ≈ 13.75 N |

Uno R3의 A4/SDA, A5/SCL, 5V, GND는 PCA9685의 SDA, SCL, VCC, GND에 연결합니다. 이 장치에서 서보 V+는 별도 5 V 전원이고 GND만 공통입니다. 두 FSR은 각 신호 핀과 GND 사이에 연결하며 내부 풀업을 사용합니다. 펌웨어는 각 핀에서 첫 ADC 변환을 버리고 두 번째 변환을 `1023 - analogRead(pin)`으로 반전합니다. 로그의 ADC 열은 이 방향을 사용합니다.

12월 15일 `logs/pressure-*.csv`의 열 이름은 현재 손가락 이름과 반대입니다. 당시 장착 시험의 A1 최대 129와 A0 최대 374를 현재 채널 순서에 맞춰 목표 상한으로 사용합니다. 이 수치는 과거 시험에서 관찰한 ADC에 기반한 소프트웨어 설정입니다. 센서가 측정할 수 있는 물리적 최대 하중이나 인체 허용 하중을 의미하지 않습니다.

## 실행과 복구

```bash
cd ~/Keystone
python3 -u firmware/servo_panel.py
```

- [로컬 패널](http://127.0.0.1:8765/)에서 입력 선택 → 무부하 **Calibrate** → **Start Control** → **Stop Control** 순서로 사용합니다. 보정 중에는 서보가 움직입니다. 수동 버튼에는 다음 동작과 PWM 목표가 표시됩니다. 205는 풀림, 410은 감김입니다. 수동 명령은 약 0.6초 후 출력을 끕니다.
- `servo_check.sh --panel`은 빌드 후 업로드 전에 플래시를 `backups/uno-servo-panel-*/`에 저장하고 32,768바이트를 검증합니다. 프로그램은 115200 baud로 통신합니다. 정상 정지 시 PWM 205 명령, 약 0.6초 후 출력 해제, Uno 확인 응답 순서로 처리합니다. 이 응답은 전기적 명령의 확인입니다. 축 각도의 독립 측정은 없습니다.
- **Exit** 또는 터미널 Ctrl+C로 종료합니다. 복원 완료 전에 USB를 뽑지 않습니다. 장애로 복원에 실패했다면 기존 패널을 닫고 서보 전원을 분리한 뒤 해당 세션에서 출력한 백업 경로를 지정해 `./firmware/servo_check.sh --restore-panel firmware/backups/uno-servo-panel-XXXXXXXX`을 실행합니다. 다른 세션의 백업과 혼동하지 않도록 합니다.
- 제어 중 입력 또는 웨어러블 데이터가 450 ms 이상 끊기면 호스트가 추종을 정지합니다. Uno의 목표 명령 타임아웃은 750 ms입니다. 센서 단선 의심, 드라이버 오류도 추종을 중단합니다. 이 경우 기록 상태와 실제 와이어 풀림을 별도로 확인합니다.

## 처리 흐름

- [펌웨어](uno_servo_check/uno_servo_check.ino)가 PCA9685 주소 0x40을 사용합니다. 제어 중 20 ms마다 두 센서를 먼저 읽고 각자 필요한 채널만 갱신합니다. 제어 대기 중에는 80 ms마다 측정합니다.
- 보정은 풀림 위치에서 10회 평균을 내고, 60 ms마다 2 PWM씩 접근하며 기준보다 8 ADC 이상 높은 표본을 연속 두 번 확인합니다. [제어기](uno_servo_check/force_follow.h)는 접촉 위치, 상승 속도와 최근 PWM 변화에 따라 손가락별로 접근량과 감쇠를 조절합니다. 재접촉 때 추정값을 갱신합니다.
- [TSF 수신기](tsf_stream.py)는 정적 센서 배열만 사용합니다. `Calibrate` 중 1.2초간 각 패드의 28개 감지점별 평균을 구합니다. 평균 초과분의 합에서 무부하 합계 최댓값의 1.5배를 빼고 0 아래는 잘라냅니다. 코드의 입력 환산 계수는 0.011 N/count입니다. 프로젝트의 기존 참고 자료는 [Robotiq TSF 가이드 v2.2 표 5](https://blog.robotiq.com/hubfs/support-files/Tactile%20Sensors%20TSF_User%20Guide_V2.2.pdf#page=12)입니다.
- [패널](servo_panel.py)은 최근 입력을 목표로 변환하고 값이 같으면 재계산을 생략합니다. 같은 목표는 100 ms 주기의 연결 유지 명령으로 보냅니다. [기록기](trial_log.py)는 Uno가 되돌려 준 목표·ADC·PWM·시간·접촉 위치를 한 프레임으로 받아 별도 스레드에서 씁니다. 저장 위치와 단위는 [실험 안내](../experiments/README.md)를 참고합니다.

## 환경 재현과 검증

현재 PC의 `.toolchain/`에 Arduino CLI 1.6.0, arduino:avr 1.8.8, avrdude 8.0.0-arduino1, Robotiq SDK와 pyserial이 있습니다. 새 PC에 옮길 때는 숨김 폴더와 `config/leader.json`을 포함해야 합니다. Uno와 GELLO는 장치 고유 ID를 사용하므로 보드가 바뀌면 `servo_check.sh`, `servo_panel.py`, `run.sh`, 리더 설정을 확인합니다. 다른 TSF 허브는 `--tsf-port /dev/serial/by-id/...`로 지정합니다.

도구가 없는 새 환경에서는 Arduino CLI 실행 파일을 `.toolchain/bin/arduino-cli`에 준비한 뒤 아래와 같이 설치합니다. 이미 준비된 실험 PC에서는 생략합니다.

```bash
cd ~/Keystone
export ARDUINO_DIRECTORIES_DATA="$PWD/.toolchain/data"
export ARDUINO_DIRECTORIES_DOWNLOADS="$PWD/.toolchain/downloads"
export ARDUINO_DIRECTORIES_USER="$PWD/.toolchain/user"
.toolchain/bin/arduino-cli core update-index
.toolchain/bin/arduino-cli core install arduino:avr@1.8.8
git clone https://github.com/robotiq/robotiq-sdk.git .toolchain/robotiq-sdk
git -C .toolchain/robotiq-sdk checkout 35e9356acea2f06330026bc7a1c5bffee3f7609c
python3 -m pip install --target .toolchain/tsf-python pyserial==3.5
```

다음 검증은 USB 장치를 열지 않습니다. C++ 비교용 `tests/legacy.h`는 기준 제어기 시험에만 사용합니다.

```bash
cd ~/Keystone
./firmware/build.sh uno-servo
python3 -B -m unittest discover -s firmware/tests
python3 -B experiments/benchmark.py
```
