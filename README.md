# Keystone · 두 손가락 힘 피드백 실험

GELLO로 가상 UR5e와 2F-85를 조작하고 엄지와 검지에 힘을 전달합니다. 입력은 실물 TSF-85 또는 MuJoCo 그리퍼의 두 패드 중에서 선택합니다. 로봇 시뮬레이터는 네트워크가 차단된 Docker에서 실행되며 실물 UR로 명령을 보내지 않습니다.

![GELLO, MuJoCo, TSF-85와 두 손가락 웨어러블의 연결 구조](experiments/figures/system_overview.png)

## 현재 실험 기록

2026년 12월 17일에 기록한 [원본 데이터](experiments/raw/)는 TSF-85 3회와 MuJoCo 3회입니다. 각 모드에서 한 회씩 센서 ADC 값이 허용 범위를 벗어나 추종 통계에서 제외했습니다. [기록별 판정](experiments/results/attempts.csv)과 [센서 진단](experiments/diagnostics/session_qc.png)에 제외된 기록도 남겼습니다. 기본 분석은 저장된 기록 전체를 대상으로 합니다. 본 실험 20회는 [실험 지침](experiments/README.md)에 따라 시작과 끝의 ID를 지정해 따로 분석합니다.

## 실험 시작

아래 명령으로 패널을 시작한 후 [Wearable Control](http://127.0.0.1:8765/)을 엽니다. 패널이 이미 실행 중이면 같은 명령으로 기존 패널 주소와 현재 모드를 확인할 수 있습니다. 이때 진행 중인 실험과 장치 연결은 그대로 유지됩니다. USB를 다시 연결했다면 제어가 정지된 상태에서 **Reconnect**를 누르고 센서 수신을 확인한 뒤 **Calibrate**를 진행합니다.

```bash
cd ~/Keystone
python3 -u firmware/servo_panel.py
```

1. Uno 펌웨어 백업과 업로드가 끝나고 패널에 두 센서의 값이 표시될 때까지 기다립니다. MuJoCo 전체 화면과 손목 카메라가 함께 열립니다.
2. **TSF-85** 또는 **MuJoCo**를 선택하고 **Feedback divisor**를 **3**으로 맞춥니다. 브라우저에 저장된 값이 없으면 초기값은 1입니다.
3. 마네킹에 고정한 상태에서 입력을 떼고 **Calibrate**를 누릅니다. 두 모터가 순서대로 움직입니다. 두 채널의 접촉 위치가 모두 기록된 것을 확인합니다.
4. MuJoCo 모드에서는 **Start Control**이 물체와 가상 팔을 초기 자세로 복원하고 새 장면을 확인한 뒤 제어와 기록을 시작합니다. 그다음 현재 GELLO 자세를 따라갑니다. TSF-85 모드에서는 장면을 초기화하지 않습니다. 한 회는 **Stop Control**로 끝냅니다. 두 모터에 PWM 205를 명령하고 응답을 확인한 뒤 한 회가 저장됩니다. 제어 중 패널을 닫거나 초기화하면 중단으로 기록합니다.
5. **Exit**로 종료하고 터미널에서 Uno 원래 프로그램 복원 완료를 확인합니다. 다음 명령으로 실험 CSV와 그래프를 생성합니다.

```bash
cd ~/Keystone
python3 -B experiments/analyze.py
```

[실험 순서와 분석 기준](experiments/README.md) · [논문 초안](experiments/paper.md) · [실험별 판정](experiments/results/attempts.csv) · [조건별 통계](experiments/results/summary.csv) · [논문 그림](experiments/figures/) · [Uno·센서·복원 안내](firmware/README.md)

기본 입력은 TSF-85입니다. 이때 GELLO는 계속 가상 로봇을 움직이며 웨어러블은 TSF-85만 읽습니다. MuJoCo 모드를 선택하면 실물 TSF-85 연결을 닫고 시뮬레이션에서 힘을 받습니다. 입력 전환 전에 제어를 정지하고 전환 후 다시 보정합니다. USB 재연결은 **Reconnect**를 이용합니다.

## 종료와 재시작

브라우저 탭을 닫아도 파이썬 서버가 계속 실행될 수 있습니다. 패널에서는 **Stop Control** 후 **Exit**를 누릅니다. 다른 터미널에서는 아래 명령으로 종료합니다.

```bash
cd ~/Keystone
python3 firmware/servo_panel.py --stop
```

제어 중이면 먼저 **Stop Control**을 요청해 두 모터의 PWM 205 복귀 응답을 확인합니다. 이어서 **Exit**를 요청하고 서버 포트가 해제될 때까지 기다립니다. 종료가 끝날 때까지 Uno USB를 연결해 둡니다. 보정이나 재연결이 진행 중이면 작업이 끝난 뒤 다시 시도합니다.

종료에 성공한 뒤 곧바로 새 패널을 시작하려면 다음 명령을 사용합니다. 시작 시 기본 모드는 TSF-85입니다.

```bash
cd ~/Keystone
python3 firmware/servo_panel.py --stop && python3 -u firmware/servo_panel.py
```

## 조작

| 창 | 조작 | 기능 |
| --- | --- | --- |
| 브라우저 | Space | 웨어러블 제어와 기록 시작·정지 |
| MuJoCo | Space | GELLO 자세 추종 일시 정지·재개 |
| MuJoCo | R | 현재 팔 자세에서 수동 초기화. 기록 도중에는 사용하지 않음 |
| MuJoCo | J | GELLO와 UR5e 각도, TCP에서 물체까지의 거리 출력 |
| MuJoCo | 마우스 | 왼쪽 화면에서 왼쪽 드래그 회전, 오른쪽 드래그 이동, 휠 확대 |
| MuJoCo | Esc | 시뮬레이터 창 닫기 |

종이컵은 부서뜨리거나 떨어뜨리지 않고 8 cm 이상 들어 0.5초 유지합니다. 추가 과제인 젠가에서는 12층 타워의 돌출된 초록색 블록을 잡고 길이 방향으로 빼서 0.5초 유지합니다. 젠가 목표의 초기 위치는 배치할 때 사용한 TCP에서 월드 X +15 cm, Z −15 cm입니다.

## 설치와 재현

이 PC에서는 이미 빌드했습니다. Linux의 로컬 X11, xauth, Docker, Python 3.10 이상을 사용합니다. 다른 PC의 경우 [펌웨어 도구와 장치 경로](firmware/README.md)도 준비합니다. 아래 빌드는 최초 실행 또는 시뮬레이터 코드를 바꾼 뒤 필요합니다. Dockerfile은 기반 이미지의 digest를 고정합니다.

```bash
cd ~/Keystone
docker pull baewooyeol/gello:latest
./run.sh build
```

| 용도 | 명령 |
| --- | --- |
| 제어 패널과 종이컵 | `python3 -u firmware/servo_panel.py` |
| 제어 패널과 젠가 | `KEYSTONE_MUJOCO_TASK=jenga python3 -u firmware/servo_panel.py` |
| 패널 없이 GELLO와 종이컵 | `./run.sh --task cups` |
| 패널 없이 GELLO와 젠가 | `./run.sh` |
| USB 없이 장면 점검 | `./run.sh --task cups --demo --headless --steps 100` |
| USB 없이 예비 시험과 장면 이미지 재생성 | `./experiments/reproduce.sh` |

패널과 단독 시뮬레이터는 같은 컨테이너 이름과 GELLO 장치를 사용하므로 한 번에 하나씩 실행합니다. 선택한 손목 보정은 GELLO 채널 6을 wrist_2, 채널 5를 부호 반전하여 wrist_3으로 보냅니다. 베이스 −45°, wrist_1 −90° 오프셋을 사용합니다.

GitHub에서 새로 복제한 경우 `.toolchain/`과 로컬 보정 원본인 `config/leader.json`은 포함되지 않습니다. [펌웨어 도구](firmware/README.md)를 별도로 준비하세요. 실험 당시와 동일한 GELLO를 사용한다면 [보정 예시](config/leader.example.json)의 USB 경로를 확인하고 `cp -n config/leader.example.json config/leader.json`으로 기존 파일을 덮어쓰지 않고 보정값을 복원할 수 있습니다. 다른 GELLO를 사용할 때는 해당 장치의 보정값을 사용합니다.

[이전 기구 설계 인수인계](docs/KEYSTONE_HANDOFF.md)는 초기 기록입니다. 여기에서 쓰는 보드는 Uno R3입니다. UR5e와 2F-85 모델은 [MuJoCo Menagerie 526cc49](https://github.com/google-deepmind/mujoco_menagerie/tree/526cc497b73413ecd990200b926be9357c6e6b26)에서 가져왔습니다. [UR5e 라이선스](models/ur5e/LICENSE) · [2F-85 라이선스](models/2f85/LICENSE)
