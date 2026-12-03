# EATED 실행 방법

## Jetson 기본 실행 · 음성 요청부터 대기 복귀까지

운영자가 로봇을 등록된 대기 위치에 원래 방향으로 놓고 경로를 확인한다. 콜라·바세린·휴지는 세우고 에어팟은 눕혀 A(마커 23) 또는 B(마커 24) 상자 위에 놓는다. 바세린은 앞면이 로봇을 향하게 놓는다. 실행기는 이 대기 좌표로 AMCL을 초기화한다. 출발 때에는 바퀴 정지와 현재 위치 피드백 수신을 확인한다.

**Jetson SSH 터미널**

```bash
cd ~/2026project
ROS_DOMAIN_ID=37 ./eateded
```

**노트북 로컬 터미널**

```bash
cd ~/2026project
source ./voice_env.sh
ROS_DOMAIN_ID=37 ros2 launch voice_command_pkg voice_command.launch.py
```

기존 `--a-delivery-roundtrip` 옵션도 같은 왕복 동작을 선택한다. Nav2 없이 기존 수동 주행과 파지를 쓸 때는 `./eateded --local-pick`을 사용한다.

Jetson에 `전체 실행 완료`, 노트북에 `[LISTENING]`이 뜨면 “바세린 가져다줘” 또는 “콜라 가져다줘”라고 말한다. 확인 위치에서 요청한 물체와 같은 영상에 있는 상자 마커를 연결해 목적지를 정한다. 판별이 불분명하면 그 자리에서 다시 관찰한다. 예를 들어 A에 콜라, B에 바세린을 놓고 바세린을 요청하면 `Observed vaseline at marker 24`가 기록되고 Nav2가 B의 등록 좌표와 마커 기준으로 접근한다. 이 구간의 직선 목표 속도는 14 cm/s이며 주차점에 가까워지면 감속한다. 주차한 뒤에는 인식 자세에서 요청한 물체를 다시 검출하고 물체별 프로필로 집는다.

B의 마지막 주차 목표가 비용 253으로 막히면, 접힌 팔을 포함한 차체가 회전하고 직진할 공간을 전역·지역 비용지도에서 확인한다. 원래 목표까지 통과할 수 있으면 그대로 진입한다. 끝부분이 장애물과 겹치면 주차 방향을 유지하면서 최대 4 cm 이내에서 가장 가까운 정차점을 선택한다. 이 경로를 선택하면 `control.log`에 `B footprint entry: cost=253`과 조정 거리가 남는다. 주차 후 인식 자세에서 물체를 다시 찾는다.

가상벽은 전역 경로를 계획할 때 사용한다. 경로를 추종할 때는 현재 차체 위치에서 라이다 비용지도를 검사하며 전방으로 차체를 투영하는 시간은 0초다. 파지 후에는 후방 공간을 확인하고 12 cm 후진한다. 전달 위치에서 손바닥을 2초간 보여 주거나 F710 B를 누르면 물체를 놓고 대기로 복귀한다. 대기 좌표까지의 지도상 거리가 10 cm 이내이고 바퀴가 멈추면 도착 방향에 관계없이 `IDLE`이 된다. 같은 세션에서는 이 방향 그대로 다음 명령을 받을 수 있다. F710 Y와 음성 “멈춰”는 왕복 중에도 동작한다.

Y로 멈춘 세션에 코드 변경을 적용하려면 Jetson 실행 터미널에서 `Ctrl+C`로 종료를 마친 뒤 대기 위치에서 위 명령으로 새로 시작한다.

### 확인 위치에서 A 파지와 후진까지 시험

로봇을 등록된 확인 위치에 같은 방향으로 놓고 콜라를 A 상자에 둔다. Jetson의 첫 터미널에서 실행한다.

```bash
cd ~/2026project
./eateded --a-backup-trial --assume-observation
```

`전체 실행 완료`가 뜨면 Jetson의 두 번째 터미널에서 한 번 호출한다.

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=37 ros2 service call /navigation/start_a_backup_trial std_srvs/srv/Trigger '{}'
```

로봇은 콜라와 A 표식을 확인하고 등록된 A 정면으로 접근한다. 정면에서 마커와 지도상 주차점을 비교하고 회전·직진에 필요한 공간이 있는 경로를 고른다. 직진 경로가 막히면 현재 자리에서 Nav2가 A 주차점까지 다시 계획한다. 주차한 뒤 인식 자세에서 콜라를 다시 찾아 집고, CARGO 자세로 12cm 후진하면 시험이 끝난다. 실행 폴더의 `control.log`에서 `A entry:`와 `Replanning to registered A`로 선택된 방식을 확인할 수 있다.

### 현장 파지 시연 · 바퀴 잠금

로봇 정면에 파지에 성공했던 높이 8 cm 상자를 두고 시연 물체를 올린다.
F710을 연결하고 스틱을 놓는다. 시작할 때 팔이 HOME으로 움직인다.

**Jetson SSH 터미널**

```bash
cd ~/2026project
ROS_DOMAIN_ID=37 ./eateded --stationary-pick
```

**노트북 로컬 터미널** (Jetson과 같은 네트워크)

```bash
cd ~/2026project
source ./voice_env.sh
ROS_DOMAIN_ID=37 ros2 launch voice_command_pkg voice_command.launch.py
```

1. Jetson의 `전체 실행 완료`와 노트북의 `[LISTENING]`을 확인하고 “콜라 가져다줘”라고 말한다.
2. 팔이 물체를 인식하고 집어 운반 자세에서 기다린다. 이때 표시되는 `DRIVE_TO_PLACE`는 이 모드에서는 제자리 전달 대기다.
3. 한 손으로 물체 아래를 받치고 다른 손의 손바닥을 팔 카메라에 2초간 보여준다. 집게가 현재 높이에서 열리고 팔이 HOME으로 돌아간다.
4. `IDLE`이 되면 다음 물체를 놓고 반복한다. 비상정지는 F710 Y 또는 음성 “멈춰”, 종료는 각 터미널에서 `Ctrl+C`다.

### 발표 원테이크 촬영 · F710 수동 주행

콜라는 촬영할 상자 위에 두고 로봇은 대기 위치에 놓는다. **Jetson SSH 터미널**에서 실행한다.

```bash
cd ~/2026project
ROS_DOMAIN_ID=37 ./eateded --manual-demo
```

**노트북 로컬 터미널**에서 같은 Wi-Fi에 연결된 상태로 실행한다.

```bash
cd ~/2026project
source ./voice_env.sh
ROS_DOMAIN_ID=37 ros2 launch voice_command_pkg voice_command.launch.py
```

1. Jetson에 `전체 실행 완료`, 노트북에 `[LISTENING]`이 뜨면 촬영을 시작한다.
2. “콜라 가져다줘”라고 말한다. Jetson에 `MANUAL_TO_PICKUP`이 뜨면 F710 왼쪽 스틱으로 확인 위치까지 이동한다.
3. 스틱을 놓고 1초 기다린 뒤 **LB**(왼쪽 위 범퍼)를 한 번 누른다. 팔은 HOME에서 상자를 본다. Jetson 터미널에 실제 결과인 `콜라 확인: 상자 A/B` 또는 `상자 미확인`이 표시된다. `MANUAL_TO_PICKUP`이 다시 뜨면 주행할 수 있다. 미확인이면 위치를 조정해 LB로 다시 볼 수 있다. 운영자가 직접 상자를 선택할 때는 LB를 생략한다.
4. 콜라가 있는 상자 앞, 이전 파지에 성공했던 거리와 방향으로 주차한다. 스틱을 놓고 1초 기다린 뒤 **A**를 한 번 누른다. 팔이 인식 자세로 이동해 YOLO·깊이로 콜라를 다시 찾고 집어 올린다.
5. `DRIVE_TO_PLACE`가 뜨면 스틱을 중립에서 시작해 전달 위치로 이동한다. 받는 사람이 준비된 뒤 스틱을 놓고 1초 기다려 **손바닥을 2초** 보여주거나 **B**를 한 번 누른다.
6. 집게가 열리고 팔이 HOME으로 돌아온 뒤 `IDLE`이 뜨면 수동으로 대기 위치에 돌아온다. 촬영 종료 후 두 터미널에서 각각 `Ctrl+C`를 누른다.

주행은 모든 구간에서 F710으로 조작한다. A·B·LB는 해당 단계에서 정차한 뒤 사용한다. Y 또는 음성 `stop`은 비상정지다. 영상 설명에는 “주행은 F710 수동, 음성 명령·물체 인식·파지·전달은 실기능”으로 표시한다.

### 대기 위치에서 픽업까지 자율주행

등록된 대기 자리에 로봇을 등록 방향으로 세운 뒤 `./eateded --auto-pickup`을
실행한다. 정지 라이다로 대기 위치를 확인해 AMCL을 초기화한다. 준비 완료 후
기존 콜라 명령을 보내면 `DRIVE_TO_PICKUP`에서 저장된 픽업 위치로 이동하고,
도착 자세와 정차가 확인되면 기존 인식·파지를 수행한다. 픽업 정렬은 없다.
파지 후 CARGO부터는 기존 F710 수동 전달 기능을 사용한다.
자율주행 속도 상한은 전진 0.18m/s, 회전 0.32rad/s다.

주행 중 Y 또는 음성 `stop`으로 Nav2 목표를 취소할 수 있다. 실패 시 로그 폴더의
`navigation.log`, `control.log`, `waiting_pose_estimate.json`을 확인한다.
명령 구성은 `./eateded --auto-pickup --dry-run`으로 확인할 수 있다.

### 콜라 명령 한 번으로 대기 위치에서 B 파지까지

콜라를 B 상자에 두고 로봇을 등록한 대기 위치와 방향에 놓는다. Jetson에서
`./eateded --auto-pickup-b`를 시작하고 `전체 실행 완료`와 `IDLE`을 확인한다.
음성 시스템 또는 기존 명령 발행기로 `fetch coke`를 한 번 보낸다.
확인 위치에서 B(마커 24)를 판별하면 B 접근점, 정밀 주차, 인식, 파지와 상승을
순서대로 수행한다. 완료 시 `control.log`에 `Pickup B complete; holding at CARGO with base locked`가 기록된다.

정밀 주차 중에는 짧은 이동 사이에 바퀴를 멈추고 새 라이다로 위치를 확인한다.
일시적으로 깊이 점군이 지연되면 바퀴를 잠그고 진행 중인 동작을 취소한다.
정지 피드백과 새 점군 두 개를 확인하면 같은 명령 안에서 다시 계획한다.
반복적인 센서 장애나 Y·음성 정지는 중단 사유다.

### 확인 위치를 거쳐 픽업 B까지 주행 시험

등록된 대기 위치에서 `./eateded --navigation-check-b`를 실행한다. 전체 실행 완료 후
두 번째 Jetson 터미널에서 아래 명령을 한 번 실행한다.

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=37 ros2 service call /navigation/check_route_b std_srvs/srv/Trigger '{}'
```

확인 위치를 거쳐 등록된 B의 10cm 뒤에 먼저 정차한다. 바퀴가 멈춘 상태에서 서로 다른
라이다 스캔 세 장을 원본 점유 지도와 대조한다. 세 결과가 일치하고 AMCL과 차이가 나면
위치 추정을 갱신하고 새 AMCL 피드백을 기다린다. 이어서 원래 등록한 B까지 충돌 검사된
경로로 접근한다. 필요하면 제자리에서 방향을 맞추고 정차 스캔을 다시 확인한다.
마지막 접근은 최초 시도와 한 번의 재접근까지 허용한다.

Nav2 제어기의 2cm 기준은 계획된 경로 끝점을 기준으로 한다. B 도착은 등록한 B와
정차 스캔 추정의 차이가 4cm 이내, 방향 차이가 0.12rad(약 6.9°) 이내일 때 성립한다.
스캔을 신뢰하기 어렵거나 최종 경로가 막히면 시험을 중단한다.
`control.log`에서 `pickup B staging`, `scan vs AMCL`, `lidar after heading`,
`Route B complete`를 순서대로 확인한다. `forward`와 `left`는 비교 기준이 바라보는
방향에서 앞·왼쪽을 양수로 표시한 미터 값이다. 이 시험은 B에서 정차하면 끝난다.

### 픽업·전달 자리에서 제자리 회전 후 출발하는 시험

등록된 대기 위치에서 빈 집게로 `./eateded --empty-roundtrip a` 또는
`./eateded --empty-roundtrip b`를 실행한다. 인자를 생략하면 A를 사용한다.
전체 실행 완료 후 두 번째 Jetson 터미널에서 왕복을 시작한다.

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=37 ros2 service call /navigation/check_empty_roundtrip std_srvs/srv/Trigger '{}'
```

대기 → 확인 → 선택한 픽업 → 전달 → 대기 순서다. 픽업과 전달에서 출발할 때
현재 위치에서 전역 경로를 계산하고, 그 경로를 따라 25 cm 앞에 있는 점을 향해
필요한 만큼 회전한다. `control.log`의 `Departure to ...: turn=`은 계산한 각도이고
양수는 왼쪽, 음수는 오른쪽이다. `heading verified`가 찍히면 다음 주행을 요청한다.
회전 중 Y나 음성 stop으로 중단할 수 있다. 실물 전달 모드에서도 CARGO 자세로
픽업에서 출발할 때 같은 동작을 수행한다.

### CARGO 상태에서 전달 위치까지 자율주행

`./eateded --auto-delivery`를 사용하면 대기 위치에서 콜라를 요청한 뒤
픽업과 전달 위치까지 한 번의 명령으로 자율주행한다. 기존 상자와 콜라를
픽업 위치 앞에 놓는다. 두 주행 구간은 0.18m/s, 0.32rad/s 상한과 비용지도
반경 0.28m를 사용한다. 반경은 캔을 든 팔의 모델 위치를 바탕으로 잡은
시험값이다. 통로는 CARGO 높이에 있는 돌출물까지 비워 둔다.

CARGO 도착 후 `DRIVE_TO_DELIVERY`에 진입한다. 전달 위치 정차가 확인되면
`DRIVE_TO_PLACE`에서 손바닥 2초 또는 B 버튼을 기다린다. 집게를 열고 팔을 HOME으로
접으면 DRIVE_TO_WAITING 상태에서 대기 위치로 복귀한다. 전달 중 Y 또는
음성 `stop`은 주행 목표를 취소한다. 주행에 실패하면 자동으로 집게를 열거나
팔을 HOME으로 보내지 않는다. `control.log`의 `Nav2 pickup stopped`와
`Nav2 delivery stopped`에서 지도 기준 정차 좌표와 목표 오차를 확인할 수 있다.

### 픽업 위치 ArUco 정렬

[A4 마커 PDF](docs/measurements/EATED_ArUco_23_60mm_A4.pdf)를 실제 크기
100%로 인쇄한다. 검은 테두리 포함 정사각형 한 변이 60mm인지 확인한다.
사방에 흰 여백을 남겨 자른 뒤 로봇 쪽을 향하는 상자의 세로 앞면 중앙에
고정한다. 상자 높이 80mm에서는 위아래 흰 여백을 각각 10mm 남길 수 있다.
마커는 전용 자세에서, 콜라는 기존 인식 자세에서 각각 보이면 된다.

새 지도 위치 확정 전에는 픽업 자리에 로봇을 놓고 `./eateded --marker-view-audit`를
실행한다. 준비 완료 후 Jetson의 두 번째 터미널에서 다음 명령을 실행한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37
ros2 service call /navigation/check_pickup_views std_srvs/srv/Trigger '{}'
```

이 시험에서 팔은 전용 촬영 자세, 콜라 인식 자세, HOME 순으로 움직인다.
바퀴 주행과 파지는 실행되지 않는다. 실행 폴더의 `control.log`에
`MARKER_VIEW PASS/FAIL`과 `COKE_VIEW PASS/FAIL`이 각각 기록된다.

`./eateded --auto-delivery --align-marker --navigation-map maps/lab_remap_01.yaml`로
실행한다. 지도와 같은 이름의 `_keepout.yaml`, `_waypoints.yaml`이 필요하다.
대기 위치에서 시작한 뒤 F710으로 픽업 기준 자리에 주차하고 스틱을 놓는다.
이 위치와 방향은 콜라 파지가 가능한 실제 자세여야 한다. 다른 Jetson
터미널에서 다음 명령으로 기준 모습을 저장한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37
ros2 service call /navigation/teach_pickup_marker std_srvs/srv/Trigger '{}'
```

팔이 전용 `MARKER_VIEW` 자세로 이동해 마커를 촬영하고 HOME으로 돌아온다.
전용 자세의 초기값은 모델 투영으로 정했으며 실제 첫 촬영 때 시야를 확인한다.
`control.log`에서
`Pickup marker reference saved`를 확인한다. 기준은 지도 옆 `_aruco.json`에
저장된다. F710으로 대기 자리로 복귀한 후 콜라 명령을 보내 시험한다.
픽업에 도착하면 마커 오차를 계산하고, 팔을 HOME으로 옮긴 뒤 Nav2로 짧게
정렬한다. 최대 2회 보정하며 최종 오차가 2.5cm·약 3.4° 이내이면
기존 인식 자세로 옮겨 콜라를 인식하고 집는다. 마커가 가려졌거나 보정량이
15cm·약 14°를 넘으면 실패 처리한다.
상자, 마커, 카메라 장착 위치를 바꾸면 기준을 다시 저장한다.

### 확인 위치에서 콜라 상자 선택 후 정렬·파지

연구실 지도 `lab_remap_01`과 상자 A(60 mm 마커 23), B(60 mm 마커 24)를 사용한다.
두 상자 높이는 파지 프로필과 같은 8 cm로 맞추고 마커는 상자 앞면에 고정한다.
배터리 주행이 가능할 때 대기 위치에서 다음 명령으로 시작한다.

```bash
cd ~/2026project
./eateded --auto-delivery --observe-boxes
```

처음 한 번은 콜라 하나로 두 기준을 차례로 등록한다.

1. A의 파지가 잘 되던 자리에 콜라를 세운다. F710으로 등록된 A 근처의 실제 파지 위치에
   주차하고 스틱을 놓는다. 팔이 움직일 공간을 비운다.
2. 두 번째 Jetson 터미널에서 아래 명령을 실행한다. 서비스 응답은 등록 시작을 뜻한다.
   `control.log`에 `Pickup marker reference saved`와 A 파일명
   `lab_remap_01_aruco.json`이 찍히고 팔이 HOME에 돌아왔는지 확인한다.
3. 콜라를 B의 파지 자리에 두고 B에서 똑같이 등록한다. B 파일명은
   `lab_remap_01_b_aruco.json`이다. 각 등록은 가까운 웨이포인트와 해당 마커 ID를
   함께 검사한다. 팔은 마커 자세와 인식 자세를 거치고, MoveIt은 접근과 파지를
   계획으로 검사한다. 이때 집게는 닫지 않는다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=37
ros2 service call /navigation/teach_pickup_marker std_srvs/srv/Trigger '{}'
```

등록 상태는 정차한 채 다음 명령으로 읽을 수 있다. 누락되거나 현재 자세와 맞지 않는
파일은 마커 ID별로 표시된다.

```bash
ros2 service call /navigation/check_pickup_references std_srvs/srv/Trigger '{}'
```

4. 콜라를 시험할 상자 한 곳에만 두고 대기 위치와 방향으로 복귀한다. 기존 콜라
   가져오기 명령을 보낸다. 두 상자의 기준을 모두 저장해야 명령이 접수된다.
5. 확인 위치에 정차하면 바로 전체 RGB 화면에서 YOLO로 콜라를 찾는다. 검출되지 않으면
   서로 겹치는 화면 네 구역을 확대해 다시 찾는다. 콜라를 찾은 프레임에서 캔 밑면과
   같은 상자 앞면의 마커를 대응시킨다. 해당 상자의 마커 하나만 보여도 된다.
   콜라만 보이고 대응하는 마커가 없으면 목적지를 선택하지 않는다. 최대 6장의 서로 다른 노출 중
   같은 쪽 4표 이상과 반대·모호 표 0개를 요구한다. 판별이 안 되면 정차 상태에서
   마커 촬영 자세로 한 번 더 관찰하고 HOME으로 돌아온다. 계속 불분명하면 중단한다.
   `vision.log`의 `Observation box votes`에서 영상별 원인을 확인할 수 있다.
6. 선택한 쪽으로 이동해 해당 마커 기준으로 정렬한 뒤 RGB-D로 콜라를 다시 찾는다.
   기준 대비 수평 차이가 2.5 cm를 넘고 6.5 cm 이내이면 팔을 HOME으로 접고
   Nav2로 한 번만 보정한다. 보정 후 새 관측의 차이가 2.5 cm 안일 때 파지를 진행한다.
   수평 6.5 cm 초과, 높이 차이 4 cm 초과 또는 재측정 실패는 파지를 중단한다.
   기준과 가까운 경우도 기존 파지 프로필과 MoveIt 계획을 거친다. 이 값들은
   `src/control_pkg/config/pickup_marker.yaml`의 초기 시험값이다.

7. 미세 정렬은 HOME에서 회전 → 짧은 전진 → 원래 목표 방향 회전으로 진행한다.
   상승 계획과 관절 기반 손끝 상승량이 각각 3 cm 이상이어야 CARGO로 이동한다.
   집게가 빈 채 닫혔다는 관절 피드백이 확인되면 집게를 다시 열고 빈 집게의 수직
   상승량을 확인한다. 같은 픽업 자리에서 인식 자세로 돌아가 새 좌표로 한 번 더
   집는다. 두 번째도 빈 채 닫히면 집게를 열고 상승을 확인한 뒤 HOME으로 복귀한다.
   열림·상승을 확인할 수 없으면 ERROR에서 멈춘다. 각 빈 파지는
   `control.log`에 `Empty grasp on attempt 1/2` 또는 `2/2`로 기록된다.
8. 전달 위치에서 손바닥 또는 B로 집게를 연 뒤 팔이 HOME에 도착하면 대기 위치로
   돌아간다. 대기 위치 정차를 확인하면 다음 명령을 받는다.

전체 실행 완료 후 F710 신호가 끊기면 작업을 취소한다. 제어기의 정지가 확인되면
실행 환경을 유지한다. 재연결 후 스틱과 버튼을 놓았다가 X로 HOME 복귀한다.
진행 중이던 임무는 새 명령으로 다시 시작한다.

정지 상태에서 **판별만 확인**하려면 비전 노드가 실행 중인 두 번째 터미널에서
`ros2 service call /vision/observe_coke_box std_srvs/srv/Trigger '{}'`를 사용한다.
이 서비스는 RGB 영상만 읽고 23 또는 24를 반환한다. 실제 주행·파지 명령은 보내지 않는다.

### 일반 실행

추가 Enter 입력이나 모니터 연결은 필요 없다. 현재 터미널에 단계별 준비 상태,
음성 명령의 action/target, 로봇 상태를 표시한다. 9개 창의 역할 중 실행 역할 7개는
별도 프로세스로 관리하고, 명령·상태를 보던 2개 창은 현재 터미널로 통합했다.
음성 인식은 기존처럼 노트북에서 별도로 실행한다.

**일반 로봇 실행용이다. control 단계에서 기존 설정대로 팔이 HOME으로 움직인다.**
실행 전에 주변을 비우고 F710을 연결한 뒤 스틱과 버튼을 놓는다.
좌표 측정 전용 실행기나 자동 파지 시험 명령이 아니다.
노트북에서 fetch 명령이 들어오면 기존 제어기가 작업을 수행한다.

자동 실행 순서:

1. 기존 실행 충돌 및 채택한 보정 모델 검사.
2. F710 드라이버: 실제 `/joy` 수신, 스틱 중립·버튼 해제 확인.
3. 하드웨어: arm/gripper/diff_drive/joint_state 제어기 active,
   팔 관절 상태 수신 및 액션 서버 확인.
4. MoveIt: 계획·실행 액션과 Cartesian 서비스 확인.
5. RealSense: RGB, aligned depth, CameraInfo의 실제 수신 확인.
6. 비전: FindObject 서버와 손바닥·장착 TF 노드 확인.
7. 기본 왕복 모드에서 twist_mux와 Nav2를 시작하고 등록된 대기 위치로 초기화.
8. 조이스틱 중립을 다시 확인하고 제어기 시작 → HOME → IDLE 확인.
9. 조이스틱 수동 주행 노드 시작.

기존 `eated_hardware.sh`, `eated_moveit.sh`와 보정 모델을 그대로 사용한다.
팔 속도·가속 배율, HOME 등 관절 자세, 그리퍼 설정은 변경하지 않는다.
수동 주행 노드는 HOME 완료 후 시작하여, 제어기 실행 전에 주행 입력이 활성화되는
구간을 만들지 않는다. 기존 Y/음성 stop 및 스틱 중립 복귀 처리는 유지한다.
별도의 Y 버튼 시험을 자동으로 수행하거나 확인한 것으로 간주하지 않는다.

각 단계의 준비 제한 시간은 기본 90초다. 준비 실패나 관리 프로세스 종료가 발생하면
다음 단계로 진행하지 않고 자신이 시작한 프로세스를 정리한다. 조이스틱 입력이
1초 이상 끊기면 준비 중에는 시작을 중단한다. 전체 준비가 끝난 뒤에는 작업만 취소하고
제어기 정지가 확인되면 F710 재연결을 기다린다. 준비 확인이 하드웨어 기능 전체의 검증을 의미하지는 않는다.
기존 `eated`나 측정 도구가 실행 중이면 먼저 종료해야 한다. 두 실행기를 함께 켜지 않는다.

### 종료와 SSH 연결

실행 터미널에서 **Ctrl+C**를 누른다. 수동 주행 노드 종료 신호 → 기존 제어기에 stop 요청 →
제어·비전·카메라·MoveIt 종료 → 하드웨어 종료 → joy 종료 순서로 정리한다.
상위 제어기는 HOME 복귀나 집게 열기를 새로 요청하지 않는다. **그러나 현재 설치된
ROBOTIS 하드웨어 드라이버는 종료 시 자체 복귀·집게 초기화 후 토크 해제를 수행한다.**
따라서 Ctrl+C를 '현재 자세 그대로 전원 종료'로 간주하면 안 된다. 팔의 복귀 공간이
비워진 상태에서 종료하고, 종료 완료 문구가 나올 때까지 기다린다.
이 동작은 2026-11-12 후속 조사에서 설치 바이너리와 공식 2.2.1 소스로 확인했다.
조사 전 '종료 시 새 동작 없음'이라는 안내는 이 설명으로 정정한다.

이 명령은 현재 SSH 세션의 포그라운드에서 실행한다. HUP/TERM을 받으면 같은 종료
절차를 실행한다. 네트워크 단절이 즉시 감지된다는 보장은 없으므로 SSH 연결 종료를
비상정지로 사용하지 않는다. 로봇 옆 F710의 Y가 기존 정지 수단이다.
SSH 재접속 후에도 실행을 유지할 목적이면 사용자가 `tmux` 세션 안에서 실행할 수 있지만,
그 경우 detach/SSH 종료 후에도 로봇 실행은 계속된다.

### 로그와 미리보기

로그는 실행마다 `log/eateded_날짜_시간/`에 저장한다.

- `monitor.log`: 실행 단계, 명령 action/target, 상태 변화, 오류.
- `hardware.log`, `moveit.log`, `camera.log`, `vision.log`, `joy.log`,
  `control.log`, `joystick.log`: 각 실행기의 상세 출력.

오류가 나면 화면에 표시된 로그 폴더에서 해당 단계의 파일을 확인한다.
`telemetry.jsonl`에는 관절별 목표·실제 각도·속도와 로봇이 보고한 배터리 전압을
기록한다. 어댑터를 사용할 때도 토픽의 필드 이름은 battery이다. 전원 공급 장치의
출력 전류나 각 모터 단자 전압을 직접 측정한 값은 아니다.
일반 `eateded`는 물체별 파지 프로필(`grasp_target_mode=profile`)을 사용한다.
콜라·휴지·바세린·에어팟은 `control.yaml`의 개별 형상·높이 설정으로 집고,
에어팟에는 윗면 좌표 계산을 적용한다. 기존 `+2 cm` 방식이 필요하면
`control.yaml`의 `grasp_target_mode`를 `legacy`로 되돌릴 수 있다.
휴지 인식의 유효 좌표 유지 기준은 0.5초이고, 다른 세 물체는 2.0초다.
휴지도 최소 10개 유효 좌표와 깊이·흔들림 검사는 그대로 통과해야 한다.
`./eateded --grasp-profile-trial`은 같은 파지 설정으로 실행하면서 진단용
RGB-D 관측을 로그에 추가 저장한다. `control.log`의 `ARM_ARRIVAL`에는 자세별 네 관절의 명령각,
도착각, 오차가 기록된다. `python3 tools/vision_eval/summarize_pick_trial.py
<실행 로그 폴더>/control.log`로 요약할 수 있다. 이는 관절 피드백 오차이며
손가락과 물체 사이의 실측 오차는 아니다.
OpenCV/RViz 창은 열지 않는다. `/vision/debug_image` 토픽은 유지되어
같은 ROS 네트워크의 노트북에서 별도 영상 뷰어로 볼 수 있다.

### 조이스틱으로 물체 놓기 (2026-11-17)

운반 자세에서 전달을 기다리는 `DRIVE_TO_PLACE` 상태일 때 **B 버튼을 한 번 누르면**
손바닥 2초 유지와 동일하게 집게를 열고 0.5초 기다린 뒤 HOME으로 복귀한다.
손바닥 방식도 계속 사용할 수 있다. B는 누르는 순간 한 번만 처리하며,
인식·파지·복귀·ERROR·IDLE에서는 놓기를 시작하지 않는다. Y 비상정지가 우선한다.
놓기 중에는 수동 주행을 차단하고 HOME 복귀 후 스틱 중립 확인을 거쳐 주행을 재개한다.
설정은 두 노드의 `release_button_index`이며 기본값은 F710 B의 인덱스 1이다.
`eated`/`eateded`를 다시 실행하면 적용된다. 변경 후 실물 버튼 시험은 아직 하지 않았다.

### 이동 완료 후 처리 (2026-11-17 후속 변경)

사용자 요청으로 일반 `control_node`의 관절각·손끝 계산 위치 오차 초과에 따른
중단과 경고를 제거했다. HOME, 인식, 접근, 파지, 상승, 운반에 공통 적용하며,
`eated`와 `eateded` 모두 다음 실행부터 같은 코드를 사용한다.
이동 액션이 성공하고 최신의 유효한 센서 정보가 연속 0.3초 확인되면 진행한다.
검사 제한 시간은 2초, 관절/TF 정보 최대 나이는 0.5초다.
센서 유실·비정상 값·잘못된 궤적·이동 액션 실패·파지 실패·Y/음성 stop 처리는 유지한다.

`arrival_joint_tolerance_deg`와 `home_arrival_joint_tolerances_deg`는 별도 진단 도구의
참고 기준으로 남기며 일반 실행을 차단하지 않는다. `position_tolerance_m`는 MoveIt
목표 영역 설정에도 사용하므로 그대로 유지한다. 관절 목표, 이동 시간, 속도·가속,
그리퍼 설정은 바꾸지 않았다. 오차가 보정되거나 하드웨어 한계로 확정된 것은 아니다.
별도 `object_pose_trials.py`는 원래 측정 경고·기록을 남기는 진단 도구이며 자동 실행되지 않는다.

이전 HOME 허용치 조정과 반복 측정 당시 결과는
[HOME 진단](docs/measurements/eateded_home_fix_2026-11-17.md) 및
[콜라 5회 시험](docs/measurements/coke_pose_trials_2026-11-17.md)에 보존한다.

종료 시 stop은 한 번 발행하고 전달/취소 처리를 기다린다. 이전 버전은 2초 동안
반복 발행하여 정지 로그와 현재 관절 기준 hold 요청이 과도하게 발생했다.

로봇을 시작하지 않고 명령 구성을 확인할 수 있다.

```bash
eateded --dry-run
eateded --help
```

필요하면 단계별 대기 시간을 변경한다: `eateded --timeout 120`.
장치가 없거나 실패한 단계를 건너뛰는 옵션은 없다.

현재 Jetson에는 `~/.local/bin/eateded` 링크를 설치했다. 다른 Jetson 작업 환경에
이 브랜치를 가져올 경우 저장소 루트에서 다음과 같이 설치한다.

```bash
mkdir -p ~/.local/bin
ln -s "$PWD/eateded" ~/.local/bin/eateded
```

`~/.local/bin`이 PATH에 있어야 한다. 저장소 루트에서는 `./eateded`로도 실행할 수 있다.

## 기존 그래픽 수동 실행: `eated`

```bash
eated
```

기존 방식은 그대로 유지한다. Terminator 창 9개 각각에 명령이 미리 입력되어 있고,
Enter를 눌렀을 때 실행된다. ROS 2 Humble과 워크스페이스 환경도 자동으로 불러온다.

기존 안내대로 번호순으로 실행하되 1번 하드웨어 제어기 활성화를 확인한 뒤 2번,
3번 영상 수신을 확인한 뒤 4번을 실행한다. 7번은 HOME 이동이 있으므로 주변을 비운다.
SSH에서 새 창과 Enter 입력 없이 사용하려면 위의 `eateded`를 사용한다.

## 검증

`python3 -m pytest tools/bringup -q`는 로봇을 실행하지 않고 준비 실패, 입력 유실,
시간 초과, 프로세스 그룹 종료·다른 프로세스 보존 등을 검사한다.
2026-11-17 어댑터 조건에서 HOME 기준 분리 후 실제 전체 기동과 IDLE 도달을
두 번 확인했다. 측정값과 범위는 위 HOME 진단 기록을 따른다.
