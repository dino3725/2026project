# EATED Service Robot (2026)

노트북이 한국어 음성 요청을 해석하고 Jetson 로봇이 물체를 찾아 집어 사용자에게 전달하는 ROS 2 서비스 로봇입니다.

## 노트북 음성 제어 최종발표 자료

2026년 12월 4일 기준 · 노트북 개발 브랜치 `dev/laptop` · 실물 연동 시험 12월 3일

**“목마른데 마실 거 가져다 줘”라는 요청이 로봇의 작업으로 이어지는 과정을 노트북에서 확인할 수 있습니다.** 노트북이 한국어 음성을 인식해 `fetch/coke`를 발행하면 Jetson이 요청을 수락하고 주행·탐색·파지·전달을 제어합니다. 12월 3일 콜라 요청 두 건에서 노트북은 명령 발행부터 Jetson의 전달 동작과 대기 복귀까지 관찰했습니다. 발행부터 대기 복귀까지 걸린 시간은 각각 **4분 23초, 4분 55초**였습니다. 같은 날 이 기록을 이용해 작업 단계가 바뀔 때마다 한국어 안내가 같은 자리에 표시되는 화면을 검증했습니다.

[실물 연동 시간표](#12월-3일-실물-연동-기록) · [개발 과정](#개발-과정과-선택-이유) · [정량 평가](#슬라이드에-인용할-검증-수치) · [발표 구성안](#최종발표-슬라이드-구성안)

| 기존 시스템과 이번 학기 범위 | 발표에서 설명할 내용 |
|---|---|
| 공통 기반 | TurtleBot3, OpenMANIPULATOR-X, RealSense D435i, YOLO, MoveIt 2, ROS 2 기반 제어 |
| 이번 학기 노트북 기여 | 상시 청취 및 메모리 전사, LLM 준비·실패 처리, 화자 인증, 음성 정지 감지와 중복 억제, ROS 2 연동과 지연 관측, 연속 오디오 진단 저장 |
| Jetson 담당 | 카메라·물체 위치 추정, 팔·바퀴 제어, 작업 상태 머신. Jetson 개발 성과는 해당 브랜치의 검증 자료 기준으로 발표 |

기존 결과와 이번 학기 작업의 Git 기준은 `baseline-2026-11-04` 태그입니다. [프로젝트 배경과 확정 계획](docs/PROJECT_CONTEXT.md)

### 시스템 구성

```mermaid
flowchart LR
    subgraph Laptop["노트북 · Ubuntu 22.04 / ROS 2 Humble / CPU"]
        Mic["마이크 PCM"] --> VAD["WebRTC VAD · 발화 큐"]
        VAD --> STT["Whisper small · 한국어 전사"]
        VAD --> Speaker["ECAPA · 병렬 화자 인증"]
        STT --> Rule["전사문 정지 규칙"]
        Rule -->|"정지 단어 없음"| Gate["가져오기 허용 조건"]
        Speaker --> Gate
        Gate -->|"인증 및 상태 조건 통과"| LLM["Ollama · Qwen3 4B"]
        LLM -->|"fetch"| Send["명령 발행"]
        Rule -->|"stop"| Send
        Mic -.-> KWS["오디오 정지 감지 · 실험 옵션"]
        VAD -.-> KWS
        KWS -.->|"active에서 stop"| Send
        Feedback["상태·명령 결과 화면 안내"]
        Feedback -->|"로봇 상태"| Gate
    end
    Send -->|"/voice/robot_command"| Jetson["Jetson · 로봇 제어"]
    Jetson -->|"/control/state · /control/command_status"| Feedback
```

- **가져오기 예시** — “목마른데 마실 거 가져다 줘” → 한국어 전사 → 상태·화자 조건 확인 → `fetch/coke` → Jetson 전달. 지원 물체는 콜라 `coke`, 휴지 `tissue`, 바세린 `vaseline`, 에어팟 `airpod`입니다. 작업 중이거나 상태가 불명확할 때는 fetch를 차단합니다.
- **정지 예시** — “스톱”, “멈춰”, “정지”를 감지하면 `stop`으로 처리합니다. 전사문 규칙은 화자나 LLM과 무관하게 동작합니다. 오디오 감지 후보를 활성화하면 연속 감지와 발화 종료 후 재검사가 전사보다 먼저 처리할 수 있습니다. 같은 발화의 성공한 정지는 중복 발행을 억제합니다.
- **운영과 관찰 설정** — 기본 설정의 오디오 정지 감지는 `off`입니다. `shadow`는 후보의 감지 결과를 로그로 남기며, 진단 설정은 `publish_commands=false`로 ROS 명령 발행을 막습니다. 파일 재생의 `active`는 로컬 콜백으로 동작을 확인합니다. [음성 패키지 실행 안내](src/voice_command_pkg/README.md)

### 개발 과정과 선택 이유

**11월 4일 기준선.** Intel i7-10510U 노트북에서 Ollama 모델을 내린 뒤 첫 분류는 중앙값 57.45초, 바로 다음 분류는 1.73초였습니다(각 3회). 매번 녹음 스트림을 다시 여는 데도 약 1.82초가 들었습니다. 시작 시 모델을 미리 준비하는 작업과 추론 중에도 마이크를 열어 두는 작업을 따로 진행한 이유입니다. [초기 측정 조건과 원자료 요약](tools/voice_eval/results/baseline_20261104_1638.md)

| 항목 | 관찰한 문제와 적용한 선택 | 상세 근거 |
|---|---|---|
| 11월 10~11일 · 상시 청취와 발화 처리 | 한 입력 스트림을 유지하고 녹음과 추론을 별도 스레드로 분리했습니다. 완성된 발화는 메모리에서 바로 전사합니다. | [상시 녹음](tools/voice_eval/results/2026-11-10_continuous_capture.md) · [메모리 전사](tools/voice_eval/results/2026-11-11_memory_transcription.md) |
| 11월 11~12일 · VAD와 STT | 짧은 정지 발화를 위해 시작 비율을 0.6에서 0.4로 낮췄습니다. 종료 무음 600·750·810·900ms 재생 비교에서 수정 문장 3개의 한 발화 유지 수가 0·2·2·3개여서 900ms를 유지했습니다. 무음에서 잘못된 전사를 만든 어휘 힌트는 제외했습니다. | [VAD 시작](tools/voice_eval/results/2026-11-12_vad_start_ratio.md) · [종료 비교](tools/voice_eval/results/2026-11-12_vad_end750.md) · [STT 설정](tools/voice_eval/results/2026-11-11_stt_settings.md) |
| 11월 11일 · LLM 응답 지연 | 시작할 때 비동기로 모델을 준비하고 메모리에 유지합니다. 일반 명령의 요청 제한은 10초이며 발화의 남은 유효시간이 더 짧으면 그 값을 적용합니다. | [워밍업과 요청 제한](tools/voice_eval/results/2026-11-11_llm_readiness.md) |
| 11월 12~17일 · 화자 인증 | 등록한 목소리와 발화의 음성 특징을 ECAPA로 비교합니다. STT와 병렬로 실행하고 등록 사용자만 fetch를 허용합니다. 정지는 화자 인증 결과와 무관합니다. | [화자 모델 비교](tools/voice_eval/results/2026-11-17_speaker_adaptation.md) |
| 11월 12~18일 · 오디오 정지 보완 | 연속 감지에서 놓친 발화는 VAD 종료 후 별도 스레드에서 다시 검사합니다. 원본 검사 실패 시 시작 위치와 음량을 바꾼 복사본으로 재시도하는 후보를 비교했습니다. 재검사는 0.5초 예산을 공유합니다. | [위치 보완](tools/voice_eval/results/2026-11-17_audio_stop_phases.md) · [음량 보완](tools/voice_eval/results/2026-11-18_audio_stop_gain.md) |
| 11월 11~18일 · 진단과 로봇 연동 | 발화별 WAV만으로는 VAD 이전 누락을 확인할 수 없어 선택형 연속 PCM 저장을 추가했습니다. 노트북과 Jetson에서 명령·상태 시각을 읽기 전용 관찰기로 비교합니다. | [연속 입력 진단](tools/voice_eval/results/2026-11-18_continuous_diagnostic.md) · [ROS 2 피드백](tools/voice_eval/results/2026-11-11_robot_feedback.md) · [지연 관측](tools/voice_eval/results/2026-11-12_end_to_end_latency.md) |

**12월 3일 · 실물 실험에서 드러난 화면 문제.** 두 실험에서 “말씀해주세요.”가 합계 20회 출력됐습니다. 인식한 말과 로봇이 수락한 요청이 같은 터미널에서 밀려 올라가면서, 콜라를 운반하는 도중에도 가장 최근에 들린 주변 대화가 더 눈에 띄었습니다. 그래서 *최근 인식*과 *최근 발행*을 서로 다른 고정 줄에 두고, *작업 안내*는 수락된 요청의 단계가 바뀔 때 갱신하도록 했습니다. 자세한 진단 로그는 파일에서 볼 수 있습니다. [화면 구현](src/voice_command_pkg/voice_command_pkg/terminal_view.py) · [변경 및 테스트](https://github.com/dino3725/2026project/commit/34faf1e17fd5a980cd61739df309ba2572103626)

### 12월 3일 실물 연동 기록

시연 시나리오는 **전달 위치에서 요청 → 픽업 위치로 이동 → 물체 탐색·파지 → 전달 위치로 이동 → 손 신호에 맞춰 전달**입니다. 아래는 두 실험에서 노트북이 실제로 전사하거나 발행한 값과 Jetson에서 수신한 상태입니다. 시각은 한국시간이며 초 단위로 표시했습니다.

| 노트북에서 확인한 항목 | 실험 1 · 직접 요청 | 실험 2 · 간접 요청 |
|---|---|---|
| Whisper 전사 | “콜라 가져다 줘” | “동마른데 마실 거 가져다 줘” |
| 발행한 명령 | 16:49:17 · `fetch/coke` | 16:57:58 · `fetch/coke` |
| Jetson 응답 | `accepted=True` | `accepted=True` |
| 물체 탐색 시작 · `VISION_SEARCH` | 16:51:37 | 17:00:07 |
| 집기 시작 · `PICKING` | 16:51:40 | 17:00:10 |
| 운반 단계 · `DRIVE_TO_PLACE` | 16:52:45 | 17:01:17 |
| 전달 동작 시작 · `PLACING` | 16:52:59 | 17:01:19 |
| 대기 복귀 · `IDLE` | 16:53:40 | 17:02:52 |
| 발행 로그 → 대기 복귀 | 4분 23초 | 4분 55초 |
| 음성 처리 지연 · `voice_end_to_command` | 3.789초 | 4.262초 |

실험 1에서는 팔이 복귀 중일 때 들어온 첫 요청을 차단했고, 대기 상태가 된 뒤 다시 말한 요청을 수락했습니다. 실험 2에서는 “목마른데”의 첫 음절을 다르게 전사해도 마실 것을 요청한다는 문맥으로 콜라를 선택했습니다. 이때의 `voice_end_to_command`는 VAD가 발화 종료를 확정한 뒤 노트북에서 명령 판정까지의 시간입니다. 발행 후 주행과 팔 동작을 포함하는 분 단위 시간과 측정 구간이 다릅니다.

**시연 결과의 해석.** 실험 2는 대기 복귀 약 4초 뒤 `IDLE → ERROR`와 별도의 정지 요청 수락을 기록했습니다. 이보다 앞선 예비 실행에서는 운반 중 주변 대화의 “멈추길래”에 정지 규칙이 반응해 작업이 중단됐습니다. 따라서 위 표의 두 열은 대기 복귀까지 관찰한 두 사례입니다. 손 신호가 감지된 순간, 실제 손으로 물건을 받은 순간, 주행 궤적은 노트북 로그만으로 확인할 수 없어 그 장면의 발표 자료로는 실물 영상이나 Jetson 기록이 필요합니다.

노트북에 보관된 원본은 `~/.ros/log/` 아래의 `python3_7198_1796284126667.log`(실험 1), `python3_7375_1796284656238.log`(실험 2)입니다. 두 실험 모두 음성 녹음 저장은 꺼져 있었습니다. 위 시간표는 GitHub에서 원본 없이도 참조할 수 있도록 로그에서 발췌했습니다.

### 다섯 단계 한국어 안내

| 시점 | 화면의 작업 안내 | 표시 조건 |
|---|---|---|
| 1. 요청 수락 | 콜라 가져올게요. | 노트북이 보낸 물체 요청에 대해 Jetson이 수락 응답 |
| 2. 탐색 시작 | 콜라를 찾고 있어요. | 수락된 작업에서 물체 탐색 상태 수신 |
| 3. 운반 단계 진입 | 콜라를 집었어요. | 수락된 작업에서 운반 상태 수신 |
| 4. 전달 동작 시작 | 콜라를 건넬게요. | 전달 동작 상태 수신 |
| 5. 작업 후 대기 복귀 | 다음 요청을 받을 준비가 됐어요. | 전달 단계를 거친 작업이 대기 상태로 복귀 |

콜라·휴지·바세린·에어팟에 같은 흐름을 사용하고 이름에 따라 “휴지를”, “바세린을”처럼 조사가 바뀝니다. 같은 상태를 반복 수신해도 같은 단계를 한 번만 안내합니다. 오류·정지·연결 해제로 중단된 작업은 정상 복귀 안내의 대상에서 제외합니다. [상태와 안내의 연결](src/voice_command_pkg/voice_command_pkg/robot_feedback.py) · [문구 설정](src/voice_command_pkg/config/voice_command.yaml)

새 화면은 **실물 실험 후** 위 두 로그의 발행·수락·상태 순서를 재생해 확인했습니다. 두 사례 모두 다섯 안내가 순서대로 표시됐고, 두 번째 사례에서는 마지막 복귀 뒤 오류 표시도 확인했습니다. 해당 커밋의 음성 패키지 테스트 결과는 404개 통과, 1개 건너뜀입니다. [화면 회귀 테스트](src/voice_command_pkg/test/test_terminal_view.py) · [단계·중단 처리 테스트](src/voice_command_pkg/test/test_robot_feedback.py)

### 슬라이드에 인용할 검증 수치

| 평가 항목 | 관찰 결과 | 측정 조건과 해석 |
|---|---|---|
| 실제 마이크 정지 감지 | 연속 7/9, 보완 9/9, 전사문 규칙 9/9 | 스톱·멈춰·정지 각 3회. 보완이 연속 감지에서 놓친 두 발화를 처리했습니다. Shadow 시험이므로 명령 발행은 0건입니다. [시험 기록](tools/voice_eval/results/2026-11-18_continuous_diagnostic.md#후속-실시간-시험-stop_diagnostic8baovn) |
| 같은 연속 WAV의 로컬 active 재생 | 9개 발화에 정지 9회, 각 1회. 연속 7회와 보완 2회 | 후속 오디오 감지 7건과 전사문 정지 9건을 중복 억제했습니다. 일반 문장 3개와 생활 소음 37.59초에서 추가 정지 0건, 프레임 폐기 0건이었습니다. [재생 검증](tools/voice_eval/results/2026-11-18_active_stop_replay.md) |
| 음량 보완 개발 비교 | 정지 56/57 → 57/57, 일반 음성 오탐 0/78 | 같은 개발 자료로 비교한 결과입니다. 불명확한 입력은 미확정으로 기록했고, 시작 위치 반복 재생은 독립 표본 수로 세지 않습니다. [개발 비교](tools/voice_eval/results/2026-11-18_audio_stop_gain.md) |
| 60초 유휴 후 가져오기 | 3.889초, `fetch/coke` | 측정 도구의 한 사례에서 STT 1.757초와 LLM 2.131초를 포함합니다. 별도 시작 시 cold 워밍업은 49.536초였습니다. [측정 기록](tools/voice_eval/results/2026-11-11_llm_readiness.md) |
| 화자 인증 개발 자료 | 본인 허용 19/34 → 34/34, 타인 허용 0/10 | 같은 개발 자료에서 Resemblyzer와 ECAPA 구성을 비교했습니다. 독립 화자 검증은 생략하기로 했으며 이 수치를 최종 FAR·FRR로 쓰지 않습니다. [개발 비교](tools/voice_eval/results/2026-11-17_speaker_adaptation.md) |
| 기존 전사문 정지 Jetson 연동 | VAD 종료→발행 1.762455초, 발행→노트북 수락 응답 관찰 19.475ms | 1회 시험입니다. Jetson의 상태 전환과 명령 수락을 관찰했습니다. 발화 끝부터 팔·바퀴가 실제 멈출 때까지의 지연은 미측정입니다. [연동 기록](tools/voice_eval/results/2026-11-12_end_to_end_latency.md) |

### 최종발표 슬라이드 구성안

| 장 | 전달할 내용 | 그림·표로 사용할 자료 |
|---|---|---|
| 1. 사용자가 맡기는 일 | 전달 위치에서 한 문장을 말하면 로봇이 픽업과 전달을 수행하는 시나리오 | 두 지점(사용자가 기다리는 전달 위치와 픽업 위치)을 잇는 왕복 화살표와 실제 물체 사진 |
| 2. 노트북과 Jetson의 역할 | 노트북은 음성에서 명령을 만들고 Jetson은 작업을 실행한 뒤 상태를 돌려줌 | 위 시스템 구성도. `fetch`와 `stop` 경로를 각각 따라가기 |
| 3. CPU에서 기다림 줄이기 | 첫 요청 지연과 재청취 공백을 측정하고 워밍업·상시 청취·메모리 전사를 도입 | 11월 4일 기준선과 워밍업 실험. 각 숫자 옆에 측정 시작점과 종료점 표기 |
| 4. 누가 말해도 멈추고, 등록 사용자가 요청하기 | 개발 자료로 본인 거부를 줄인 과정과 짧은 정지를 보완한 과정 | 화자 모델 비교 19/34 → 34/34, 마이크 정지 7/9 → 보완 포함 9/9. 두 시험의 설정 명시 |
| 5. 콜라를 요청한 두 번의 실물 실험 | 직접·간접 요청이 같은 명령이 되고 Jetson이 탐색·파지·전달·복귀를 보고 | 12월 3일 시간표 두 열. 2차 종료 뒤 정지 이벤트와 예비 실행의 중단 사례도 설명 |
| 6. 사용자가 보는 화면 | 작업 중 주변 대화가 들어와도 요청 물체와 현재 단계를 확인 | 다섯 문구와 고정 화면. 저장 로그로 재현한 화면에는 ‘실험 로그 재생’ 표기 |
| 7. 검증 범위와 다음 평가 | 실물 연동 사례, 개발용 녹음 평가, 자동 테스트 각각의 의미 정리 | 4종 물체 반복 시연, 독립 녹음 60문장 평가, 화자 독립 검증, 실제 물리 정지 지연 측정을 후속 항목으로 표시 |

### 발표 시연과 재현 자료

- **실물 시연과 고정 화면** — 시연 전 Jetson의 작업 상태가 `IDLE`인지 확인합니다. 노트북 터미널에서 `source ./voice_env.sh` 후 `ROS_DOMAIN_ID=37 ros2 launch voice_command_pkg voice_command.launch.py`를 실행하면 고정 화면이 열립니다. 기본 launch는 등록 프로필을 사용하는 화자 인증을 켭니다. 화면의 화자 인증 줄에 **사용 중 (enforce)**가 표시되면 등록 사용자만 가져오기를 요청할 수 있습니다. 전사문 정지 명령은 누구나 사용할 수 있고, 실험용 오디오 정지 감지는 기본적으로 꺼져 있습니다. [노트북 실행 안내](src/voice_command_pkg/README.md) · [화자 인증 설정](src/voice_command_pkg/config/speaker_development.yaml)
- **정지 감지 발표 자료** — 구성도, 위 실험 결과 표, 로컬 재생의 발화당 1회 처리 로그를 준비합니다. 이미 측정된 Jetson 결과를 보여줄 때는 기존 전사문 정지 경로임을 표시합니다.
- **노트북에서 현장 확인** — 준비된 음성 환경에서 진단 설정으로 실행하면 ROS 명령 발행 없이 정지 감지 로그를 확인할 수 있습니다. 실행 순서와 정상 판정은 [진단 실행 명령](tools/voice_eval/results/2026-11-18_continuous_diagnostic.md#로봇에서-확인할-항목)에 있습니다.
- **저장된 음성으로 재현** — 당시 노트북의 WAV·모델·화자 프로필이 있으면 [로컬 재생 명령](tools/voice_eval/results/2026-11-18_active_stop_replay.md#재현-명령)을 실행합니다. 재생에는 약 2분 이상 걸리므로 발표에는 검증 결과 표나 미리 준비한 로그 화면이 적합합니다. 원본 음성과 화자 프로필은 로컬에 보관하며 GitHub에는 코드와 결과 보고서를 제공합니다.
- **소스 탐색** — [음성 파이프라인](src/voice_command_pkg/voice_command_pkg/pipeline.py), [노트북 파라미터](src/voice_command_pkg/config/voice_command.yaml), [공유 ROS 메시지](src/eated_interfaces/msg/), [평가 도구](tools/voice_eval/), [실험 보고서](tools/voice_eval/results/)를 사용합니다.

## 최종발표용 개발 결과 · 2026-12-04

**12월 3일, 실제 연구실에서 대기 중인 로봇이 콜라 요청을 받고 상자 A까지 자율주행해 콜라를 집은 뒤, 사용자에게 전달하고 대기 위치로 복귀하는 시연을 두 번 완주했습니다.** Jetson이 주행을 시작한 순간부터 다시 `IDLE`이 될 때까지 각각 **4분 23초, 4분 55초**였습니다. 두 시연에서 사용자는 전달 위치에서 F710의 B 버튼으로 콜라를 받았습니다. 두 회차 모두 A에 콜라를 둔 조건이며, B에서의 정차·파지와 네 물체의 개별 파지 결과는 아래에 따로 기록했습니다. [두 시연의 구간별 측정값 CSV](docs/measurements/data/2026-12-03/a_delivery_roundtrips.csv)

### 한 요청이 실제 로봇을 움직이는 과정

| 단계 | 노트북과 Jetson이 한 일 | 영상에서 확인할 장면 |
| --- | --- | --- |
| 1. 요청 | 노트북이 한국어 음성을 해석해 ROS 2로 `fetch(coke)`를 보내면, 대기 중인 Jetson 제어기가 작업을 시작합니다. 음성 정지 명령은 일반 요청 분류보다 먼저 처리합니다. | 노트북 명령과 대기 중인 로봇 |
| 2. 관찰 | 팔을 접고 대기 위치에서 확인 위치로 이동합니다. 팔 카메라로 콜라를 먼저 찾고, 콜라 밑면이 어느 상자 마커 위에 보이는지 여러 프레임에서 확인합니다. | 확인 위치 정차와 상자 A의 마커 ID 23 |
| 3. 주차 | Nav2로 상자 정면의 접근점까지 간 뒤, 근거리 마커 관측과 등록 주차점을 이용해 최종 방향과 거리를 맞춥니다. | 연구실 전체 이동과 상자 바로 앞에서의 정렬 |
| 4. 파지 | 차체가 멈추면 팔을 **인식 자세**로 옮겨 물체를 다시 봅니다. YOLO의 검출과 RGB-D 깊이를 로봇 좌표로 변환하고, 콜라 프로필로 접근점과 파지점을 계산합니다. 집게를 닫고 상승량을 확인한 뒤 CARGO 자세로 접습니다. | 상자 판별 때의 장면과 가까이에서 콜라를 다시 보는 장면, 집기와 상승 |
| 5. 운반 | 콜라를 쥔 상태에서 상자로부터 약 12cm 후진합니다. 이후 방향을 바꿔 전달 위치까지 자율주행합니다. | 캔을 든 후진과 전달 주행 |
| 6. 전달·복귀 | 전달 위치에 멈춘 뒤 손바닥 2초 또는 B 버튼이 놓기 입력입니다. 집게가 열리고 팔이 HOME에 돌아오면 대기 위치로 주행해 다음 요청을 받을 수 있습니다. | 사용자가 캔을 받고, 빈 집게로 복귀하는 장면 |

노트북은 음성과 명령 발행을 맡고 Jetson은 인식·팔·바퀴의 상태를 관리합니다. F710의 Y와 음성 `stop`은 진행 중인 액션을 취소하며, 바퀴 속도 명령은 `twist_mux`를 거칩니다. Vosk 정지 감지는 시험 구현으로 archive/jetson-vosk-stop-2026-12-04 태그에 보관했으며 통합본에는 포함하지 않았습니다. [노트북 음성 패키지](src/voice_command_pkg/README.md) · [Jetson 상태 머신](src/control_pkg/control_pkg/control_node.py) · [주행 실행 코드](tools/bringup/pickup_control.py)

### 개발 과정과 각 결정의 근거

| 시기 | 실물에서 발견한 문제 | 변경한 방법과 확인 결과 |
| --- | --- | --- |
| 11/10~12 · 카메라와 로봇 좌표 맞추기 | 실제 로봇의 단 간격과 라이다 위치가 기본 모델과 달랐고, 상자 윗면 높이에도 차이가 있었습니다. | 실측 형상을 기록하고 ChArUco 표식으로 손목 카메라 장착 변환을 보정했습니다. 공장 카메라 내부값을 유지한 채 보정값 v1을 적용해 콜라를 3/3회 인식했습니다. 당시 상자 윗면 계산값은 실측보다 약 12mm 낮았습니다. [실측 형상](docs/measurements/measured_geometry_2026-11-11.yaml) · [보정값 및 실물 시험](docs/measurements/accepted_calibration_test_2026-11-12.md) |
| 11/17~18 · 팔 오차 분리 | 콜라 파지는 5회 중 4회 성공했습니다. 별도 상승 시험에서 30mm를 명령해도 관절 피드백으로 계산한 변화는 캔을 잡았을 때 +1.9mm, 빈 집게에서 −4.7mm였습니다. | 명령각, 도착각, 관절로 계산한 손끝 위치를 구분해 기록했습니다. 현재 코드는 상승 경로뿐 아니라 실행 후 관절 피드백으로 계산한 상승도 확인합니다. CARGO로 넘어가는 최소 상승 기준은 3cm입니다. [5회 시험](docs/measurements/coke_pose_trials_2026-11-17.md) · [상승 비교 원자료](docs/measurements/data/2026-11-18/arm_lift_feedback/comparison.json) |
| 11월 하순 · 물체별 파지 | 모든 인식점에서 로봇 정면으로 2cm 더 들어가는 방식은 캔 앞면, 납작한 케이스 윗면, 휴지 높이의 차이를 반영하기 어려웠습니다. | 네 물체의 형상·치수·파지 높이를 일반 실행의 프로필로 연결했습니다. 콜라와 휴지는 위쪽을 잡도록 높였고, 에어팟은 눕힌 상태의 윗면을 기준으로 삼았습니다. 기본 추론 입력은 720×1280이며 휴지만 640 설정과 검출 유지 시간 0.5초를 씁니다. [물체별 설정](src/control_pkg/config/control.yaml) · [비전 설정](src/vision_pkg/config/vision2.yaml) · [물체별 실험 기록](docs/measurements/grasp_profile_trials_2026-11-26.md) |
| 11/27~30 · 한 픽업점에서 두 상자로 | 고정 픽업까지의 주행과 파지는 연결됐지만, 대기 자리에서 두 상자가 보이지 않았습니다. 지도상 도착과 팔이 닿는 실제 자리도 달랐습니다. | 대기·확인·픽업 A·픽업 B·전달의 다섯 위치를 등록했습니다. A에는 60mm 마커 23, B에는 60mm 마커 24를 붙였습니다. 확인 위치에서는 전체 RGB 화면을 먼저 보고, 콜라를 못 찾으면 겹치는 네 영역을 다시 봅니다. 같은 상자에 네 프레임 이상이 동의하고 반대·모호한 표가 없으면 선택합니다. 두 마커가 동시에 보일 필요는 없습니다. [등록 좌표](maps/lab_remap_01_waypoints.yaml) · [상자 판별 코드](src/vision_pkg/vision_pkg/box_observation.py) · [RViz 설정](src/eated_navigation/config/waypoint_review.rviz) |
| 11/30~12/2 · B 정차 검증 | 한 시험에서 Nav2의 지도상 오차는 1.76cm였으나, 정차 후 새 라이다 스캔을 등록 당시 스캔과 대조한 거리는 9.86cm였습니다. | B에서 저장한 라이다 스캔을 독립 비교 기준으로 도입했습니다. 12/1 확인 위치 출발 연속 주행에서는 정차 후 새 스캔 3장과 등록 스캔 3장을 교차 비교한 중앙 위치가 B보다 뒤 3.59cm·왼쪽 1.41cm였고, 평면 거리 3.86cm·방향 차이 +0.35°였습니다. 별도 시험에서 B 판별 후 실제 콜라 파지와 CARGO 도착도 확인했습니다. [B 주차 시험 일지](docs/measurements/pickup_b_parking_2026-11-30.md) · [등록 스캔](maps/lab_remap_01_pickup_b_scans.npz) |
| 12/3 · 전달과 복귀 통합 | 상자 앞에서 캔을 든 채 바로 돌기 어려웠고, 운반 중 캔이 손목 카메라를 가려 손바닥 인식이 어려웠습니다. | CARGO 후진, 적재 상태의 전달 주행, B 버튼 놓기, 빈 집게 HOME, 대기 복귀를 한 작업으로 연결했습니다. A 왕복 두 회차 모두 마지막에 `DRIVE_TO_WAITING → IDLE`이 기록됐습니다. [실행 절차](EATED_TERMINALS.md) · [시연 결과 CSV](docs/measurements/data/2026-12-03/a_delivery_roundtrips.csv) |

### 네 물체를 같은 좌표로 잡지 않는 이유

높이 8cm의 같은 상자에 물체 하나를 놓은 조건에서 정한 값입니다. 높이 비율은 물체 바닥을 0, 윗면을 1로 둔 **명목 접촉 높이**입니다. 집게 손끝의 실제 접촉점은 관절 추종 오차와 손가락 형상의 영향도 받습니다.

| 물체와 실측 크기(폭×깊이×높이) | 인식점에서 파지점을 만드는 방법 |
| --- | --- |
| 콜라 · 53×53×134mm | 세운 원통의 보이는 표면에서 중심을 추정하고 높이의 95%를 노립니다. 접근·접촉 두 자세를 모두 계획할 수 있는지 미리 검사합니다. |
| 바세린 · 58×34×56mm | 작은 새 용기를 세워 정면이 보이게 놓고, 앞면에서 두께를 반영해 몸통 중간 높이(50%)를 잡습니다. |
| 에어팟 · 59×45×22mm | 눕혀 놓은 케이스의 윗면 높이가 맞는지 확인하고 윗면 근처(80%)를 노립니다. |
| 휴지 · 49×49×96mm | 거의 다 쓴 두루마리를 세워 원통 중심과 높이 80%를 사용합니다. 손가락 아래쪽이 너무 낮게 들어갔던 시험을 반영해 도구 목표를 3cm 높였습니다. |

집게가 물체 없이 끝까지 닫히면 열고 공간을 확보한 뒤 다시 인식해 한 번 더 시도합니다. 상승 전후 관절값도 기록하므로 인식 실패, 빈 집기, 상승 부족을 구별할 수 있습니다. [물체별 파지 설정](src/control_pkg/config/control.yaml) · [재시도 테스트](src/control_pkg/test/test_grasp_retry.py)

### 12월 3일 실물 왕복 두 회차

| Jetson에서 측정한 구간 | 시연 1 | 시연 2 |
| --- | ---: | ---: |
| 대기 출발 → 확인 위치에서 상자 판별 → A 정차 후 인식 자세 시작 | 135.0초 | 124.3초 |
| 인식 자세 시작 → 콜라 파지·상승 → CARGO 완료 | 26.8초 | 22.7초 |
| CARGO 완료 → 후진·주행 → 전달 도착 | 46.4초 | 52.4초 |
| 전달 도착 → 사용자 놓기 입력 → HOME 완료 | 19.8초 | 7.7초 |
| HOME 완료 → 대기 위치 복귀·IDLE | 35.1초 | 87.4초 |
| **전체** | **263.1초** | **294.5초** |

두 회차 모두 가장 긴 구간은 대기 출발부터 A 주차까지였습니다. 두 번째 시연은 이 구간에서 약 11초 빨랐지만 대기 복귀에 약 52초 더 걸렸습니다. 시간은 제어기 상태 전환 사이의 경과 시간이며, 전달 구간에는 사용자가 놓기 입력을 줄 때까지의 대기가 포함됩니다. 음성을 말하기 시작한 시점은 집계에서 제외했습니다. [구간별 원수치와 실행 ID](docs/measurements/data/2026-12-03/a_delivery_roundtrips.csv)

| 측정값 | 시연 1 | 시연 2 | 해석 |
| --- | ---: | ---: | --- |
| A 최종 접근 목표까지 남은 거리 | 0.62cm | 0.67cm | 바퀴 오도메트리가 계산한 **상대 목표** 오차입니다. 바닥 기준 절대 주차 정밀도는 이 수치로 알 수 없습니다. |
| 파지 후 상승 | 12.0cm | 11.7cm | 최대 상승 명령 15cm에 대해 관절 피드백으로 계산한 손끝 높이 변화입니다. |
| CARGO 후진 | 12.4cm | 12.2cm | 12cm 후진 명령에 대한 바퀴 오도메트리 측정값입니다. |
| 전달 위치 정차 오차 | 6.42cm | 6.00cm | 정차 후 지도상 추정 위치와 등록 전달점 사이의 평면 거리입니다. |
| 대기 위치 복귀 오차 | 7.59cm | 3.32cm | 같은 방식으로 계산한 등록 대기점까지의 거리입니다. |

### 촬영 후 바꾼 부분과 다음 실험

- **상자 앞에서 끊어 가던 구간.** 반복 실험에서 마커가 제시한 방향과 등록 주차 방향이 달라 짧은 회전·전진을 반복했습니다. 최신 A 접근은 등록된 방향을 이용해 정면 약 30cm 전방의 접근점을 정하고, 마커·등록점과 차체 전체의 이동 공간을 대조합니다. 직진할 공간이 있으면 연속 전진하고, 새 비용지도 두 장에서 계속 막히면 현재 위치에서 Nav2가 등록 A까지 경로를 다시 계산합니다. 선택적인 중간 접근점 실패도 최종 주차 경로로 이어질 수 있게 했습니다. [A 주차 경로 선택](tools/bringup/b_view_comparison.py) · [주행 제어](tools/bringup/pickup_control.py)
- **시간 단축 검증.** CARGO 후진도 12cm를 한 번의 목표로 수행하도록 연결했습니다. 12/3 정차 상태 네 건을 정적 가상 벽 지도에서 재현했을 때 세 건은 직진 후보, 한 건은 우회 후보였습니다. 위의 두 왕복 시간은 이 수정 **이전** 기록입니다. 먼저 확인 위치 출발 → A 인식·파지 → 후진 시험으로 이동이 끊기는 횟수를 확인하고, 같은 배치에서 전체 왕복 시간을 다시 측정해야 합니다. [네 상황의 재현 테스트](tools/bringup/test_pickup_localization.py) · [부분 시험과 전체 실행 명령](EATED_TERMINALS.md)
- **전달 방식과 재현 범위.** 캔을 쥔 CARGO 자세에서는 시야 가림이 남아 있습니다. 손바닥을 보인 횟수와 실제 놓기 횟수를 별도로 기록하고 B 버튼 전달과 비교할 예정입니다. A와 B 중 자유 선택하는 일반 모드는 각 상자의 실제 파지 자리에서 마커 기준을 따로 등록해야 합니다. A 왕복, B 파지, 네 물체별 파지는 각각 시험 조건이 다르므로 다음 검증은 동일한 출발 배치에서 A와 B를 번갈아 놓고 전달·복귀까지 반복하는 것입니다. [기준 등록 및 실행 절차](EATED_TERMINALS.md)

### 최종발표 슬라이드 구성 예시

| 슬라이드 | 전달할 내용 | 사용할 자료 |
| --- | --- | --- |
| 1. 과제와 완성 장면 | 한국어로 요청하면 로봇이 콜라를 찾아 가져오고 복귀합니다. | 두 번째 실물 영상 중 명령·집기·전달·복귀 장면, 위 시나리오 표 |
| 2. 시스템 구조 | 노트북은 음성을 처리하고, Jetson은 ROS 2로 비전·주행·팔을 조율합니다. | [실행 구성](EATED_TERMINALS.md) · [제어 상태 정의](src/control_pkg/control_pkg/task_state.py) |
| 3. 물체 좌표에서 파지까지 | 카메라 장착 보정, 물체별 파지점, 관절 피드백을 순서대로 보여줍니다. | [카메라 보정 시험](docs/measurements/accepted_calibration_test_2026-11-12.md) · [네 물체 프로필](src/control_pkg/config/control.yaml) |
| 4. 어떤 상자로 갈 것인가 | 연구실 지도 위 다섯 위치와, 콜라 검출 결과를 마커 23·24에 대응시키는 방식을 설명합니다. | [편집 지도](maps/lab_remap_01_edit.png) · [위치와 방향](maps/lab_remap_01_waypoints.yaml) · [마커 A](docs/measurements/EATED_ArUco_23_60mm_A4.pdf) · [마커 B](docs/measurements/EATED_ArUco_24_60mm_A4.pdf) |
| 5. 정밀 정차 문제와 검증 | 같은 정차에도 Nav2와 독립 라이다 대조의 결과가 달랐던 사례, 실제 파지까지의 연결을 보여줍니다. | [B 주차 시험 일지](docs/measurements/pickup_b_parking_2026-11-30.md) |
| 6. 결과와 한계 | 두 왕복 시간을 구간별 누적 막대로 그리고, 실제 전달 입력과 손바닥 가림, 최신 접근의 재검증 계획을 설명합니다. | [그래프용 CSV](docs/measurements/data/2026-12-03/a_delivery_roundtrips.csv) |

## 실행 방법

최종 시나리오는 Jetson에서 `./eateded`로 시작합니다. 대기 위치에서 음성 요청을 받으면 확인 위치에서 요청한 물체의 A/B 상자를 고르고 파지·전달 후 대기로 복귀합니다. 콜라·바세린·휴지·에어팟 요청을 지원하며, 전체 실물 왕복을 확인한 물체는 콜라입니다. 전체 실행 완료 후 노트북에서 `source ./voice_env.sh`와 `ROS_DOMAIN_ID=37 ros2 launch voice_command_pkg voice_command.launch.py`를 실행합니다. 현장에서 팔만 보여주는 `--stationary-pick`, 조이스틱으로 운전하는 촬영용 `--manual-demo`, 확인 위치부터 후진까지 검증하는 `--a-backup-trial --assume-observation`도 용도별로 분리했습니다. [모드별 준비와 명령](EATED_TERMINALS.md)

## 발표용 요약 · 2026-11-27

아래는 11월 27일 당시의 진행 기록입니다. 12월 3일 왕복 결과와 촬영 이후 변경 사항은 위 최종발표용 개발 결과에 정리했습니다.

별도로 시험하던 **자율주행과 자동 파지를 한 번의 작업 명령으로 연결**했습니다.
연구실에서 Jetson이 콜라 요청을 받은 뒤, 등록한 대기 위치에서 픽업 위치까지
자율주행하고 정차한 뒤 콜라를 집어 CARGO 자세에 도착했습니다. 시험 입력은
ROS 2 `fetch` 메시지였으며, 실물 결과의 검증 범위는 Jetson이 메시지를 받은 시점부터입니다.

### 마지막 푸시 이후 완료한 작업

| 작업 | 구현과 검증 결과 |
| --- | --- |
| 대기 위치 등록 | 정지 라이다를 기존 지도와 대조해 위치와 방향을 저장했습니다. 자동 실행 때 라이다로 대기 위치를 다시 확인한 뒤 AMCL을 초기화합니다. [기존 위치 파일](maps/lab_20261118_145438_waypoints.yaml) |
| 픽업 자율주행 | `eateded --auto-pickup`에서 팔·비전 기능과 Nav2를 함께 실행합니다. `fetch`를 받으면 픽업 목표로 이동하고, 도착·목표 오차·오도메트리 정차를 확인한 뒤 인식 자세로 넘어갑니다. [실행 방법](EATED_TERMINALS.md#대기-위치에서-픽업까지-자율주행) |
| 자동 파지 연결 | 정차 후 기존 YOLO·RGB-D 인식과 콜라 파지 프로필을 실행해 실물에서 파지와 CARGO 도착을 확인했습니다. 이 모드는 CARGO에서 기존 F710 수동 전달로 이어집니다. |
| 연구실 지도 재작성 | Cartographer로 새 지도를 따고 GIMP 수정본을 Nav2 가상 벽 마스크로 변환했습니다. 원본과 마스크는 **190×170격자, 5cm/격자**, 동일한 원점을 사용합니다. 반경 **28cm**를 반영해 주행 가능 영역이 이어지는지 확인했습니다. [새 지도](maps/lab_remap_01.yaml) · [가상 벽](maps/lab_remap_01_keepout.yaml) |
| 실행 안정화 | 대기 위치를 계산하는 동안에도 F710 메시지를 계속 읽도록 수정했습니다. Nav2 속도는 `twist_mux`를 거치고 주행 목표는 기존 Y 버튼·음성 `stop` 취소 경로에 등록됩니다. |

### 시험 수치와 해석

| 확인 항목 | 관측 결과 |
| --- | --- |
| 기존 지도 대기 위치 | `(x=0.6586m, y=-0.0793m, yaw=1.5°)`. 정지 스캔 178점의 세 탐색이 같은 후보로 수렴했습니다. 잘 맞은 라이다 끝점 75%의 평균 지도 벽 잔차는 약 27mm였습니다. |
| 명령 → 픽업 정차 | 기존 지도를 사용한 실물 시험에서 **약 47초**. 도착과 정차를 확인한 뒤 콜라 파지와 CARGO 도착을 마쳤습니다. |
| 픽업 정차 오차, 별도 성공 회차 | AMCL 기준 **5.1cm, 8.6°**. 이 배치에서도 콜라를 파지했습니다. 한 회차의 지도 기준 추정치입니다. |
| 새 지도 경로 사전 확인 | 최초 위치 후보로 Nav2에서 대기→픽업 **5.43m**, 픽업→전달 **2.48m** 경로 생성에 성공했습니다. 새 지도 실주행과 하중을 든 전달은 별도 검증 항목입니다. |

![연구실 새 지도에 가상 벽을 그린 수정본](maps/lab_remap_01_edit.png)

### 발표 슬라이드 구성 예시

| 장면 | 보여줄 내용 |
| --- | --- |
| 1. 목표와 시스템 | 노트북에서 작업을 요청하고 Jetson이 주행·인식·파지를 처리하는 구조. 아래 **시스템 구성** 그림을 사용합니다. |
| 2. 실물 시연 | 대기에서 출발 → 픽업 주행 → 정차 → 콜라 인식·파지 → CARGO 도착. 영상에서 `DRIVE_TO_PICKUP`이 `MOVE_TO_RECOGNITION`으로 바뀌는 순간을 표시합니다. |
| 3. 측정 결과 | 약 47초의 주행과 대표 정차 오차 5.1cm·8.6°를 표시합니다. 정차 위치와 방향의 오차가 상자 앞 작업에 어떻게 영향을 주는지 설명합니다. |
| 4. 지도 개선과 다음 단계 | 새 지도와 가상 벽 수정본을 보여주고, 픽업 정렬과 콜라를 든 전달 주행을 다음 검증으로 제시합니다. |

### 앞으로 진행할 작업

1. **새 지도에서 세 작업 위치를 확정합니다.** 대기·픽업·전달 자리의 위치와 방향을 RViz와 정지 라이다로 대조합니다. 픽업 자리는 콜라를 집을 수 있는 거리와 방향, 집고 돌아 나갈 공간을 함께 확보합니다.
2. **ArUco 정렬을 검증합니다.** 실제 파지 기준 자리에서 상자 앞 마커를 한 번 등록합니다. 이후 Nav2 도착 시 마커 전용 자세에서 위치와 방향을 읽고, 짧게 보정한 뒤 재촬영합니다. 오차가 허용 범위에 들어오면 기존 콜라 인식 자세로 이동합니다. 정렬 전후 오차, 시도 횟수, 마커가 가려졌을 때 정지 여부를 기록합니다.
3. **콜라를 든 채 전달 위치까지 주행합니다.** 먼저 빈 집게로 새 지도 두 구간의 출발·코너·정차를 확인한 뒤, 콜라를 집고 같은 흐름을 시험합니다. 픽업 자리의 회전 공간, 캔을 든 상태의 코너와 감속, 전달 위치 정차를 각각 확인합니다. 실패 시 정차 좌표와 Nav2 비용지도를 기록합니다.
4. **전달과 전체 시나리오를 반복 검증합니다.** 전달 위치에서 정차한 뒤 손바닥 2초와 F710 B로 각각 집게 열기와 HOME 복귀를 확인합니다. 이후 음성 요청부터 픽업·전달까지 여러 차례 실행해 소요 시간, 정차 오차, 파지·전달 성공 횟수를 남깁니다. 주행 중 F710 Y와 음성 `stop`도 각각 시험합니다.
5. **실물 기동을 점검합니다.** 충전된 배터리에서 OpenCR과 바퀴·팔 피드백이 유지되는지 확인하고, 지도·가상 벽·팔의 준비 상태를 확인한 뒤 시연합니다.

## 최근 개발 현황 · 2026-11-26

일반 `eateded`에 물체별 파지 프로필을 연결했습니다. 콜라·바세린·에어팟은
각각 한 번씩 실제 파지, 상승, 운반 자세, 놓기, HOME 복귀를 확인했습니다.
휴지는 낮은 파지점을 30mm 올리고 인식 유지 시간을 휴지만 0.5초로
조정한 뒤, 4회 중 2회 전체 흐름을 완료했습니다. 다른 2회는 인식 시간
초과와 접근 계획 실패였습니다. 휴지의 성공은 현재 배치에서 확인한
결과이며, 배치에 따른 인식·도달 안정성은 더 시험해야 합니다.

카메라는 콜라·바세린·에어팟 요청에 1280×720 입력을 사용하고, 휴지
요청에는 같은 카메라 영상으로 640×640 추론을 사용합니다. 물체별 인식
자세는 아직 공통값이며, 휴지부터 비교 시험할 예정입니다. 자세별 관절
명령각과 피드백각은 `ARM_ARRIVAL`로 기록합니다.
[11/26 실물 시험 상세](docs/measurements/grasp_profile_trials_2026-11-26.md) ·
[실행 방법](EATED_TERMINALS.md)

## 중간발표용 진행 현황 · 2026-11-19

**연구실 실물에서 픽업·전달 위치를 등록하고, 빈 집게로 두 목표에 자율주행 도착했습니다.** 전달은 출발 정렬과 Nav2 재기동 후 도착했고, 픽업 복귀는 진행 실패 후 마지막 구간을 다시 계획해 도착했습니다. 기본 Pick 흐름은 콜라 5회 중 4회 파지·전달·HOME 복귀를 마쳤습니다. 신규 형상 기반 시험에서는 캔을 잡았고, 상자에서 들어 올리는 단계가 남았습니다.

| 분야 | 구현 및 확인 결과 | 남은 검증 |
| --- | --- | --- |
| 음성 명령 | 노트북의 VAD → faster-whisper → 로컬 Ollama 분류 → ROS 2 명령 발행. 규칙으로 판단하는 정지 경로 적용 | 음성 명령부터 자율 이동·파지·전달까지 연속 시연 |
| RGB-D 좌표 | D435i 장착 TF v1 적용. 콜라 인식 3/3회. 깊이 픽셀 선택 및 촬영 시각 기준 TF 조회 개선 | 상자 높이 약 12mm 잔차와 물체별 좌표 오차 확인 |
| 매니퓰레이터 | 기존 방식 콜라 성공 4/5회. 모델 기반 캔 중심축, 손가락 접촉점, TCP, 접근·하강·상승 후보 구현 및 실물 단계 시험 | 팔 추종 오차와 상승 시작 시 목표 높이 하락 해결, 반복 성공률 측정 |
| 자율주행 | Cartographer 지도, AMCL 위치 추정, Nav2 경로와 GIMP 기반 가상 벽, F710 주차 위치 등록, 빈 집게 양방향 실물 시험 | 픽업 정차 재현성, 상자와의 파지 거리, 하중을 싣고 주행하는 시험 |
| 실행·관측 | SSH에서 `eateded`로 기본 실행, 노트북 RViz에서 DDS를 통해 지도·경로 표시 | 일반 작업 상태 머신에 픽업·전달 자율주행 연결 |

### 시스템 구성

```text
노트북 ─ 마이크 → VAD → STT → 로컬 LLM → /voice/robot_command
                                              │ 같은 ROS_DOMAIN_ID의 DDS
Jetson ────────────────────────────────────────┘
  ├─ 비전: D435i RGB-D → YOLO /find_object → base_link의 관측 좌표
  ├─ 팔: 제어 상태 머신 → MoveIt 2 / ros2_control → 팔과 그리퍼
  ├─ 전달: MediaPipe 손바닥 2초 또는 F710 B → 집게 열기 → HOME
  └─ 주행 시험: LDS-02 → Cartographer 지도 / AMCL → Nav2 → twist_mux → 바퀴
```

기본 물체 작업의 이동 단계는 F710 수동 주행입니다. 별도 `--auto-pickup` 모드는 대기 위치에서 픽업 위치까지 주행한 뒤 파지까지 이어집니다. 음성 노드와 상태 머신의 주행 통합 구상은 [프로젝트 설계와 개발 계획](docs/PROJECT_CONTEXT.md), 노트북 실행과 분류기 결과는 [음성 패키지 문서](src/voice_command_pkg/README.md)에 있습니다.

### 카메라 보정과 파지 개선

- **11/12 장착 보정** — ChArUco 자료와 RGB-D로 카메라의 장착 TF를 계산해 `end_effector_link → d435i_link`에 적용했습니다. RealSense 내부값은 공장값을 사용하고, 하드웨어와 MoveIt의 팔 받침 모델을 실측에 맞춰 +25mm로 맞췄습니다. 실물 콜라 인식은 3/3회였고, 80mm 상자의 계산 높이에는 약 12mm 잔차가 있었습니다. [채택 보정값과 검증](docs/measurements/accepted_calibration_test_2026-11-12.md)
- **11/17 반복 파지** — 기존 방식으로 콜라 5회 중 4회 파지·전달·HOME 복귀에 성공했습니다. 관절 피드백과 모델로 계산한 끝점은 접근 목표와 평균 11.47mm, 파지 목표와 평균 10.22mm 차이가 났습니다. 상승 후 평균 추종 오차는 어깨 +3.64°, 팔꿈치 +2.18°였습니다. [5회 시험 기록](docs/measurements/coke_pose_trials_2026-11-17.md)
- **11/18 좌표와 경로 개선** — RGB·깊이 영상의 촬영 시각 검증, 중복·오래된 표본 제외, 깊이 영상 시각의 TF 조회를 적용했습니다. 파지 실험에서는 관측 표면점, 캔 중심축, 손가락 접촉점, 모델 TCP와 MoveIt 도구 목표를 별도로 계산했습니다. 새 영상 20장 중 16장에서 캔 형상 품질 기준을 통과했습니다. 높이·좌우를 단계적으로 맞춘 뒤 집게의 파지 판정을 통과했으나 캔 밑면은 상자에 남았습니다. [파지 개선 설계와 실험](docs/measurements/grasp_algorithm_review_2026-11-17.md) · [실물 집기 기록](docs/measurements/data/2026-11-18/arm_lift_feedback/can_lift_readback.json)

| 11/18 상승 시험 | 계획한 이동량 | 관절 피드백과 모델로 계산한 집게 높이 변화 |
| --- | ---: | ---: |
| 캔을 잡은 상태 | +30mm | +1.9mm |
| 빈 집게 | +30mm | −4.7mm |

빈 집게 시험에서 새 궤적의 첫 목표가 직전 유지 목표보다 22.3mm 낮아졌습니다. 새 궤적을 당시 실제 관절값에서 시작했기 때문입니다. 30mm를 더한 최종 명령은 직전 유지 목표보다 7.7mm 높았습니다. 직전 명령을 이어서 시작하는 대안은 오프라인에서 목표 높이 +30mm를 재현했고 실물 검증이 남아 있습니다. 표의 높이는 관절 피드백에 순기구학을 적용해 계산했습니다. 두 실물 시험의 팔 시작 자세는 조금 달랐습니다. [상승 시험 비교](docs/measurements/data/2026-11-18/arm_lift_feedback/comparison.json) · [대안 계산](docs/measurements/data/2026-11-18/arm_lift_feedback/reference_replay.json)

![빈 집게 상승 시험의 목표 높이와 관절 피드백](docs/measurements/empty_arm_lift_20261118.png)

### 지도, 픽업·전달 위치와 자율주행

Cartographer로 연구실 원본 지도를 저장하고, GIMP에서 지정한 금지 구역을 별도 마스크로 만들었습니다. AMCL은 원본 지도를 사용하고, Nav2는 전역·지역 비용지도에 금지 구역과 경계 비용을 반영합니다. F710으로 실제 원하는 위치와 방향에 주차하고, 정차 상태·AMCL·별도 라이다 정합을 확인해 두 좌표를 저장했습니다. [연구실 지도](maps/lab_20261118_145438.yaml) · [금지 구역 마스크](maps/lab_20261118_145438_keepout.yaml) · [작업 위치 YAML](maps/lab_20261118_145438_waypoints.yaml)

| 위치 | 지도 x, y (m) | 지도 +X 기준 방향 | 등록 시 AMCL과 별도 라이다 정합의 위치 차이 |
| --- | --- | ---: | ---: |
| 픽업 | (3.315, 2.188) | 95.4° | 약 1.5cm |
| 전달 | (0.609, 0.190) | 138.0° | 약 2.6cm |

11/18에는 정면 0.50m와 좌회전 코너 경로 약 4.87m에 도착했습니다. 11/19에는 등록 위치를 사용해 빈 집게 양방향 주행을 시험했습니다. 등록 좌표 간 사전 계산 경로는 픽업 → 전달 4.90m, 전달 → 픽업 4.98m였습니다. 아래 수치는 실제 정차 시 AMCL 기준입니다. [11/18·11/19 주행 상세](src/eated_navigation/README.md) · [등록 좌표 간 사전 경로](docs/measurements/data/2026-11-19/navigation/route_review.json)

| 11/19 실물 시험 | 정차 위치 오차 | 정차 방향 오차 | 결과 |
| --- | ---: | ---: | --- |
| 픽업 주변 → 전달 | 6.7cm | 8.3° | 벽에서 약 25cm 벗어나고 방향을 맞춘 뒤 Nav2 재기동. 전달 주행 약 48초, 도착 후 정차 |
| 전달 → 픽업 | 6.0cm | 6.3° | 복귀 중 목표 약 34cm 앞에서 전진 진행 실패. 정차 후 약 0.41m 경로를 새로 계획하고 마지막 접근 약 13초 후 정차 |

픽업 최종 정차를 라이브 AMCL과 별도 라이다 정합으로 비교했습니다. 정합 좌표는 약 (3.36, 2.14)m, 방향 104.5°로, 픽업 목표와 약 7cm·9° 차이였습니다. 이 결과는 지도 기준 추정치입니다. 이번 시험의 전진 상한은 0.18m/s, 최대 바퀴 전진 명령은 0.13m/s였습니다. 가상 벽 부근과 도착 구간은 0.08m/s로 제한했습니다. 전역·지역 비용지도 차체 여유를 10mm에서 5mm로 줄이고 지역 비용지도는 2.5cm 격자로 시작했습니다. 원본 지도와 마스크는 5cm 격자이며 차체 모델 반경은 26cm입니다. [실행 파라미터](docs/measurements/data/2026-11-19/navigation/runtime_nav2.yaml) · [전달 도착 기록](docs/measurements/data/2026-11-19/navigation/delivery.json) · [픽업 재접근 기록](docs/measurements/data/2026-11-19/navigation/pickup.json)

![연구실 금지 구역, 전달 주행, 픽업 복귀와 재접근](docs/measurements/lab_roundtrip_20261119.png)

### 로봇에서 확인할 항목

- [ ] 직전 유지 목표와 상승 경로 사이의 연속성을 유지하고, 빈 집게의 30mm 상승량을 먼저 확인합니다.
- [ ] 콜라를 집고 캔 밑면이 지지면에서 실제로 떨어지는지 확인합니다. 이후 운반 자세에서 손바닥 인식과 F710 B 버튼 전달 동작을 각각 확인합니다.
- [ ] 등록된 두 목표를 빈 집게로 반복 주행하며 픽업 정차 거리·방향의 분산을 측정합니다. 픽업에서 상자에 접근하는 동작과 물체를 든 상태에서의 주행도 별도로 확인합니다.
- [ ] 검증한 주행과 팔 동작을 일반 작업 상태 머신에 연결해 음성부터 전달까지 종단간 실물 시험을 진행합니다.

## 로봇 본체 안내

아래는 노트북 브랜치에 함께 보관된 로봇 본체의 기존 구성과 수동 운반 절차입니다. Jetson 쪽 개발 이력과 실행 절차는 [Jetson 개발 브랜치](https://github.com/dino3725/2026project/tree/jetson/development)에서 확인할 수 있습니다.

ROS 2 Humble 기반의 TurtleBot3 + OpenMANIPULATOR-X 서비스 로봇 프로젝트입니다. Intel RealSense D435i의 RGB-D 영상과 YOLO를 이용해 물체를 찾고, MoveIt 2로 물체를 집은 뒤 사용자가 지정한 위치로 운반합니다.

현재 인식 대상은 다음 네 종류입니다.

- `airpod`
- `coke`
- `tissue`
- `vaseline`

## 주요 기능

- Logitech F710 조이스틱을 이용한 TurtleBot3 수동 주행
- 음성/LLM 결과를 `RobotCommand` 토픽으로 받아 목표 물체 설정
- 필요할 때만 YOLO 추론을 수행하는 `FindObject` Action Server
- RealSense RGB와 aligned depth를 이용한 물체의 3차원 좌표 계산
- `base_link` 좌표계로 변환된 물체 위치를 이용한 Pick 동작
- 물체 파지 후 CARGO 자세로 전환하고 배치 위치까지 수동 주행
- Y 버튼 비상 정지 및 X 버튼 HOME 복구
- Terminator 3×3 레이아웃을 이용한 9개 실행 터미널 준비

## 구성

```text
2026project/
├── src/
│   ├── control_pkg/       # 전체 작업 상태 머신과 Pick/Place 제어
│   ├── eated_interfaces/  # RobotCommand 메시지와 FindObject 액션
│   ├── joystick_pkg/      # TurtleBot3 수동 주행 및 버튼 입력
│   ├── vision_pkg/        # YOLO + RGB-D 물체 위치 추정
│   ├── eated_navigation/  # 지도, Nav2, 가상 벽, 주행 시험
│   └── voice_command_pkg/ # 노트북의 온디바이스 음성 처리
├── best.pt                # airpod/coke/tissue/vaseline YOLO 모델
├── eated                  # 9분할 Terminator 실행 명령
├── eateded                # SSH용 헤드리스 실행
├── maps/                  # 연구실 지도, 금지 구역, 작업 위치
├── eated_pane.sh          # 각 패널의 ROS 명령 준비
├── eated_hardware.sh      # 시리얼 그룹에서 하드웨어 실행
└── eated_terminator.conf  # Terminator 3×3 레이아웃
```

`build/`, `install/`, `log/`는 빌드 결과이므로 Git에 포함하지 않습니다.

## 개발 환경

- Ubuntu 22.04 / ROS 2 Humble
- NVIDIA Jetson Orin
- TurtleBot3 + OpenMANIPULATOR-X
- Intel RealSense D435i
- Logitech F710 (XInput 모드)
- MoveIt 2, `ros2_control`, RealSense ROS 2 wrapper
- Python 3.10, OpenCV, Ultralytics YOLO
- Jetson 환경과 호환되는 CUDA PyTorch/torchvision

추가로 다음 ROS 패키지가 설치되어 있어야 합니다.

- `turtlebot3_manipulation_bringup`
- `turtlebot3_manipulation_moveit_config`
- `realsense2_camera`
- `joy`

## 내려받기 및 빌드

이 프로젝트의 실행 파일에는 현재 로봇 PC의 경로가 반영되어 있으므로 `/home/fcsl/2026project`에 클론하는 것을 기준으로 합니다.

```bash
cd /home/fcsl
git clone --branch jetson/development https://github.com/dino3725/2026project.git
cd /home/fcsl/2026project

sudo apt install python3-colcon-common-extensions python3-rosdep2 python3-pip python3.10-venv python3-cffi \
  ros-humble-turtlebot3-manipulation-bringup ros-humble-turtlebot3-manipulation-moveit-config \
  ros-humble-realsense2-camera ros-humble-moveit ros-humble-joy \
  ros-humble-ld08-driver ros-humble-turtlebot3-manipulation-hardware \
  nvidia-jetpack-runtime cuda-cupti-12-6
sudo usermod -aG dialout "$USER"  # 라이다와 OpenCR 시리얼 포트 접근
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-skip voice_command_pkg
source install/setup.bash
```

JetPack 6.2.3 / CUDA 12.6에서는 다음과 같이 프로젝트 전용 Python 패키지를 설치합니다.

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install --no-deps torch==2.8.0 torchvision==0.23.0 \
  --index-url https://pypi.jetson-ai-lab.io/jp6/cu126
.venv/bin/python -m pip install 'numpy<2' 'opencv-python<4.9' ultralytics
```

`eated`의 각 패널은 이 가상환경의 패키지 경로를 자동으로 사용합니다. 패널 밖에서 Vision을 직접 실행할 때는 `export PYTHONPATH="$PWD/.venv/lib/python3.10/site-packages:${PYTHONPATH:-}"`를 먼저 실행합니다. 다른 JetPack 버전에서는 호환되는 PyTorch 빌드를 확인해야 합니다.

## SSH에서 실행하고 노트북 RViz로 보기

로봇을 등록된 대기 위치와 방향에 놓고 Jetson에서 음성 요청을 받는 자율주행 왕복을 시작합니다. `--dry-run`으로 순서를 먼저 볼 수 있습니다.

```bash
cd ~/2026project
./eateded --dry-run
./eateded
```

노트북에서 지도와 주행을 보려면 같은 Wi-Fi에서 ROS 2 Humble을 사용하고, 활성화된 Jetson Nav2와 ROS 도메인을 맞춥니다. 아래의 `jetson.local`은 실제 Jetson 호스트 이름 또는 Wi-Fi IP로 바꿉니다.

```bash
scp fcsl@jetson.local:/home/fcsl/2026project/docs/measurements/data/2026-11-19/navigation/roundtrip.rviz ~/eated-roundtrip.rviz
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=37 ROS_LOCALHOST_ONLY=0 rviz2 -d ~/eated-roundtrip.rviz
```

Nav2의 지도, 비용지도, 로봇 위치와 계획 경로는 해당 노드가 활성화돼 있을 때 표시됩니다. 지도 생성·Nav2 준비 명령은 [주행 패키지 README](src/eated_navigation/README.md)에 있습니다.

## 9분할 실행 화면 설치

```bash
sudo apt install terminator
chmod +x /home/fcsl/2026project/eated /home/fcsl/2026project/eated_pane.sh /home/fcsl/2026project/eated_hardware.sh
mkdir -p /home/fcsl/.local/bin
ln -sf /home/fcsl/2026project/eated /home/fcsl/.local/bin/eated
```

`~/.local/bin`이 PATH에 없다면 다음 줄을 `~/.bashrc`에 추가합니다.

```bash
export PATH="$HOME/.local/bin:$PATH"
```

그래픽 터미널에서 아래 명령을 실행합니다.

```bash
eated
```

Terminator에 9개 패널이 열리고 각 명령이 입력된 상태로 대기합니다. 명령은 자동 실행되지 않으며, 로봇 상태를 확인하면서 각 패널에서 Enter를 눌러야 합니다.

| 번호 | 역할 | 실행 시점 |
|---:|---|---|
| 1 | TurtleBot3 + OpenMANIPULATOR 하드웨어 Bringup | 가장 먼저 실행하고 controller 활성화 대기 |
| 2 | MoveIt `move_group` | 1번 준비 완료 후 |
| 3 | RealSense D435i | 카메라 연결 확인 후 |
| 4 | Vision Node 2 | 3번 RGB/depth 토픽 확인 후 |
| 5 | `joy_node` | F710을 XInput 모드로 연결한 후 |
| 6 | Joystick Control | 5번 `/joy` 토픽 확인 후 |
| 7 | Control Node | 로봇 주변을 비운 후 실행 |
| 8 | `/voice/robot_command` 구독 메시지 표시 | 다른 PC의 발행 전 실행 가능 |
| 9 | Control 상태 모니터 | 필요할 때 실행 |

> 8번 패널은 토픽을 발행하지 않고 수신한 메시지를 계속 표시합니다. 다른 PC에서 발행할 때 두 PC의 `ROS_DOMAIN_ID`를 동일하게 설정하세요. Control Node는 시작할 때 매니퓰레이터를 HOME 자세로 움직이므로, 실제 명령 발행은 7번 로그에 `Startup complete: joystick drive enabled`가 출력된 뒤에 하세요.

## 기본 동작 순서

1. 패널 1~7을 순서대로 실행합니다.
2. 패널 8에서 토픽 구독을 시작하고 Control Node가 `IDLE`인지 확인합니다.
3. 다른 PC에서 동일한 `ROS_DOMAIN_ID`로 `/voice/robot_command` 명령을 발행합니다.
4. 유효한 fetch 명령을 받으면 바로 인식 자세 이동 → YOLO 탐지 → Pick → CARGO 자세가 순서대로 수행됩니다.
5. 상태가 `DRIVE_TO_PLACE`가 되면 배치 위치까지 수동 주행합니다.
6. D435i 카메라에 손바닥을 연속 2초 펼쳐 보이면 로봇이 정지하고, 현재 CARGO 자세에서 그리퍼를 연 뒤 HOME으로 복귀합니다.

작업 중 일반 오류가 발생하면 Control Node가 팔을 HOME으로 복귀시킵니다. HOME 복귀도 실패하면 `ERROR` 상태에 머무르며 X 버튼으로 재시도할 수 있습니다. Y 버튼 또는 음성 `stop`은 비상 정지로 처리하며 자동 HOME 복귀를 시작하지 않습니다.

F710 XInput 버튼 역할은 다음과 같습니다.

| 버튼 | 기능 |
|---|---|
| A | `IDLE` 상태에서 마지막으로 요청한 물체 인식/Pick 다시 시작 |
| B | `DRIVE_TO_PLACE`에서 집게 열기 후 HOME 복귀. 손바닥 2초 신호와 같은 동작 |
| X | `ERROR` 상태에서 매니퓰레이터 HOME 복구 |
| Y | 모든 진행 동작 비상 정지 및 조이스틱 주행 권한 복구 |

## 명령 토픽 직접 보내기

Control Node가 `IDLE`인 상태에서 실행합니다.

```bash
source /opt/ros/humble/setup.bash
source /home/fcsl/2026project/install/setup.bash

ros2 topic pub --once /voice/robot_command \
  eated_interfaces/msg/RobotCommand \
  "{action: fetch, target_class: airpod, transcript: '에어팟 가져다줘'}"
```

`target_class`는 `airpod`, `coke`, `tissue`, `vaseline` 중 하나여야 합니다.

노트북의 `local-voice-robot-command` 저장소 `ros2-command-integration` 브랜치는
같은 `/voice/robot_command` 토픽에 `eated_interfaces/msg/RobotCommand`를
발행합니다. 현재 저장소에서는 [`voice_command_pkg`](src/voice_command_pkg/README.md)로 실행할 수 있습니다. `fetch`는 목표 물체를 설정하고, `stop`(빈 `target_class`)은 진행 중인
동작을 취소하고 로봇을 `ERROR` 상태로 전환합니다. Control Node가 `IDLE`일 때
`fetch`를 보내면 `/control/command_status`에서 수락 여부를 확인할 수 있습니다.

## Vision 단독 확인

RealSense와 Vision Node를 실행한 후 다음 액션으로 물체 좌표를 확인할 수 있습니다.

```bash
ros2 action send_goal /find_object \
  eated_interfaces/action/FindObject \
  "{target_class: coke}" --feedback
```

성공하면 결과의 `x`, `y`, `z`는 `frame_id: base_link` 기준의 미터 단위 좌표입니다. 첫 추론에서는 CUDA backend 초기화 때문에 시간이 더 걸릴 수 있으며, 초기화가 끝난 뒤 인식 timeout이 시작됩니다.

## 주요 설정

- Control/Pick 설정: `src/control_pkg/config/control.yaml`
- Vision 설정: `src/vision_pkg/config/vision2.yaml`
- 카메라 장착 TF: `src/vision_pkg/config/camera_mount.yaml`
- 조이스틱 주행 속도: `src/joystick_pkg/joystick_pkg/total_control.py`

현재 Pick 설정은 실제 로봇 기준의 초기값입니다.

- PREGRASP: 검출 위치 위 5 cm
- RETREAT: 파지 직후 실제 툴 위치에서 `base_link` Z 방향으로 최대 15 cm의 직선 경로를 계산하고, MoveIt이 만든 구간만 상승한 뒤 CARGO로 이동
- Pick 목표점: 검출 위치에서 `base_link` +X 방향으로 2 cm 보정
- MoveIt 속도/가속도 배율: 0.10
- RETREAT 직선 경로의 보간 간격: 5 mm (`retreat_cartesian_step_m`)
- 그리퍼 파지 판정: 닫힘 중 stall이 발생하고 관절 위치가 임계값 이상일 때 성공

카메라 장착 위치나 그리퍼 중심이 바뀌면 `pick_calibration_xyz_m`, 카메라 mount TF, 접근/상승 offset을 반드시 다시 실측 보정해야 합니다.

## 손바닥으로 물체 놓기

Vision Node 2와 함께 실행되는 Google MediaPipe Hands 노드가 D435i RGB 영상을
읽습니다. `DRIVE_TO_PLACE` 상태에서만 손바닥을 검사하고, 손가락 네 개가 펼쳐진
상태가 연속 2초 유지되면 `/vision/open_palm` 신호로 그리퍼를 엽니다. 손이
사라지거나 카메라 프레임이 끊기면 시간 계산을 다시 시작합니다. 손 인식 상태는
Vision CV 창에 표시되고, 그리퍼를 열 때까지 남은 시간도 표시됩니다.

Jetson의 작업 공간 가상환경에 MediaPipe가 없다면 다음 명령으로 설치합니다.

```bash
cd /home/fcsl/2026project
.venv/bin/python -m pip install --no-deps \
  mediapipe==0.10.18 absl-py==2.3.1 flatbuffers==25.2.10 protobuf==4.25.8
```

이 작업 공간에서는 위 패키지를 설치하고 MediaPipe Hands 초기화를 확인했습니다.
Vision Node 2, Control Node, Joystick Control을 재시작해야 새 동작이 적용됩니다.

## 안전 주의사항

- 실제 로봇을 움직이기 전에 주변 사람과 장애물을 치웁니다.
- 처음 시험할 때는 낮은 속도를 유지하고 언제든 Y 버튼을 누를 수 있게 합니다.
- Y 비상 정지 후에는 X 버튼으로 HOME 복구가 끝나야 정상 작업을 다시 시작할 수 있습니다.
- 비상 정지는 소프트웨어 정지 기능입니다. 하드웨어 전원 차단 장치를 대체하지 않습니다.
