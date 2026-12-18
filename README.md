# Physical AI RL in Minecraft — G1이 쓰러지지 않게

마인크래프트 안에 **Unitree G1 휴머노이드**를 물리로 세우고, 밀어도 **쓰러지지 않게 균형을 잡는** NeoForge 모드입니다.

| 서 있을 때 | 뒤로 150N 밀고 2초 뒤 |
|---|---|
| ![서 있는 G1 두 대](docs/images/standing.png) | ![왼쪽 policy는 서 있고 오른쪽 stance는 넘어짐](docs/images/after_push.png) |

왼쪽은 Unitree 사전학습 정책(`policy`), 오른쪽은 고전 제어(`stance`)입니다. 위 사진은 `./gradlew :mod:runSelfTest`가 실제 게임에서 찍은 것입니다.

## 어떻게 동작하나

```
마인크래프트 틱(20Hz) ─┬─ 로봇 주변 블록 → 충돌 상자 (ODE)
                       └─ 물리 25스텝 (2ms × 25 = 0.05초)
                            ├─ 균형 제어기: 50Hz로 목표 관절각 → 500Hz PD 토크
                            └─ ODE 강체 13개 + 다리 관절 12개 + 발바닥 접촉
그리기(매 프레임) ─ Unitree G1 메쉬를 몸마다 링크 위치로 옮겨 그림
```

- **물리**: [ode4j](https://github.com/tzaeschke/ode4j)(ODE의 Java 포트). Unitree가 배포한 MuJoCo 모델(`g1_12dof.xml`)을 그대로 읽어 질량·관성·관절 한계·모터 토크 한계·발바닥 접촉점을 맞췄습니다.
- **균형 제어 4가지** (`/g1 mode`로 바꿈)

| 모드 | 내용 |
|---|---|
| `policy` (기본) | Unitree [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym)이 공개한 G1 사전학습 정책(LSTM)을 Java로 옮긴 것. 제자리걸음을 하며 균형을 잡고, 밀리면 발을 내디뎌 버팁니다. |
| `stance` | 고전 제어. 기본 자세를 단단히 붙잡고 골반 기울기에 따라 발목 각도를 고칩니다 (발목 전략). 학습 없음. |
| `hold` | 자세만 붙잡기 (비교용, 균형 제어 없음) |
| `off` | 힘 빼기 |

## 얼마나 버티나 (0.1초 동안 몸통을 밀었을 때)

`./gradlew :core:pushBench`로 재현할 수 있습니다. 평평한 바닥, 3초 서 있다가 밀고 5초 지켜봄.

| 모드 | 앞으로 | 뒤로 | 옆으로 |
|---|---|---|---|
| `policy` | 300N까지 버팀 (400N 넘어짐) | 400N까지 버팀 | 200N까지 버팀 (300N 넘어짐) |
| `stance` | 50N까지 버팀 | 100N까지 버팀 | 100N까지 버팀 |
| `hold`, `off` | 밀지 않아도 넘어짐 | | |

`policy`는 같은 정책을 MuJoCo에서 돌린 결과(Unitree 원래 시뮬레이터)와 앞·뒤·옆 모두 같은 지점에서 넘어졌습니다. 즉 ODE로 옮겨도 정책이 그대로 통했습니다.

## 실행

필요한 것: Java 21 이상의 **JDK**. 마인크래프트 26.3에 필요한 JDK 25는 Gradle이 자동으로 받습니다.

```bash
./gradlew :core:test            # 물리·정책 테스트 (마인크래프트 없이)
./gradlew :core:pushBench       # 위 밀기 표 출력
./gradlew :mod:runClient        # 개발용 마인크래프트 실행
./gradlew :mod:runSelfTest      # 평지 월드를 만들어 G1을 세우고 밀어 본 뒤 스크린샷을 남기고 끔
./gradlew :mod:build            # 배포용 jar: mod/build/libs/g1balance-0.2.0.jar
```

마인크래프트 **26.3 + NeoForge 26.3** 용 클라이언트 모드입니다 (싱글플레이에서 씀). 만든 jar를 `mods` 폴더에 넣으면 됩니다. 26.3의 OpenGL·Vulkan 백엔드 둘 다에서 그려지며, 위 사진은 Vulkan으로 찍혔습니다.

## 게임 안 명령

| 명령 | 하는 일 |
|---|---|
| `/g1 spawn [policy\|stance\|hold\|off]` | 바라보는 바닥에 G1을 세움 (최대 8대) |
| `/g1 push <N> [forward\|back\|left\|right]` | 모든 G1을 바라보는 방향 기준으로 N뉴턴, 0.1초 밂 |
| **G 키** | 가장 가까운 G1을 바라보는 방향으로 150N 밂 |
| `/g1 mode <모드>` | 균형 제어 바꾸기 |
| `/g1 walk <앞 m/s> [<왼쪽 m/s> <회전 rad/s>]` | `policy` 모드에서 걷게 함 |
| `/g1 stop` | 걷기 멈춤 (제자리 균형) |
| `/g1 status` | 높이·위치·서 있는지 |
| `/g1 clear` | 모두 없앰 |

## 폴더

| 경로 | 내용 |
|---|---|
| `core/` | 마인크래프트와 무관한 물리·균형 제어 (ODE, MJCF 로더, LSTM 정책, 제어기, 테스트, 밀기 벤치) |
| `mod/` | NeoForge 모드: 틱마다 물리 진행, 블록을 충돌 상자로, 메쉬 그리기, 명령·키 |
| `tools/` | 정책 가중치 뽑기(`extract_torchscript_weights.py`, torch 없이), 묶기(`pack_policy.py`), 메쉬 줄이기(`decimate_stl.py`) |

## 한계

- 다리 12관절만 움직입니다. 팔과 허리는 Unitree 12자유도 모델처럼 몸통에 고정돼 있습니다.
- 시뮬레이션 전용입니다. 실제 G1 로봇에는 연결하지 않습니다.
- 물리는 플레이어 컴퓨터(클라이언트)에서 돌아서, 멀티플레이에서는 다른 사람에게 보이지 않습니다.
- 로봇은 주변 블록과만 부딪히고 몹·플레이어와는 부딪히지 않습니다.
- 계단이나 경사에서는 따로 시험하지 않았습니다. 정책은 평지에서 학습된 것입니다.

## 예전 버전

URDF·VMD 모션 기반의 예전 모드(KAIMyEntity, NeoForge 1.21)는 `main` 브랜치 기록에 남아 있습니다.

외부 자료와 라이선스는 [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md)를 보세요.
