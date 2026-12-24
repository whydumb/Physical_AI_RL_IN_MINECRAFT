# Modrinth 등록용 문구

- **이름**: G1 Balance
- **주소(slug)**: g1-balance
- **요약**: A physics-simulated Unitree G1 humanoid that keeps its balance when you push it. / 밀어도 쓰러지지 않는 물리 기반 Unitree G1 휴머노이드
- **카테고리**: Technology, Utility
- **환경**: Client 필수, Server 불필요
- **로더 / 게임 버전**: NeoForge / 26.3
- **라이선스**: MIT (Unitree 모델·메쉬·정책 가중치는 BSD-3-Clause, THIRD_PARTY_LICENSES.md 참고)
- **소스**: https://github.com/whydumb/Physical_AI_RL_IN_MINECRAFT
- **파일**: `mod/build/libs/g1balance-0.3.0.jar`
- **갤러리**: `docs/images/standing.png`, `docs/images/after_push.png`

## 설명 (본문)

Spawn a **Unitree G1 humanoid robot** in your world, simulated with real rigid-body physics, and try to push it over.

- `policy` mode runs Unitree's open-source pretrained locomotion policy (LSTM) in Java: it steps to recover from pushes up to ~300 N.
- `stance` mode is a classical ankle-strategy controller, no learning.
- The robot collides with blocks around it, so it can stand on any terrain you build.
- Players can bump into it: sprint straight into the robot and it gets knocked back.

**Commands**
- `/g1 spawn [policy|stance|hold|off]`: place a G1 where you look
- `/g1 push <newtons> [forward|back|left|right]` or the **G** key: push it
- `/g1 walk <forward m/s> [<left m/s> <turn rad/s>]`, `/g1 stop`: walk in place or move (policy mode)
- `/g1 mode <mode>`, `/g1 status`, `/g1 clear`

Client-side only: the physics runs on your computer, so other players on a server won't see the robot.

Robot model, meshes and policy weights: [unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym) (BSD-3-Clause, © Unitree Robotics). Physics: [ode4j](https://github.com/tzaeschke/ode4j). This mod is not affiliated with or endorsed by Unitree Robotics.

## 변경 내역 (0.3.0)

- Players now collide with the G1: walk or sprint into the robot to shove it. The robot does not block or push players.
- Minecraft 26.3 / NeoForge 26.3.

## 변경 내역 (0.2.0)

- First release. Minecraft 26.3 / NeoForge 26.3.
