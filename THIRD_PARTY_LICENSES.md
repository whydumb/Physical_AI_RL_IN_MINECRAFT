# 외부 자료와 라이선스

이 저장소의 코드는 MIT 라이선스(LICENSE)입니다. 다음 외부 자료를 가져다 썼습니다.

| 자료 | 출처 | 라이선스 | 이 저장소에서 |
|---|---|---|---|
| Unitree G1 12자유도 모델 (`g1_12dof.xml`) | [unitreerobotics/unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym) `resources/robots/g1_description` | BSD 3-Clause | `core/src/main/resources/g1/g1_12dof.xml` (원본 그대로) |
| Unitree G1 메쉬 (STL) | 같은 곳 `meshes/` | BSD 3-Clause | `mod/src/main/resources/assets/g1balance/g1/meshes/` (`tools/decimate_stl.py`로 삼각형 수를 줄임) |
| G1 사전학습 보행 정책 (`motion.pt`) | 같은 저장소 `deploy/pre_train/g1/motion.pt` | BSD 3-Clause | 가중치만 뽑아 `core/src/main/resources/g1/policy.bin`으로 저장, Java로 추론 |
| 정책 관측·PD 이득·기본 자세 값 | 같은 저장소 `deploy/deploy_mujoco/` (`g1.yaml`, `deploy_mujoco.py`) | BSD 3-Clause | `G1Config.java`, `PolicyController.java` |
| ode4j (ODE 물리 엔진 Java 포트) | [tzaeschke/ode4j](https://github.com/tzaeschke/ode4j), Maven `org.ode4j:core:0.5.4` | LGPL 2.1 이상 또는 BSD 3-Clause (선택) | 수정 없이 의존성으로 사용, 모드 jar 안에 Jar-in-Jar로 포함 |

Unitree 자료의 BSD 3-Clause 전문은 `core/src/main/resources/g1/LICENSE-unitree.txt`에 있으며 모드 jar에도 함께 들어갑니다.

> Copyright (c) 2016-2023 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics"). All rights reserved.
