# Third-party materials and licenses

The code in this repository is available under the [MIT License](LICENSE).

## Unitree Robotics

The following files come from [unitreerobotics/unitree_rl_gym](https://github.com/unitreerobotics/unitree_rl_gym) under the BSD 3-Clause license. The [full license text](core/src/main/resources/g1/LICENSE-unitree.txt) is included in the mod JAR.

> Copyright (c) 2016-2023 HangZhou YuShu TECHNOLOGY CO.,LTD. ("Unitree Robotics"). All rights reserved.

| Material | Upstream location | Use in this project |
| --- | --- | --- |
| G1 model with 12 degrees of freedom | `resources/robots/g1_description/g1_12dof.xml` | [Original model](core/src/main/resources/g1/g1_12dof.xml), unchanged |
| G1 meshes | `resources/robots/g1_description/meshes/` | [STL meshes](mod/src/main/resources/assets/g1balance/g1/meshes/) with triangle counts reduced using [decimate_stl.py](tools/decimate_stl.py) |
| Pretrained locomotion policy | `deploy/pre_train/g1/motion.pt` | Weights extracted to `core/src/main/resources/g1/policy.bin` for Java inference |
| Policy observations, PD gains and default pose | `g1.yaml` and `deploy_mujoco.py` under `deploy/deploy_mujoco/` | [G1Config.java](core/src/main/java/com/whydumb/g1/core/G1Config.java) and [PolicyController.java](core/src/main/java/com/whydumb/g1/core/PolicyController.java) |

## ode4j

[ode4j](https://github.com/tzaeschke/ode4j), the Java port of the Open Dynamics Engine, is available under LGPL 2.1 or later, or the BSD 3-Clause license. The mod bundles the unmodified Maven dependency `org.ode4j:core:0.5.4` using Jar-in-Jar.
