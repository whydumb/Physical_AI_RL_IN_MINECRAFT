# G1 balance experiments

[Back to the mod](../../README.md) · [Commands](#commands) · [Run the tests](#run-the-tests) · [Original Korean README](README.ko.md)

How much force can a simulated Unitree G1 withstand? The answer depends on which foot is on the ground when the push arrives.

## Same push, different controllers

Both robots receive a **150 N backward push for 0.10 s**. The walking policy takes a step. The ankle controller keeps both feet in place and tips over.

![In-game comparison of the walking policy on the left and ankle controller on the right.](../images/g1-push.gif)

| Mode | How it balances |
| --- | --- |
| `policy` | Unitree’s pretrained LSTM walking policy steps in place and moves a foot to catch a fall. This is the default. |
| `stance` | A feedback controller adjusts the ankles in response to pelvis tilt and angular velocity. |
| `hold` | The motors track a fixed pose without balance feedback. |
| `off` | The leg motors apply no control torque. |

## Push recovery

We applied a horizontal force at the pelvis for 0.10 s, then observed the robot for 10 s. For each force and direction, we tried **40 start times** across the 0.8 s gait cycle. These are the largest tested forces that each controller handled at all 40 start times.

| Controller | Forward | Backward | Sideways |
| --- | ---: | ---: | ---: |
| Walking policy | 325 N | 375 N | 200 N |
| Ankle controller | 50 N | 100 N | 100 N |

The `hold` and `off` modes fall even without a push.

At **400 N backward**, the walking policy recovered in **35 of 40** trials. All five falls occurred when the push started between 3.40 and 3.48 s. Moving the start time to 3.38 or 3.50 s changed the outcome.

![Walking policy recovery across 40 gait phases at each force, split by direction.](push-sweep.svg)

[Push data](../data/push_sweep.csv) · [Detailed test method and results](#measurement-method)

## Player collisions

The [sprint clip](../images/g1-body-check.gif) uses a scripted player in a Minecraft client. The player moves 0.28 blocks per tick for 12 ticks. The mod uses the player’s moving collision box to push the G1. The capture uses no push command.

For the separate physics benchmark, a 0.6 × 0.6 × 1.8 m box approaches the robot from three directions. Its front face starts 0.6 m from the pelvis and moves 0.1 m past the starting position of the pelvis. The box follows its prescribed path even on contact, so the robot cannot slow it down.

Each entry counts how often the walking policy recovered out of 40 trials.

| Approach | 0.5 m/s | 1.0 m/s | 1.3 m/s | 2.0 m/s | 3.0 m/s | 4.3 m/s | 5.6 m/s |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Front | 40 | 40 | 40 | 35 | 7 | 0 | 0 |
| Rear | 40 | 40 | 40 | 0 | 0 | 0 | 0 |
| Side | 40 | 29 | 19 | 11 | 0 | 0 | 0 |

At walking speed (4.3 m/s) and sprint speed (5.6 m/s), every trial ended in a fall. At crouch speed (1.3 m/s), a side impact still knocked the G1 over in 21 of 40 trials. The ankle controller fell even at the lowest tested speed of 0.5 m/s.

![Walking policy recovery by approach speed and gait phase when the box starts moving.](collision-sweep.svg)

[Collision data](../data/collide_sweep.csv) · The shared CSV column `force_n` stores speed in m/s for this test. The direction labels follow the row order in the table above.

## Restoring motor control

The [recovery clip](../images/g1-recovery.gif) compares two separate in-game runs. Each started with 30 ticks of walking in place. We switched from `policy` to `off` and restored `policy` after 7 ticks (0.35 s) or 9 ticks (0.45 s). The first robot stood up from a deep crouch and stayed upright. The second rose briefly, then fell.

These are two recorded examples. The mod has no dedicated routine for getting up from a fully prone position.

## Measurement method

- **Timing.** The benchmark starts the push or the moving box between 3.00 and 3.78 s in 0.02 s increments. Gait phase is the fraction of the 0.8 s cycle elapsed at that instant. In a collision trial, actual contact occurs later.
- **Fall.** The pelvis drops below 0.45 m relative to the lowest foot reference point, or the torso tilts more than 60° from vertical.
- **Recovery.** The robot stays upright and its average horizontal speed over each remaining 0.8 s window stays below 0.1 m/s. It can recover several meters away from its starting point.
- **Scope.** The CSVs contain 1,800 push trials and 1,200 collision trials across both controllers. They use flat ground in the standalone ODE physics core with a friction coefficient of 1.0. The GIFs are separate Minecraft captures. These measurements describe the simulation only.

### How the mod works

The mod loads Unitree’s [12-joint G1 model](../../core/src/main/resources/g1/g1_12dof.xml) into [ode4j](https://github.com/tzaeschke/ode4j). Each Minecraft tick updates nearby block and player collision boxes and runs 25 physics steps of 2 ms each. The walking policy sets target joint angles at 50 Hz. Proportional–derivative control produces torques at 500 Hz. The renderer interpolates the poses of the 13 rigid bodies between ticks.

The project runs [Unitree’s pretrained policy](https://github.com/unitreerobotics/unitree_rl_gym) in Java. Training a new policy is tracked in [issue #9](https://github.com/whydumb/Physical_AI_RL_IN_MINECRAFT/issues/9).

Only the legs are actuated. The waist and arms remain fixed to the torso. The simulation runs locally, so other players cannot see the robot. It does not interact with mobs. Slopes and stairs remain untested.

## Commands

| Input | Action |
| --- | --- |
| `/g1 spawn [policy\|stance\|hold\|off]` | Spawn a G1 on the targeted surface. Up to eight robots can be active. |
| <kbd>G</kbd> | Push the nearest G1 within eight blocks in the direction you face. |
| `/g1 push <N> [forward\|back\|left\|right]` | Push every G1 for 0.1 s relative to your view. The force range is 0–2,000 N. |
| `/g1 mode <mode>` | Switch all robots to the chosen controller. |
| `/g1 walk <forward> [<left> <turn>]` | Set forward and lateral speeds in m/s and turn rate in rad/s for the walking policy. |
| `/g1 stop` | Resume stepping in place. |
| `/g1 status` | Show each robot’s position, pelvis height and balance state. |
| `/g1 clear` | Remove all robots. |

## Run the tests

From the repository root, use JDK 21 or newer. Gradle provisions JDK 25 for Minecraft. On Windows, use `gradlew.bat` in place of `./gradlew`.

| Command | What it runs |
| --- | --- |
| `./gradlew :core:test` | Physics and policy tests without Minecraft |
| `./gradlew :core:pushBench --args="--single"` | One start time per push condition |
| `./gradlew :core:pushBench` | Full push sweep across 40 start times |
| `./gradlew :core:pushBench --args="--collide"` | Full player collision sweep |
| `./gradlew :mod:runClient` | Development client |
| `./gradlew :mod:runSelfTest` | Flat-world test with two robots, a 150 N push and [before](../images/standing.png) and [after](../images/after_push.png) screenshots |
| `./gradlew :mod:build` | Build the mod JAR in `mod/build/libs/` |

The standard self-test captures the two screenshots. The sprint and motor timing clips used a separate recording setup.

[Source code](../../core/src/main/java/com/whydumb/g1/core/) · [Third-party licenses](../../THIRD_PARTY_LICENSES.md) · [Original analysis in Korean](../push_recovery.md)
