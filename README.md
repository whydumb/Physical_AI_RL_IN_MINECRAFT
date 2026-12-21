![Just a nudge. Steve delivers a spinning back kick to a Unitree G1.](docs/images/steve-g1.jpg)

# G1 Balance for Minecraft

Spawn a **Unitree G1** on a grass block and try to knock it over. This client-side NeoForge mod runs Unitree’s pretrained walking policy in Java and simulates the robot’s balance at 500 Hz.

## All it takes is a running start

The G1 can step back to catch itself after a push. Here a player runs straight into it at **5.6 blocks per second**. The robot tumbles more than four blocks.

![Side view of a player in an orange racing suit sprinting into the G1 and knocking it backwards across the grass.](docs/images/g1-body-check.gif)

## Can it get back up?

In two separate trials, we cut power to the legs and let the G1 buckle. With control back after **0.35 seconds**, it stood up and stayed upright. After **0.45 seconds**, it sprang up and fell again.

![Two Minecraft trials side by side. The robot on the left recovers from a crouch. The one on the right loses its balance after getting up.](docs/images/g1-recovery.gif)

<sub>Both clips show in-game footage at half speed. The cover kick is an illustration.</sub>

## Try it yourself

Use **Minecraft 26.3** with **NeoForge** in single-player. To launch the development client, install JDK 21 or newer and run this from the repository root. Gradle downloads JDK 25 for Minecraft.

```bash
./gradlew :mod:runClient
```

1. Open a flat world, look at the ground and enter `/g1 spawn policy`.
2. Press <kbd>G</kbd> to give the nearest robot a **150 N** push. Watch its feet.
3. Back up a few blocks, then sprint straight into it.
4. Run `/g1 clear` and try `/g1 spawn stance` to see what happens when the robot relies on its ankles.

<sub><a href="docs/experiments/README.md">Experiment results</a> · <a href="docs/experiments/README.md#commands">All commands</a> · <a href="THIRD_PARTY_LICENSES.md">Credits and licenses</a></sub>
