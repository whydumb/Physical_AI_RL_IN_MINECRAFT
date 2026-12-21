![살짝 밀어봄 — 스티브의 뒤돌려차기에 날아가는 G1](docs/images/steve-g1.jpg)

<h1 align="center">스티브야, 발은 왜 써</h1>

<p align="center">
  <b>G1 Balance</b>는 마인크래프트에 Unitree G1을 세우고 직접 밀어보는 모드입니다.<br>
  뒤돌려차기는 썸네일용입니다. 게임에선 <kbd>G</kbd>만 누르세요.
</p>

## 똑같이 밀었는데 왜 너만 누워?

두 대를 **150 N**으로 0.1초 동안 뒤로 밀었습니다. Unitree의 사전학습 정책을 쓰는 왼쪽(`policy`)은 한 발 물러서서 버텼고, 발목으로 버티던 오른쪽(`stance`)은 잔디에 누웠습니다.

![마인크래프트에서 G1 두 대를 동시에 밀자 왼쪽 policy는 균형을 잡고 오른쪽 stance는 뒤로 넘어진다](docs/images/g1-push.gif)

## 일어났다! 어?

이번엔 다리 힘을 뺐다가 보행 제어를 다시 켰습니다. **0.35초** 뒤에 켠 쪽은 벌떡. **0.45초** 뒤에 켠 쪽도 일단은 벌떡.

![다리 힘을 뺀 뒤 보행 제어를 다시 켠 두 장면. 왼쪽은 주저앉았다가 일어서고 오른쪽은 튀어 올랐다가 다시 넘어진다](docs/images/g1-recovery.gif)

<sub>두 GIF 모두 마인크래프트에서 직접 촬영했습니다. 두 번째 GIF는 두 번의 실험을 나란히 놓고 일어나는 구간을 0.5배속으로 보여줍니다.</sub>

## 나도 밀어보기

**Minecraft 26.3 · NeoForge · 싱글플레이**에서 실행합니다. JDK 21 이상을 설치하고 저장소 루트에서 아래 명령을 실행하세요.

```bash
./gradlew :mod:runClient
```

1. 평평한 바닥을 보고 `/g1 spawn policy`로 한 대를 세웁니다.
2. 옆에 `/g1 spawn stance`로 한 대 더 세웁니다.
3. 두 로봇을 향해 `/g1 push 150`을 입력하면 둘 다 밀립니다. 한 대만 밀려면 가까이 가서 <kbd>G</kbd>를 누르세요.

<sub>📁 <a href="docs/experiments/README.md">실험 결과</a> · <a href="docs/experiments/README.md#게임-안-명령">전체 명령어</a> · <a href="THIRD_PARTY_LICENSES.md">외부 자료와 라이선스</a></sub>
