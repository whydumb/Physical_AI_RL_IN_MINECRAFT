package com.whydumb.g1.core;

/** 비교용: 기본 자세를 PD로 붙잡기만 한다. limp=true면 힘을 완전히 뺀다 (균형 끔). */
public final class HoldController implements BalanceController {
    private final boolean limp;

    public HoldController(boolean limp) {
        this.limp = limp;
    }

    @Override
    public String name() {
        return limp ? "off" : "hold";
    }

    @Override
    public void reset() {}

    @Override
    public double[] torques(G1Physics p, long step) {
        return limp ? new double[12] : G1Config.pd(p, G1Config.rampedDefault(step, 0.5), G1Config.STIFF_KP, G1Config.STIFF_KD);
    }
}
