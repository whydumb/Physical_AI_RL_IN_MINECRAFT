package com.whydumb.g1.core;

/**
 * 고전 제어: 기본 서기 자세를 PD로 단단히 붙잡고, 골반 기울기에 따라 발목 목표각을 고친다(발목 전략).
 * 엉덩이 전략도 넣어 두었지만 PushBench로 찾아보니 이득 0일 때 가장 잘 버텨서 꺼 두었다.
 * 학습 없이 바로 쓰지만 발을 떼지 못해 세게 밀면 버티지 못한다.
 */
public final class StanceController implements BalanceController {
    /** 기울기(rad)와 기울기 속도(rad/s)에 곱하는 이득. */
    public double ankleGain = 1.0, ankleRateGain = 0.1;
    /** 엉덩이는 몸통을 세우는 쪽으로 (기울기 반대 방향) 고친다. 기본은 꺼짐. */
    public double hipGain = 0.0, hipRateGain = 0.0;

    @Override
    public String name() {
        return "stance";
    }

    @Override
    public void reset() {}

    @Override
    public double[] torques(G1Physics p, long step) {
        double[] g = G1Config.gravityOrientation(p.rootQuat());
        double[] w = p.rootAngularVelocityLocal();
        // g[0] ≈ 앞으로 숙인 각도(pitch), -g[1] ≈ 왼쪽으로 기운 각도(roll)
        double pitch = g[0], pitchRate = w[1];
        double roll = -g[1], rollRate = w[0];
        double[] target = G1Config.rampedDefault(step, 0.5);
        for (int side = 0; side < 2; side++) {
            int o = side * G1Config.RIGHT;
            target[o + G1Config.ANKLE_PITCH] += ankleGain * pitch + ankleRateGain * pitchRate;
            target[o + G1Config.HIP_PITCH] -= hipGain * pitch + hipRateGain * pitchRate;
            target[o + G1Config.ANKLE_ROLL] += ankleGain * roll + ankleRateGain * rollRate;
            target[o + G1Config.HIP_ROLL] -= hipGain * roll + hipRateGain * rollRate;
        }
        return G1Config.pd(p, target, G1Config.STIFF_KP, G1Config.STIFF_KD);
    }
}
