package com.whydumb.g1.core;

/**
 * Unitree 사전학습 LSTM 정책으로 제자리걸음하며 균형을 잡는다. 50Hz로 목표 관절각을 정하고
 * 500Hz PD로 토크를 만든다. 관측 47개는 deploy_mujoco.py와 같은 순서다.
 */
public final class PolicyController implements BalanceController {
    private final LstmPolicy policy;
    private final double[] action = new double[12];
    private final double[] target = G1Config.DEFAULT_ANGLES.clone();
    /** 이동 명령 (앞 m/s, 옆 m/s, 회전 rad/s). 0이면 제자리에서 균형만 잡는다. */
    public final double[] command = new double[3];

    public PolicyController(LstmPolicy policy) {
        this.policy = policy;
    }

    @Override
    public String name() {
        return "policy";
    }

    @Override
    public void reset() {
        policy.reset();
        java.util.Arrays.fill(action, 0);
        System.arraycopy(G1Config.DEFAULT_ANGLES, 0, target, 0, 12);
    }

    @Override
    public double[] torques(G1Physics p, long step) {
        if (step > 0 && step % G1Config.CONTROL_DECIMATION == 0) {
            double[] obs = observe(p, step * G1Physics.DT);
            double[] a = policy.act(obs);
            for (int k = 0; k < 12; k++) {
                action[k] = a[k];
                target[k] = a[k] * G1Config.ACTION_SCALE + G1Config.DEFAULT_ANGLES[k];
            }
        }
        return G1Config.pd(p, target);
    }

    double[] observe(G1Physics p, double time) {
        double[] obs = new double[47];
        double[] omega = p.rootAngularVelocityLocal();
        double[] grav = G1Config.gravityOrientation(p.rootQuat());
        for (int i = 0; i < 3; i++) {
            obs[i] = omega[i] * G1Config.ANG_VEL_SCALE;
            obs[3 + i] = grav[i];
            obs[6 + i] = command[i] * G1Config.CMD_SCALE[i];
        }
        for (int k = 0; k < 12; k++) {
            obs[9 + k] = (p.jointAngle(k) - G1Config.DEFAULT_ANGLES[k]) * G1Config.DOF_POS_SCALE;
            obs[21 + k] = p.jointRate(k) * G1Config.DOF_VEL_SCALE;
            obs[33 + k] = action[k];
        }
        double phase = (time % G1Config.GAIT_PERIOD) / G1Config.GAIT_PERIOD;
        obs[45] = Math.sin(2 * Math.PI * phase);
        obs[46] = Math.cos(2 * Math.PI * phase);
        return obs;
    }
}
