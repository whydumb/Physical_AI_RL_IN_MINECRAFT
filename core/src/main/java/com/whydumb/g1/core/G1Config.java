package com.whydumb.g1.core;

/** unitree_rl_gym deploy/deploy_mujoco/configs/g1.yaml의 값 (BSD-3-Clause, Unitree Robotics). */
public final class G1Config {
    private G1Config() {}

    /** 관절 순서: 왼쪽 엉덩이 pitch, roll, yaw, 무릎, 발목 pitch, roll, 그다음 오른쪽 같은 순서. */
    public static final double[] KP = {100, 100, 100, 150, 40, 40, 100, 100, 100, 150, 40, 40};
    public static final double[] KD = {2, 2, 2, 4, 2, 2, 2, 2, 2, 4, 2, 2};
    public static final double[] DEFAULT_ANGLES = {-0.1, 0, 0, 0.3, -0.2, 0, -0.1, 0, 0, 0.3, -0.2, 0};

    public static final int CONTROL_DECIMATION = 10; // 500Hz 물리, 50Hz 정책
    public static final double ANG_VEL_SCALE = 0.25;
    public static final double DOF_POS_SCALE = 1.0;
    public static final double DOF_VEL_SCALE = 0.05;
    public static final double ACTION_SCALE = 0.25;
    public static final double[] CMD_SCALE = {2.0, 2.0, 0.25};
    public static final double GAIT_PERIOD = 0.8;

    public static final int HIP_PITCH = 0, HIP_ROLL = 1, HIP_YAW = 2, KNEE = 3, ANKLE_PITCH = 4, ANKLE_ROLL = 5;
    public static final int RIGHT = 6;

    /** 고전 제어(hold, stance)용으로 더 단단하게 잡은 PD 이득. 정책용 KP/KD는 학습 때 값이라 바꾸지 않는다. */
    public static final double[] STIFF_KP = {300, 300, 200, 300, 150, 100, 300, 300, 200, 300, 150, 100};
    public static final double[] STIFF_KD = {6, 6, 4, 6, 4, 3, 6, 6, 4, 6, 4, 3};

    public static double[] pd(G1Physics p, double[] target) {
        return pd(p, target, KP, KD);
    }

    public static double[] pd(G1Physics p, double[] target, double[] kp, double[] kd) {
        double[] tau = new double[target.length];
        for (int k = 0; k < target.length; k++) {
            tau[k] = (target[k] - p.jointAngle(k)) * kp[k] - p.jointRate(k) * kd[k];
        }
        return tau;
    }

    /** 생성 직후 관절각(모두 0)에서 기본 자세까지 rampSeconds 동안 부드럽게 옮긴다. */
    public static double[] rampedDefault(long step, double rampSeconds) {
        double a = Math.min(1.0, step * G1Physics.DT / rampSeconds);
        double[] t = new double[DEFAULT_ANGLES.length];
        for (int k = 0; k < t.length; k++) t[k] = DEFAULT_ANGLES[k] * a;
        return t;
    }

    /** 사원수(w, x, y, z)로 몸 좌표계에서 본 중력 방향. deploy_mujoco.py의 get_gravity_orientation과 같다. */
    public static double[] gravityOrientation(double[] q) {
        double w = q[0], x = q[1], y = q[2], z = q[3];
        return new double[] {2 * (-z * x + w * y), -2 * (z * y + w * x), 1 - 2 * (w * w + z * z)};
    }
}
