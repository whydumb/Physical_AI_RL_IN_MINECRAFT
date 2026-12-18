package com.whydumb.g1.core;

import java.io.IOException;
import java.io.InputStream;
import java.io.UncheckedIOException;

/** G1 한 대와 균형 제어기, 밀기를 묶은 시뮬레이션. 물리는 2ms 고정 스텝. */
public final class G1Sim {
    /** 골반이 서 있을 때보다 이만큼 이상 낮아지거나 많이 기울면 넘어진 것으로 본다. */
    private static final double FALLEN_HEIGHT = 0.45;
    private static final double FALLEN_TILT_COS = Math.cos(Math.toRadians(60));

    private final G1Physics physics;
    private BalanceController controller;
    private long step;
    private double pushX, pushY;
    private long pushStepsLeft;

    public G1Sim(G1Physics physics, BalanceController controller) {
        this.physics = physics;
        this.controller = controller;
        controller.reset();
    }

    public static RobotModel loadModel() {
        try (InputStream in = resource("g1/g1_12dof.xml")) {
            return MjcfLoader.load(in);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    public static LstmPolicy loadPolicy() {
        try (InputStream in = resource("g1/policy.bin")) {
            return LstmPolicy.load(in);
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
    }

    private static InputStream resource(String path) throws IOException {
        InputStream in = G1Sim.class.getClassLoader().getResourceAsStream(path);
        if (in == null) throw new IOException("리소스가 없습니다: " + path);
        return in;
    }

    public G1Physics physics() {
        return physics;
    }

    public BalanceController controller() {
        return controller;
    }

    public void setController(BalanceController c) {
        controller = c;
        c.reset();
    }

    public double time() {
        return step * G1Physics.DT;
    }

    /** 몸통에 수평으로 힘(N)을 duration초 동안 건다. */
    public void push(double fx, double fy, double duration) {
        pushX = fx;
        pushY = fy;
        pushStepsLeft = Math.max(1, Math.round(duration / G1Physics.DT));
    }

    public void stepOnce() {
        double[] tau = controller.torques(physics, step);
        if (pushStepsLeft > 0) {
            physics.pushRoot(pushX, pushY, 0);
            pushStepsLeft--;
        }
        physics.step(tau);
        step++;
    }

    public void advance(double seconds) {
        long n = Math.round(seconds / G1Physics.DT);
        for (long i = 0; i < n; i++) stepOnce();
    }

    /** 골반 높이(가장 낮은 발 기준)와 기울기로 넘어졌는지 본다. */
    public boolean fallen() {
        double rootZ = physics.rootPosition()[2];
        double footZ = Double.POSITIVE_INFINITY;
        RobotModel m = physics.model();
        for (int i = 0; i < m.bodies.size(); i++) {
            if (!m.bodies.get(i).contactSpheres.isEmpty()) footZ = Math.min(footZ, physics.linkPosition(i)[2]);
        }
        double upZ = physics.rotation(0)[8];
        return rootZ - footZ < FALLEN_HEIGHT || upZ < FALLEN_TILT_COS;
    }
}
