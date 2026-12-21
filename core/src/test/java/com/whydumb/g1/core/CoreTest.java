package com.whydumb.g1.core;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class CoreTest {

    @Test
    void modelHasTwelveLegJoints() {
        RobotModel m = G1Sim.loadModel();
        assertEquals(12, m.dof());
        assertEquals("left_hip_pitch_joint", m.joint(0).name);
        assertEquals("right_ankle_roll_joint", m.joint(11).name);
        assertEquals(139, m.joint(3).maxTorque, 1e-9);
        assertEquals(4, m.bodies.get(m.indexOf("left_ankle_roll_link")).contactSpheres.size());
        assertTrue(m.bodies.get(0).visuals.size() > 5);
    }

    /** numpy로 같은 가중치를 돌린 값과 비교한다 (tools/ 참고). */
    @Test
    void policyMatchesNumpyReference() {
        LstmPolicy p = G1Sim.loadPolicy();
        double[] y = null;
        for (int t = 0; t < 3; t++) {
            double[] x = new double[47];
            for (int k = 0; k < 47; k++) x[k] = Math.sin(0.37 * k + t) * 0.5;
            y = p.act(x);
        }
        double[] expected = {-0.522309616, -0.435013332, -0.305443953, 1.944435475, 2.005625325, 0.634247816,
            -0.226621535, 1.564062154, 1.412095767, 0.500552385, 2.374831678, -0.606843869};
        for (int k = 0; k < 12; k++) assertEquals(expected[k], y[k], 1e-4);
    }

    /** 양의 토크를 주면 관절각이 늘어나야 한다 (MuJoCo와 같은 부호). */
    @Test
    void positiveTorqueIncreasesAngle() {
        RobotModel m = G1Sim.loadModel();
        for (int k : new int[] {0, 3, 4, 7}) {
            G1Physics p = new G1Physics(m, 0, 0, 2.0, 0);
            double[] tau = new double[12];
            tau[k] = 5;
            for (int i = 0; i < 20; i++) p.step(tau);
            assertTrue(p.jointAngle(k) > 0.001, "joint " + k + " angle " + p.jointAngle(k));
            p.destroy();
        }
    }

    @Test
    void policyStandsForTenSeconds() {
        G1Physics p = new G1Physics(G1Sim.loadModel(), 0, 0, 0, 0);
        p.setGroundPlane(0);
        G1Sim sim = new G1Sim(p, new PolicyController(G1Sim.loadPolicy()));
        for (int i = 0; i < 100; i++) {
            sim.advance(0.1);
            assertFalse(sim.fallen(), "넘어짐 t=" + sim.time());
        }
        double[] root = p.rootPosition();
        System.out.printf("policy 10초 후 골반 위치 %.3f %.3f %.3f%n", root[0], root[1], root[2]);
        p.destroy();
    }

    @Test
    void policySurvivesModeratePushes() {
        RobotModel m = G1Sim.loadModel();
        LstmPolicy policy = G1Sim.loadPolicy();
        assertTrue(PushBench.survives(m, new PolicyController(policy), 200, 0));
        assertTrue(PushBench.survives(m, new PolicyController(policy), -200, 0));
        assertTrue(PushBench.survives(m, new PolicyController(policy), 0, 150));
    }

    @Test
    void stanceStandsAndTakesSmallPush() {
        RobotModel m = G1Sim.loadModel();
        assertTrue(PushBench.survives(m, new StanceController(), 0, 0));
        assertTrue(PushBench.survives(m, new StanceController(), 0, 50));
    }

    @Test
    void limpRobotFalls() {
        G1Physics p = new G1Physics(G1Sim.loadModel(), 0, 0, 0, 0);
        p.setGroundPlane(0);
        G1Sim sim = new G1Sim(p, new HoldController(true));
        sim.advance(3.0);
        assertTrue(sim.fallen());
        p.destroy();
    }

    /** 같은 조건을 두 번 돌리면 결과가 숫자까지 같아야 한다. 벤치 결과를 다시 만들 수 있다는 보증. */
    @Test
    void pushTrialIsDeterministic() {
        RobotModel m = G1Sim.loadModel();
        LstmPolicy policy = G1Sim.loadPolicy();
        PushBench.Trial a = PushBench.run(m, new PolicyController(policy), "뒤", -300, 0, 3.1, 1.0);
        PushBench.Trial b = PushBench.run(m, new PolicyController(policy), "뒤", -300, 0, 3.1, 1.0);
        assertEquals(a, b);
    }

    /** 미는 시각을 보행 주기의 네 군데로 바꿔도 200N은 버티고 제자리로 돌아온다. */
    @Test
    void policyRecoversAcrossGaitPhases() {
        RobotModel m = G1Sim.loadModel();
        LstmPolicy policy = G1Sim.loadPolicy();
        for (int k = 0; k < PushBench.PHASES; k += 10) {
            double t = PushBench.SETTLE + k * PushBench.TIME_STEP;
            PushBench.Trial trial = PushBench.run(m, new PolicyController(policy), "뒤", -200, 0, t, 1.0);
            assertEquals(PushBench.Outcome.STOOD, trial.outcome(), "t=" + t);
        }
    }

    /** stance는 두 발로 서 있고, 발 접촉 기록이 그것을 보여 준다. */
    @Test
    void stanceHasBothFeetOnGround() {
        PushBench.Trial t = PushBench.run(G1Sim.loadModel(), new StanceController(), "없음", 0, 0, 3.0, 1.0);
        assertTrue(t.leftContact() && t.rightContact());
        assertEquals(PushBench.Outcome.STOOD, t.outcome());
    }

    /** 플레이어 크기 상자가 천천히 걸어와 부딪히면 policy는 밀려나되 넘어지지 않는다. */
    @Test
    void slowMovingBoxPushesPolicyWithoutFall() {
        RobotModel m = G1Sim.loadModel();
        PushBench.Trial t = PushBench.runCollision(m, new PolicyController(G1Sim.loadPolicy()), "앞에서", -1, 0, 1.0, 3.0);
        assertEquals(PushBench.Outcome.STOOD, t.outcome());
        assertTrue(t.finalDisplacement() > 0.15, "밀린 거리 " + t.finalDisplacement());
    }

    /** 달리는 속도로 부딪히면 넘어진다. 상자는 로봇에게 밀리지 않는다고 가정하므로 충격이 크다. */
    @Test
    void sprintingBoxKnocksPolicyOver() {
        RobotModel m = G1Sim.loadModel();
        PushBench.Trial t = PushBench.runCollision(m, new PolicyController(G1Sim.loadPolicy()), "앞에서", -1, 0, 5.6, 3.0);
        assertEquals(PushBench.Outcome.FELL, t.outcome());
    }

    /** 닿지 않는 상자는 아무 영향이 없어야 한다. */
    @Test
    void distantBoxDoesNothing() {
        RobotModel m = G1Sim.loadModel();
        G1Physics a = new G1Physics(m, 0, 0, 0, 0);
        G1Physics b = new G1Physics(m, 0, 0, 0, 0);
        a.setGroundPlane(0);
        b.setGroundPlane(0);
        b.addMovingBox(3, 0, 0.9, 0.6, 0.6, 1.8, 0, 0, 0);
        G1Sim sa = new G1Sim(a, new StanceController());
        G1Sim sb = new G1Sim(b, new StanceController());
        sa.advance(2.0);
        sb.advance(2.0);
        for (int k = 0; k < 3; k++) assertEquals(a.rootPosition()[k], b.rootPosition()[k], 1e-12);
        a.destroy();
        b.destroy();
    }
}
