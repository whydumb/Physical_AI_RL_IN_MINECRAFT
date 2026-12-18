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
}
