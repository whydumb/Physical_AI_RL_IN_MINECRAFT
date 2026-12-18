package com.whydumb.g1.core;

import java.util.function.Supplier;

/** 제어기별로 앞·뒤·옆으로 0.1초 밀어 보고 버티는지 표로 출력한다. */
public final class PushBench {
    public static void main(String[] args) {
        RobotModel model = G1Sim.loadModel();
        LstmPolicy policy = G1Sim.loadPolicy();
        Supplier<BalanceController>[] controllers = controllers(policy);
        double[] forces = {0, 50, 100, 150, 200, 300, 400};
        double[][] dirs = {{1, 0}, {-1, 0}, {0, 1}};
        String[] names = {"앞", "뒤", "옆"};
        for (Supplier<BalanceController> s : controllers) {
            System.out.println("== " + s.get().name());
            for (int d = 0; d < dirs.length; d++) {
                StringBuilder row = new StringBuilder(names[d] + ":");
                for (double f : forces) {
                    boolean ok = survives(model, s.get(), f * dirs[d][0], f * dirs[d][1]);
                    row.append(String.format(" %3.0fN %s", f, ok ? "버팀" : "넘어짐"));
                }
                System.out.println(row);
            }
        }
    }

    @SuppressWarnings("unchecked")
    static Supplier<BalanceController>[] controllers(LstmPolicy policy) {
        return new Supplier[] {
            () -> new HoldController(true),
            () -> new HoldController(false),
            StanceController::new,
            () -> new PolicyController(policy)
        };
    }

    /** 3초 서 있다가 밀고, 5초 더 지켜본다. */
    public static boolean survives(RobotModel model, BalanceController c, double fx, double fy) {
        G1Physics p = new G1Physics(model, 0, 0, 0, 0);
        p.setGroundPlane(0);
        try {
            G1Sim sim = new G1Sim(p, c);
            sim.advance(3.0);
            if (sim.fallen()) return false;
            if (fx != 0 || fy != 0) sim.push(fx, fy, 0.1);
            for (int i = 0; i < 50; i++) {
                sim.advance(0.1);
                if (sim.fallen()) return false;
            }
            return true;
        } finally {
            p.destroy();
        }
    }
}
