package com.whydumb.g1.core;

import java.io.IOException;
import java.io.PrintWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.function.Supplier;

/**
 * 제어기별로 몸통을 0.1초 밀어 보고 결과를 잰다.
 *
 * <p>policy의 보행 위상은 시계로 정해진다 (time % GAIT_PERIOD). 한 시각에만 밀면 한 위상만 시험하게 되므로,
 * 미는 시각을 보행 한 주기(0.8초)에 걸쳐 0.02초 간격 40개로 바꿔 가며 성공률을 낸다.
 *
 * <pre>
 * ./gradlew :core:pushBench                                   요약 표
 * ./gradlew :core:pushBench --args="--csv build/push.csv"     시험별 원자료 저장
 * ./gradlew :core:pushBench --args="--friction 0.5,0.75,1.0"  마찰계수를 바꿔 반복
 * ./gradlew :core:pushBench --args="--single"                 예전 방식 (3.0초 한 번)
 * ./gradlew :core:pushBench --args="--collide"                힘 대신 플레이어 크기 상자가 걸어와 부딪힘
 * </pre>
 */
public final class PushBench {
    /** 밀기 전에 서 있는 시간. */
    public static final double SETTLE = 3.0;
    /** 미는 시각 간격 = 정책 주기(50Hz). */
    public static final double TIME_STEP = G1Config.CONTROL_DECIMATION * G1Physics.DT;
    /** 보행 한 주기 안의 시점 수 (0.8 / 0.02 = 40). */
    public static final int PHASES = (int) Math.round(G1Config.GAIT_PERIOD / TIME_STEP);
    public static final double PUSH_DURATION = 0.1;
    /** 민 뒤 지켜보는 시간. */
    public static final double OBSERVE = 10.0;
    /** 한 보행 주기 동안 평균 이동 속도가 이보다 느리면 제자리로 돌아온 것으로 본다 (m/s). */
    public static final double RECOVERED_SPEED = 0.1;

    public enum Outcome {
        /** 넘어지지 않았고 제자리로 돌아왔다. */
        STOOD("버팀"),
        /** 넘어지지는 않았지만 지켜보는 시간이 끝날 때까지 계속 밀려가고 있었다. */
        DRIFTING("미복원"),
        FELL("넘어짐"),
        FELL_BEFORE_PUSH("밀기 전 넘어짐");

        public final String label;

        Outcome(String label) {
            this.label = label;
        }
    }

    /** 시험 한 번의 결과. 시간은 초, 거리는 미터. 해당 없는 값은 NaN. */
    public record Trial(String controller, String direction, double force, double friction, double pushTime,
            double phase, boolean leftContact, boolean rightContact, Outcome outcome, double fallTime,
            double recoveryTime, double maxDisplacement, double finalDisplacement) {}

    private record Direction(String name, double x, double y) {}

    private static final Direction[] DIRECTIONS = {
        new Direction("앞", 1, 0), new Direction("뒤", -1, 0), new Direction("옆", 0, 1)
    };

    public static void main(String[] args) throws IOException {
        Locale.setDefault(Locale.ROOT);
        Path csv = null;
        double[] frictions = {1.0};
        boolean single = false;
        boolean collide = false;
        for (int i = 0; i < args.length; i++) {
            switch (args[i]) {
                case "--csv" -> csv = Path.of(args[++i]);
                case "--friction" -> frictions = parse(args[++i]);
                case "--single" -> single = true;
                case "--collide" -> collide = true;
                default -> throw new IllegalArgumentException("모르는 옵션: " + args[i]);
            }
        }
        RobotModel model = G1Sim.loadModel();
        LstmPolicy policy = G1Sim.loadPolicy();

        if (collide) {
            collideBench(model, policy, csv);
            return;
        }

        System.out.println("== 밀지 않았을 때 (" + OBSERVE + "초)");
        for (Supplier<BalanceController> s : controllers(policy)) {
            Trial t = run(model, s.get(), "없음", 0, 0, SETTLE, 1.0);
            System.out.printf("%-7s %s%n", t.controller(), t.outcome().label);
        }

        Map<String, double[]> plan = new LinkedHashMap<>();
        plan.put("stance", new double[] {50, 100, 150, 200});
        plan.put("policy", new double[] {100, 150, 200, 250, 300, 325, 350, 375, 400, 425, 450});
        int times = single ? 1 : PHASES;
        List<Trial> all = new ArrayList<>();
        for (double mu : frictions) {
            for (Map.Entry<String, double[]> e : plan.entrySet()) {
                System.out.printf("%n== %s, 마찰 %.2f — 버팀/미복원/넘어짐 (시점 %d개)%n", e.getKey(), mu, times);
                System.out.print("| 방향 |");
                for (double f : e.getValue()) System.out.printf(" %.0fN |", f);
                System.out.print("\n|---|");
                for (int k = 0; k < e.getValue().length; k++) System.out.print("---|");
                System.out.println();
                for (Direction d : DIRECTIONS) {
                    StringBuilder row = new StringBuilder("| " + d.name() + " |");
                    for (double f : e.getValue()) {
                        int[] count = new int[Outcome.values().length];
                        for (int k = 0; k < times; k++) {
                            BalanceController c = e.getKey().equals("policy")
                                    ? new PolicyController(policy) : new StanceController();
                            Trial t = run(model, c, d.name(), f * d.x(), f * d.y(), SETTLE + k * TIME_STEP, mu);
                            count[t.outcome().ordinal()]++;
                            all.add(t);
                        }
                        row.append(String.format(" %d/%d/%d |", count[Outcome.STOOD.ordinal()],
                                count[Outcome.DRIFTING.ordinal()],
                                count[Outcome.FELL.ordinal()] + count[Outcome.FELL_BEFORE_PUSH.ordinal()]));
                    }
                    System.out.println(row);
                }
            }
        }
        if (csv != null) {
            writeCsv(csv, all);
            System.out.println("\n원자료 " + all.size() + "줄: " + csv);
        }
    }

    /** 플레이어 크기 상자가 걸어와 부딪히는 시험. 속도는 마인크래프트의 웅크리기·걷기·달리기와 그 사이 값. */
    private static void collideBench(RobotModel model, LstmPolicy policy, Path csv) throws IOException {
        Map<String, double[]> plan = new LinkedHashMap<>();
        plan.put("stance", new double[] {0.5, 1.3, 4.3});
        plan.put("policy", new double[] {0.5, 1.0, 1.3, 2.0, 3.0, 4.3, 5.6});
        // 로봇은 +x를 본다. "앞에서"는 상자가 로봇 정면에서 다가와 로봇을 뒤(-x)로 민다는 뜻.
        Direction[] from = {new Direction("앞에서", -1, 0), new Direction("뒤에서", 1, 0), new Direction("옆에서", 0, 1)};
        List<Trial> all = new ArrayList<>();
        for (String name : plan.keySet()) {
            double[] speeds = plan.get(name);
            System.out.printf("%n== %s, 플레이어 충돌 — 버팀/미복원/넘어짐 (시점 %d개)%n", name, PHASES);
            System.out.print("| 방향 |");
            for (double v : speeds) System.out.printf(" %.1f m/s |", v);
            System.out.print("\n|---|");
            for (int k = 0; k < speeds.length; k++) System.out.print("---|");
            System.out.println();
            for (Direction d : from) {
                StringBuilder row = new StringBuilder("| " + d.name() + " |");
                for (double v : speeds) {
                    int[] count = new int[Outcome.values().length];
                    for (int k = 0; k < PHASES; k++) {
                        BalanceController c = name.equals("policy") ? new PolicyController(policy) : new StanceController();
                        Trial t = runCollision(model, c, d.name(), d.x(), d.y(), v, SETTLE + k * TIME_STEP);
                        count[t.outcome().ordinal()]++;
                        all.add(t);
                    }
                    row.append(String.format(" %d/%d/%d |", count[Outcome.STOOD.ordinal()],
                            count[Outcome.DRIFTING.ordinal()],
                            count[Outcome.FELL.ordinal()] + count[Outcome.FELL_BEFORE_PUSH.ordinal()]));
                }
                System.out.println(row);
            }
        }
        if (csv != null) {
            writeCsv(csv, all);
            System.out.println("\n원자료 " + all.size() + "줄 (force_n 칸은 속도 m/s): " + csv);
        }
    }

    private static double[] parse(String list) {
        String[] parts = list.split(",");
        double[] v = new double[parts.length];
        for (int i = 0; i < parts.length; i++) v[i] = Double.parseDouble(parts[i].trim());
        return v;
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

    public static void writeCsv(Path path, List<Trial> trials) throws IOException {
        if (path.getParent() != null) Files.createDirectories(path.getParent());
        try (PrintWriter w = new PrintWriter(Files.newBufferedWriter(path, StandardCharsets.UTF_8))) {
            w.println("controller,direction,force_n,friction,push_time_s,phase,left_contact,right_contact,"
                    + "outcome,fall_time_s,recovery_time_s,max_displacement_m,final_displacement_m");
            for (Trial t : trials) {
                w.printf(Locale.ROOT, "%s,%s,%.1f,%.2f,%.2f,%.3f,%d,%d,%s,%.2f,%.2f,%.3f,%.3f%n",
                        t.controller(), t.direction(), t.force(), t.friction(), t.pushTime(), t.phase(),
                        t.leftContact() ? 1 : 0, t.rightContact() ? 1 : 0, t.outcome(), t.fallTime(),
                        t.recoveryTime(), t.maxDisplacement(), t.finalDisplacement());
            }
        }
    }

    /** 예전 방식: 3초 서 있다가 한 번 밀고 넘어지지 않으면 참. 한 위상만 보므로 성능 주장에는 쓰지 않는다. */
    public static boolean survives(RobotModel model, BalanceController c, double fx, double fy) {
        Outcome o = run(model, c, "", fx, fy, SETTLE, 1.0).outcome();
        return o == Outcome.STOOD || o == Outcome.DRIFTING;
    }

    /**
     * pushTime초 서 있다가 (fx, fy) N으로 0.1초 밀고 OBSERVE초 지켜본다. 평평한 바닥, 마찰계수 friction.
     */
    public static Trial run(RobotModel model, BalanceController c, String direction, double fx, double fy,
            double pushTime, double friction) {
        G1Physics p = new G1Physics(model, 0, 0, 0, 0);
        p.friction = friction;
        p.setGroundPlane(0);
        try {
            G1Sim sim = new G1Sim(p, c);
            double force = Math.hypot(fx, fy);
            double phase = (pushTime % G1Config.GAIT_PERIOD) / G1Config.GAIT_PERIOD;
            sim.advance(pushTime);
            boolean left = p.bodyInContact(model.indexOf("left_ankle_roll_link"));
            boolean right = p.bodyInContact(model.indexOf("right_ankle_roll_link"));
            if (sim.fallen()) {
                return new Trial(c.name(), direction, force, friction, pushTime, phase, left, right,
                        Outcome.FELL_BEFORE_PUSH, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
            }
            double[] start = p.rootPosition();
            if (force > 0) sim.push(fx, fy, PUSH_DURATION);
            return observe(sim, c.name(), direction, force, friction, pushTime, phase, left, right, start, null);
        } finally {
            p.destroy();
        }
    }

    /** 플레이어 몸 크기 (마인크래프트 바운딩 박스 0.6 × 0.6 × 1.8m). */
    public static final double PLAYER_WIDTH = 0.6, PLAYER_HEIGHT = 1.8;
    /** 상자 앞면이 로봇 골반 중심에서 이만큼 떨어진 곳에서 출발한다. */
    public static final double COLLIDE_START_GAP = 0.6;
    /** 상자 앞면이 출발 때의 골반 중심을 이만큼 지나친 곳에서 멈춘다. */
    public static final double COLLIDE_OVERSHOOT = 0.1;

    /**
     * pushTime초 서 있다가, 플레이어 크기의 상자가 (dx, dy) 방향으로 speed m/s로 걸어와 부딪힌다.
     * 상자는 출발 때 로봇이 있던 자리를 COLLIDE_OVERSHOOT만큼 지나친 뒤 멈춰 서 있는다.
     * Trial의 force 칸에는 속도(m/s)가 들어간다.
     */
    public static Trial runCollision(RobotModel model, BalanceController c, String direction, double dx, double dy,
            double speed, double pushTime) {
        G1Physics p = new G1Physics(model, 0, 0, 0, 0);
        p.setGroundPlane(0);
        try {
            G1Sim sim = new G1Sim(p, c);
            double phase = (pushTime % G1Config.GAIT_PERIOD) / G1Config.GAIT_PERIOD;
            sim.advance(pushTime);
            boolean left = p.bodyInContact(model.indexOf("left_ankle_roll_link"));
            boolean right = p.bodyInContact(model.indexOf("right_ankle_roll_link"));
            if (sim.fallen()) {
                return new Trial(c.name(), direction, speed, 1.0, pushTime, phase, left, right,
                        Outcome.FELL_BEFORE_PUSH, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
            }
            double[] start = p.rootPosition();
            double travel = COLLIDE_START_GAP + COLLIDE_OVERSHOOT;
            double back = COLLIDE_START_GAP + PLAYER_WIDTH / 2; // 출발 때 상자 중심이 골반 뒤로 떨어진 거리
            double cz = PLAYER_HEIGHT / 2;
            int box = p.addMovingBox(start[0] - dx * back, start[1] - dy * back, cz,
                    PLAYER_WIDTH, PLAYER_WIDTH, PLAYER_HEIGHT, dx * speed, dy * speed, 0);
            return observe(sim, c.name(), direction, speed, 1.0, pushTime, phase, left, right, start, t -> {
                double moved = Math.min(travel, speed * t);
                double v = speed * t < travel ? speed : 0;
                p.setMovingBox(box, start[0] + dx * (moved - back), start[1] + dy * (moved - back), cz,
                        dx * v, dy * v, 0);
            });
        } finally {
            p.destroy();
        }
    }

    /** OBSERVE초 지켜보며 결과를 분류한다. eachSample은 0.02초마다 (지난 시간)으로 불린다. */
    private static Trial observe(G1Sim sim, String controller, String direction, double force, double friction,
            double pushTime, double phase, boolean left, boolean right, double[] start,
            java.util.function.DoubleConsumer eachSample) {
        G1Physics p = sim.physics();
        int samples = (int) Math.round(OBSERVE / TIME_STEP);
        double[] x = new double[samples + 1];
        double[] y = new double[samples + 1];
        x[0] = start[0];
        y[0] = start[1];
        double maxDisp = 0;
        for (int i = 1; i <= samples; i++) {
            if (eachSample != null) eachSample.accept((i - 1) * TIME_STEP);
            sim.advance(TIME_STEP);
            double[] r = p.rootPosition();
            x[i] = r[0];
            y[i] = r[1];
            double disp = Math.hypot(r[0] - start[0], r[1] - start[1]);
            if (sim.fallen()) {
                return new Trial(controller, direction, force, friction, pushTime, phase, left, right,
                        Outcome.FELL, i * TIME_STEP, Double.NaN, maxDisp, disp);
            }
            maxDisp = Math.max(maxDisp, disp);
        }
        // 보행 한 주기 창으로 본 평균 이동 속도가 끝까지 RECOVERED_SPEED 아래로 유지되기 시작한 때.
        int window = PHASES;
        int recovered = -1;
        for (int k = samples - window; k >= 0; k--) {
            double v = Math.hypot(x[k + window] - x[k], y[k + window] - y[k]) / G1Config.GAIT_PERIOD;
            if (v >= RECOVERED_SPEED) break;
            recovered = k;
        }
        double finalDisp = Math.hypot(x[samples] - start[0], y[samples] - start[1]);
        return new Trial(controller, direction, force, friction, pushTime, phase, left, right,
                recovered >= 0 ? Outcome.STOOD : Outcome.DRIFTING, Double.NaN,
                recovered >= 0 ? recovered * TIME_STEP : Double.NaN, maxDisp, finalDisp);
    }
}
