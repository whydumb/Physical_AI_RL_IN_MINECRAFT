package com.whydumb.g1.mod;

import com.whydumb.g1.core.BalanceController;
import com.whydumb.g1.core.G1Physics;
import com.whydumb.g1.core.G1Sim;
import com.whydumb.g1.core.HoldController;
import com.whydumb.g1.core.LstmPolicy;
import com.whydumb.g1.core.Mat3;
import com.whydumb.g1.core.PolicyController;
import com.whydumb.g1.core.RobotModel;
import com.whydumb.g1.core.StanceController;
import java.util.List;
import net.minecraft.core.BlockPos;
import net.minecraft.world.entity.player.Player;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.phys.AABB;
import net.minecraft.world.phys.Vec3;

/**
 * 마인크래프트 세계에 선 G1 한 대. 물리 좌표(z 위)와 마인크래프트 좌표(y 위)를 잇는다.
 * 물리 (x, y, z) = 마인크래프트 (x - ox, -(z - oz), y - oy). 거꾸로는 (ox + x, oy + z, oz - y).
 */
public final class G1Robot {
    /** 로봇 주변 몇 블록까지 충돌 상자로 넣을지. */
    private static final int TERRAIN_RADIUS = 2;
    /** 이 거리(블록) 안의 플레이어만 충돌 상자로 넣는다. */
    private static final double PLAYER_RADIUS = 4.0;
    /** 순간이동 같은 큰 움직임은 충돌로 치지 않는다 (m/s). */
    private static final double PLAYER_MAX_SPEED = 12.0;

    public enum Mode {
        POLICY("policy", "Unitree 사전학습 정책 (제자리걸음으로 균형)"),
        STANCE("stance", "고전 제어 (발목 전략)"),
        HOLD("hold", "자세만 붙잡기 (균형 제어 없음)"),
        OFF("off", "힘 빼기");

        public final String id;
        public final String description;

        Mode(String id, String description) {
            this.id = id;
            this.description = description;
        }

        public static Mode parse(String s) {
            for (Mode m : values()) if (m.id.equalsIgnoreCase(s)) return m;
            return null;
        }
    }

    private final Vec3 origin;
    private final G1Physics physics;
    private final G1Sim sim;
    private final PolicyController policy;
    private Mode mode;
    private BlockPos terrainCenter;
    private int ticksSinceTerrain;
    private boolean fallenReported;

    /** 그리기용 몸 위치/회전 (물리 좌표). 직전 틱과 이번 틱 사이를 보간한다. */
    private double[][] prevPos, curPos, prevQuat, curQuat;

    public G1Robot(RobotModel model, LstmPolicy weights, Vec3 groundPoint, double physicsYaw, Mode mode) {
        this.origin = groundPoint;
        this.physics = new G1Physics(model, 0, 0, 0, physicsYaw);
        this.policy = new PolicyController(weights);
        this.sim = new G1Sim(physics, controllerFor(mode));
        this.mode = mode;
        snapshot();
        prevPos = curPos;
        prevQuat = curQuat;
    }

    private BalanceController controllerFor(Mode m) {
        return switch (m) {
            case POLICY -> policy;
            case STANCE -> new StanceController();
            case HOLD -> new HoldController(false);
            case OFF -> new HoldController(true);
        };
    }

    public Mode mode() {
        return mode;
    }

    public void setMode(Mode m) {
        mode = m;
        sim.setController(controllerFor(m));
        fallenReported = false;
    }

    /** 정책 모드에서 걷기 명령 (앞 m/s, 왼쪽 m/s, 회전 rad/s). */
    public void setWalkCommand(double vx, double vy, double yawRate) {
        policy.command[0] = vx;
        policy.command[1] = vy;
        policy.command[2] = yawRate;
    }

    /** 마인크래프트 수평 방향(dx, dz)으로 newtons만큼 0.1초 민다. */
    public void push(double dx, double dz, double newtons) {
        double len = Math.hypot(dx, dz);
        if (len < 1e-6) return;
        sim.push(newtons * dx / len, -newtons * dz / len, 0.1);
        fallenReported = false;
    }

    /** 마인크래프트 한 틱(0.05초)만큼 진행한다. */
    public void tick(Level level) {
        syncTerrain(level);
        syncPlayers(level);
        prevPos = curPos;
        prevQuat = curQuat;
        sim.advance(0.05);
        snapshot();
    }

    /** 넘어진 뒤 처음 불리면 true. 알림을 한 번만 띄우는 데 쓴다. */
    public boolean consumeFallenEvent() {
        if (sim.fallen() && !fallenReported) {
            fallenReported = true;
            return true;
        }
        return false;
    }

    public boolean fallen() {
        return sim.fallen();
    }

    public void destroy() {
        physics.destroy();
    }

    public RobotModel model() {
        return physics.model();
    }

    // ------------------------------------------------------------ 좌표

    public Vec3 toMinecraft(double[] p) {
        return new Vec3(origin.x + p[0], origin.y + p[2], origin.z - p[1]);
    }

    public Vec3 origin() {
        return origin;
    }

    public Vec3 rootMinecraft() {
        return toMinecraft(physics.rootPosition());
    }

    // ------------------------------------------------------------ 지형

    private void syncTerrain(Level level) {
        BlockPos center = BlockPos.containing(rootMinecraft());
        ticksSinceTerrain++;
        if (center.equals(terrainCenter) && ticksSinceTerrain < 10) return;
        terrainCenter = center;
        ticksSinceTerrain = 0;
        physics.clearStaticBoxes();
        BlockPos.MutableBlockPos pos = new BlockPos.MutableBlockPos();
        for (int dx = -TERRAIN_RADIUS; dx <= TERRAIN_RADIUS; dx++) {
            for (int dz = -TERRAIN_RADIUS; dz <= TERRAIN_RADIUS; dz++) {
                for (int dy = -3; dy <= 2; dy++) {
                    pos.set(center.getX() + dx, center.getY() + dy, center.getZ() + dz);
                    BlockState state = level.getBlockState(pos);
                    if (state.isAir()) continue;
                    List<AABB> boxes = state.getCollisionShape(level, pos).toAabbs();
                    for (AABB b : boxes) addBox(b.move(pos));
                }
            }
        }
    }

    /**
     * 근처 플레이어의 몸을 움직이는 충돌 상자로 넣는다. 로봇은 틱이 끝난 뒤에 진행하므로, 상자를 플레이어의
     * 직전 틱 위치에 두고 이번 틱에 움직인 속도를 주면 물리 25스텝 동안 지금 위치까지 따라온다 (한 틱 늦게 재현).
     * 로봇이 플레이어에게 밀릴 뿐, 플레이어는 로봇에게 막히지 않는다.
     */
    private void syncPlayers(Level level) {
        physics.clearMovingBoxes();
        Vec3 root = rootMinecraft();
        for (Player player : level.players()) {
            if (player.isSpectator()) continue;
            Vec3 now = player.position();
            if (now.distanceToSqr(root) > PLAYER_RADIUS * PLAYER_RADIUS) continue;
            Vec3 before = new Vec3(player.xo, player.yo, player.zo);
            Vec3 vel = now.subtract(before).scale(20);
            if (vel.length() > PLAYER_MAX_SPEED) continue;
            AABB b = player.getBoundingBox().move(before.subtract(now));
            double cx = (b.minX + b.maxX) / 2 - origin.x;
            double cy = -((b.minZ + b.maxZ) / 2 - origin.z);
            double cz = (b.minY + b.maxY) / 2 - origin.y;
            physics.addMovingBox(cx, cy, cz, b.getXsize(), b.getZsize(), b.getYsize(), vel.x, -vel.z, vel.y);
        }
    }

    private void addBox(AABB b) {
        double cx = (b.minX + b.maxX) / 2 - origin.x;
        double cy = -((b.minZ + b.maxZ) / 2 - origin.z);
        double cz = (b.minY + b.maxY) / 2 - origin.y;
        physics.addStaticBox(cx, cy, cz, b.getXsize(), b.getZsize(), b.getYsize());
    }

    // ------------------------------------------------------------ 그리기 상태

    private void snapshot() {
        int n = physics.model().bodies.size();
        curPos = new double[n][];
        curQuat = new double[n][];
        for (int i = 0; i < n; i++) {
            curPos[i] = physics.linkPosition(i);
            curQuat[i] = Mat3.toQuat(physics.rotation(i));
        }
    }

    /** 보간한 몸 i의 위치 (물리 좌표). */
    public double[] renderPos(int i, float t) {
        double[] a = prevPos[i], b = curPos[i];
        return new double[] {a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t};
    }

    /** 보간한 몸 i의 사원수 (w, x, y, z), 물리 좌표. */
    public double[] renderQuat(int i, float t) {
        double[] a = prevQuat[i], b = curQuat[i];
        double dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
        double s = dot < 0 ? -1 : 1;
        double[] q = new double[4];
        double n = 0;
        for (int k = 0; k < 4; k++) {
            q[k] = a[k] + (s * b[k] - a[k]) * t;
            n += q[k] * q[k];
        }
        n = Math.sqrt(n);
        for (int k = 0; k < 4; k++) q[k] /= n;
        return q;
    }

    public String status() {
        Vec3 r = rootMinecraft();
        return String.format("%s | 골반 높이 %.2fm | 위치 %.1f %.1f %.1f | %s",
                mode.id, physics.rootPosition()[2] - lowestFootZ(), r.x, r.y, r.z, fallen() ? "넘어짐" : "서 있음");
    }

    private double lowestFootZ() {
        double z = Double.POSITIVE_INFINITY;
        RobotModel m = physics.model();
        for (int i = 0; i < m.bodies.size(); i++) {
            if (!m.bodies.get(i).contactSpheres.isEmpty()) z = Math.min(z, physics.linkPosition(i)[2]);
        }
        return z;
    }
}
