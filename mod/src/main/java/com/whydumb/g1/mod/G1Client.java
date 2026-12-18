package com.whydumb.g1.mod;

import com.whydumb.g1.core.G1Sim;
import com.whydumb.g1.core.LstmPolicy;
import com.whydumb.g1.core.RobotModel;
import com.mojang.blaze3d.platform.InputConstants;
import com.mojang.brigadier.CommandDispatcher;
import com.mojang.brigadier.arguments.DoubleArgumentType;
import com.mojang.brigadier.arguments.StringArgumentType;
import com.mojang.brigadier.context.CommandContext;
import java.util.ArrayList;
import java.util.List;
import net.minecraft.client.KeyMapping;
import net.minecraft.client.Minecraft;
import net.minecraft.client.player.LocalPlayer;
import net.minecraft.commands.CommandSourceStack;
import net.minecraft.commands.Commands;
import net.minecraft.commands.SharedSuggestionProvider;
import net.minecraft.core.BlockPos;
import net.minecraft.core.Direction;
import net.minecraft.network.chat.Component;
import net.minecraft.resources.Identifier;
import net.minecraft.world.level.Level;
import net.minecraft.world.phys.BlockHitResult;
import net.minecraft.world.phys.HitResult;
import net.minecraft.world.phys.Vec3;
import net.minecraft.world.phys.shapes.VoxelShape;
import net.neoforged.neoforge.client.event.ClientTickEvent;
import net.neoforged.neoforge.client.event.RegisterClientCommandsEvent;
import net.neoforged.neoforge.client.event.RegisterKeyMappingsEvent;
import net.neoforged.neoforge.client.event.SubmitCustomGeometryEvent;

/** 클라이언트에서 G1을 만들고, 매 틱 물리를 돌리고, 그리고, 명령을 받는다. */
public final class G1Client {
    private static final int MAX_ROBOTS = 8;
    private static final double KEY_PUSH_NEWTONS = 150;

    private static final List<G1Robot> ROBOTS = new ArrayList<>();
    private static RobotModel model;
    private static LstmPolicy policyWeights;
    private static G1Meshes.BodyMesh[] meshes;
    private static Level lastLevel;

    public static final KeyMapping.Category KEY_CATEGORY =
            new KeyMapping.Category(Identifier.fromNamespaceAndPath(G1BalanceMod.MODID, "main"));
    public static final KeyMapping PUSH_KEY = new KeyMapping("key.g1balance.push",
            InputConstants.KEY_G, KEY_CATEGORY);

    private G1Client() {}

    // ------------------------------------------------------------ 이벤트

    public static void onRegisterKeys(RegisterKeyMappingsEvent e) {
        e.registerCategory(KEY_CATEGORY);
        e.register(PUSH_KEY);
    }

    public static void onClientTick(ClientTickEvent.Post e) {
        Minecraft mc = Minecraft.getInstance();
        if (mc.level != lastLevel) {
            clear();
            lastLevel = mc.level;
        }
        if (mc.level == null || mc.player == null) return;
        while (PUSH_KEY.consumeClick()) pushNearest(mc.player, KEY_PUSH_NEWTONS);
        if (mc.isPaused()) return;
        for (int i = ROBOTS.size() - 1; i >= 0; i--) {
            G1Robot r = ROBOTS.get(i);
            r.tick(mc.level);
            if (r.rootMinecraft().y < mc.level.getMinY() - 16) {
                r.destroy();
                ROBOTS.remove(i);
                continue;
            }
            if (r.consumeFallenEvent()) {
                say(mc.player, "G1이 넘어졌어요 (" + r.mode().id + "). /g1 spawn으로 새로 세우거나 /g1 mode policy를 써 보세요.");
            }
        }
    }

    public static void onSubmitGeometry(SubmitCustomGeometryEvent e) {
        if (ROBOTS.isEmpty()) return;
        Minecraft mc = Minecraft.getInstance();
        if (meshes == null) meshes = G1Meshes.load(mc.getResourceManager(), model());
        float pt = mc.getDeltaTracker().getGameTimeDeltaPartialTick(false);
        G1Renderer.submit(ROBOTS, meshes, e.getSubmitNodeCollector(), e.getPoseStack(),
                e.getLevelRenderState().cameraRenderState.pos, pt);
    }

    public static void onRegisterCommands(RegisterClientCommandsEvent e) {
        register(e.getDispatcher());
    }

    // ------------------------------------------------------------ 명령

    private static void register(CommandDispatcher<CommandSourceStack> d) {
        String[] modes = {"policy", "stance", "hold", "off"};
        String[] dirs = {"forward", "back", "left", "right"};
        d.register(Commands.literal("g1")
                .then(Commands.literal("spawn")
                        .executes(c -> spawn(c, G1Robot.Mode.POLICY))
                        .then(Commands.argument("mode", StringArgumentType.word())
                                .suggests((c, b) -> SharedSuggestionProvider.suggest(modes, b))
                                .executes(c -> {
                                    G1Robot.Mode m = G1Robot.Mode.parse(StringArgumentType.getString(c, "mode"));
                                    return m == null ? badMode() : spawn(c, m);
                                })))
                .then(Commands.literal("mode")
                        .then(Commands.argument("mode", StringArgumentType.word())
                                .suggests((c, b) -> SharedSuggestionProvider.suggest(modes, b))
                                .executes(c -> {
                                    G1Robot.Mode m = G1Robot.Mode.parse(StringArgumentType.getString(c, "mode"));
                                    if (m == null) return badMode();
                                    ROBOTS.forEach(r -> r.setMode(m));
                                    say(player(), "균형 제어: " + m.id + " — " + m.description);
                                    return ROBOTS.size();
                                })))
                .then(Commands.literal("push")
                        .then(Commands.argument("newtons", DoubleArgumentType.doubleArg(0, 2000))
                                .executes(c -> push(c, "forward"))
                                .then(Commands.argument("direction", StringArgumentType.word())
                                        .suggests((c, b) -> SharedSuggestionProvider.suggest(dirs, b))
                                        .executes(c -> push(c, StringArgumentType.getString(c, "direction"))))))
                .then(Commands.literal("walk")
                        .then(Commands.argument("forward", DoubleArgumentType.doubleArg(-0.5, 1.0))
                                .executes(c -> walk(DoubleArgumentType.getDouble(c, "forward"), 0, 0))
                                .then(Commands.argument("left", DoubleArgumentType.doubleArg(-0.5, 0.5))
                                        .then(Commands.argument("turn", DoubleArgumentType.doubleArg(-1, 1))
                                                .executes(c -> walk(DoubleArgumentType.getDouble(c, "forward"),
                                                        DoubleArgumentType.getDouble(c, "left"),
                                                        DoubleArgumentType.getDouble(c, "turn")))))))
                .then(Commands.literal("stop").executes(c -> walk(0, 0, 0)))
                .then(Commands.literal("status").executes(c -> {
                    if (ROBOTS.isEmpty()) say(player(), "G1이 없어요. /g1 spawn으로 세워 보세요.");
                    for (int i = 0; i < ROBOTS.size(); i++) say(player(), "#" + (i + 1) + " " + ROBOTS.get(i).status());
                    return ROBOTS.size();
                }))
                .then(Commands.literal("clear").executes(c -> {
                    int n = ROBOTS.size();
                    clear();
                    say(player(), "G1 " + n + "대를 없앴어요.");
                    return n;
                })));
    }

    private static int badMode() {
        say(player(), "모드는 policy, stance, hold, off 중 하나예요.");
        return 0;
    }

    private static int spawn(CommandContext<CommandSourceStack> c, G1Robot.Mode mode) {
        Minecraft mc = Minecraft.getInstance();
        LocalPlayer player = mc.player;
        if (player == null || mc.level == null) return 0;
        if (ROBOTS.size() >= MAX_ROBOTS) {
            say(player, "G1은 " + MAX_ROBOTS + "대까지 세울 수 있어요. /g1 clear로 정리해 주세요.");
            return 0;
        }
        Vec3 ground = groundInFront(mc, player);
        if (ground == null) {
            say(player, "세울 바닥을 찾지 못했어요. 바닥을 바라보고 다시 해 보세요.");
            return 0;
        }
        // 로봇의 앞(+x 물리)이 플레이어를 보게 한다. 물리 y = -마크 z.
        Vec3 toPlayer = player.position().subtract(ground);
        double yaw = Math.atan2(-toPlayer.z, toPlayer.x);
        spawnAt(ground, yaw, mode);
        say(player, String.format("G1을 세웠어요 (%s — %s). G 키나 /g1 push 150 으로 밀어 보세요.",
                mode.id, mode.description));
        return 1;
    }

    /** ground는 바닥 윗면의 점, physicsYaw는 로봇이 바라볼 방향(물리 좌표, rad). */
    public static G1Robot spawnAt(Vec3 ground, double physicsYaw, G1Robot.Mode mode) {
        G1Robot robot = new G1Robot(model(), policy(), ground, physicsYaw, mode);
        ROBOTS.add(robot);
        return robot;
    }

    public static List<G1Robot> robots() {
        return ROBOTS;
    }

    /** 바라보는 블록 윗면, 없으면 앞쪽 3블록 아래로 내려가며 찾은 바닥. */
    private static Vec3 groundInFront(Minecraft mc, LocalPlayer player) {
        HitResult hit = mc.hitResult;
        if (hit instanceof BlockHitResult bh && hit.getType() == HitResult.Type.BLOCK
                && bh.getDirection() == Direction.UP && player.position().distanceTo(bh.getLocation()) < 12) {
            return topOf(mc.level, bh.getBlockPos(), bh.getLocation());
        }
        Vec3 look = player.getLookAngle();
        Vec3 h = new Vec3(look.x, 0, look.z);
        if (h.lengthSqr() < 1e-6) h = new Vec3(1, 0, 0);
        Vec3 p = player.position().add(h.normalize().scale(3));
        BlockPos pos = BlockPos.containing(p.x, player.getY() + 2, p.z);
        for (int i = 0; i < 8; i++, pos = pos.below()) {
            if (!mc.level.getBlockState(pos).getCollisionShape(mc.level, pos).isEmpty()
                    && mc.level.getBlockState(pos.above()).getCollisionShape(mc.level, pos.above()).isEmpty()) {
                return topOf(mc.level, pos, p);
            }
        }
        return null;
    }

    static Vec3 topOf(Level level, BlockPos pos, Vec3 at) {
        VoxelShape shape = level.getBlockState(pos).getCollisionShape(level, pos);
        double top = shape.isEmpty() ? 1.0 : shape.max(Direction.Axis.Y);
        return new Vec3(at.x, pos.getY() + top, at.z);
    }

    private static int push(CommandContext<CommandSourceStack> c, String dir) {
        LocalPlayer player = player();
        if (player == null) return 0;
        double n = DoubleArgumentType.getDouble(c, "newtons");
        Vec3 f = horizontalLook(player);
        Vec3 d = switch (dir.toLowerCase()) {
            case "back" -> f.scale(-1);
            case "left" -> new Vec3(f.z, 0, -f.x);
            case "right" -> new Vec3(-f.z, 0, f.x);
            default -> f;
        };
        for (G1Robot r : ROBOTS) r.push(d.x, d.z, n);
        say(player, String.format("G1 %d대를 %.0fN으로 0.1초 밀었어요.", ROBOTS.size(), n));
        return ROBOTS.size();
    }

    private static void pushNearest(LocalPlayer player, double newtons) {
        G1Robot best = null;
        double bestD = 8;
        for (G1Robot r : ROBOTS) {
            double d = r.rootMinecraft().distanceTo(player.getEyePosition());
            if (d < bestD) {
                bestD = d;
                best = r;
            }
        }
        if (best == null) {
            say(player, "8블록 안에 G1이 없어요.");
            return;
        }
        Vec3 f = horizontalLook(player);
        best.push(f.x, f.z, newtons);
    }

    private static int walk(double vx, double vy, double yawRate) {
        for (G1Robot r : ROBOTS) r.setWalkCommand(vx, vy, yawRate);
        say(player(), vx == 0 && vy == 0 && yawRate == 0
                ? "걷기를 멈추고 제자리에서 균형을 잡아요."
                : String.format("걷기 명령: 앞 %.2f m/s, 왼쪽 %.2f m/s, 회전 %.2f rad/s (policy 모드에서만)", vx, vy, yawRate));
        return ROBOTS.size();
    }

    // ------------------------------------------------------------ 도움

    private static Vec3 horizontalLook(LocalPlayer player) {
        Vec3 look = player.getLookAngle();
        Vec3 h = new Vec3(look.x, 0, look.z);
        return h.lengthSqr() < 1e-6 ? new Vec3(1, 0, 0) : h.normalize();
    }

    private static RobotModel model() {
        if (model == null) model = G1Sim.loadModel();
        return model;
    }

    private static LstmPolicy policy() {
        if (policyWeights == null) policyWeights = G1Sim.loadPolicy();
        return policyWeights;
    }

    private static LocalPlayer player() {
        return Minecraft.getInstance().player;
    }

    private static void say(LocalPlayer player, String text) {
        if (player != null) player.sendSystemMessage(Component.literal("[G1] " + text));
    }

    private static void clear() {
        ROBOTS.forEach(G1Robot::destroy);
        ROBOTS.clear();
    }
}
