package com.whydumb.g1.mod;

import net.minecraft.client.Minecraft;
import net.minecraft.client.Screenshot;
import net.minecraft.client.gui.screens.TitleScreen;
import net.minecraft.core.BlockPos;
import net.minecraft.core.registries.Registries;
import net.minecraft.world.Difficulty;
import net.minecraft.world.level.GameType;
import net.minecraft.world.level.LevelSettings;
import net.minecraft.world.level.WorldDataConfiguration;
import net.minecraft.world.level.levelgen.WorldOptions;
import net.minecraft.world.level.levelgen.presets.WorldPresets;
import net.minecraft.world.phys.Vec3;
import net.neoforged.neoforge.client.event.ClientTickEvent;
import net.neoforged.neoforge.client.event.ScreenEvent;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

/**
 * 개발용 자동 시험. -Dg1balance.selftest=true일 때만 동작한다: 평지 월드를 만들고 G1 두 대(policy, stance)를
 * 세운 뒤 밀어 보고, 상태를 로그에 남기고 스크린샷 두 장을 찍은 다음 게임을 끈다.
 */
public final class G1SelfTest {
    private static final Logger LOG = LoggerFactory.getLogger("g1balance-selftest");
    public static final boolean ENABLED = Boolean.getBoolean("g1balance.selftest");

    private static boolean worldRequested;
    private static int ticks;

    private G1SelfTest() {}

    public static void onScreenInit(ScreenEvent.Init.Post e) {
        if (!ENABLED || worldRequested || !(e.getScreen() instanceof TitleScreen)) return;
        worldRequested = true;
        Minecraft mc = Minecraft.getInstance();
        String name = "g1selftest-" + System.currentTimeMillis();
        LevelSettings settings = new LevelSettings(name, GameType.CREATIVE,
                new LevelSettings.DifficultySettings(Difficulty.PEACEFUL, false, false), true, WorldDataConfiguration.DEFAULT);
        LOG.info("SELFTEST 평지 월드 생성: {}", name);
        mc.createWorldOpenFlows().createFreshLevel(name, settings, new WorldOptions(42L, false, false),
                reg -> reg.lookupOrThrow(Registries.WORLD_PRESET).getOrThrow(WorldPresets.FLAT).value()
                        .createWorldDimensions(),
                e.getScreen());
    }

    public static void onClientTick(ClientTickEvent.Post e) {
        if (!ENABLED) return;
        Minecraft mc = Minecraft.getInstance();
        if (mc.level == null || mc.player == null || mc.isPaused()) return;
        ticks++;
        var player = mc.player;
        if (ticks == 40) {
            if (!mc.gui.hud.isHidden()) mc.gui.hud.toggle();
            player.setYRot(-90f); // +x(동쪽)을 본다
            player.setXRot(12f);
            Vec3 base = player.position();
            G1Robot a = spawnOnGround(mc, base.add(3.5, 0, -0.9), G1Robot.Mode.POLICY);
            G1Robot b = spawnOnGround(mc, base.add(3.5, 0, 0.9), G1Robot.Mode.STANCE);
            LOG.info("SELFTEST 소환 policy={} stance={}", a != null, b != null);
        }
        if (ticks > 40 && ticks % 20 == 0) {
            var robots = G1Client.robots();
            for (int i = 0; i < robots.size(); i++) LOG.info("SELFTEST t={} #{} {}", ticks, i, robots.get(i).status());
        }
        if (ticks == 100) shot(mc, "g1_selftest_standing.png");
        if (ticks == 110) {
            for (G1Robot r : G1Client.robots()) r.push(1, 0, 150); // 로봇의 뒤쪽(+x)으로 150N
            LOG.info("SELFTEST 150N으로 밀었음");
        }
        if (ticks == 200) shot(mc, "g1_selftest_after_push.png");
        if (ticks == 220) {
            LOG.info("SELFTEST 끝");
            mc.stop();
        }
    }

    private static G1Robot spawnOnGround(Minecraft mc, Vec3 at, G1Robot.Mode mode) {
        BlockPos pos = BlockPos.containing(at.x, at.y + 2, at.z);
        for (int i = 0; i < 8; i++, pos = pos.below()) {
            if (!mc.level.getBlockState(pos).getCollisionShape(mc.level, pos).isEmpty()) {
                Vec3 ground = G1Client.topOf(mc.level, pos, at);
                return G1Client.spawnAt(ground, Math.PI, mode); // 플레이어(-x)를 본다
            }
        }
        return null;
    }

    private static void shot(Minecraft mc, String name) {
        Screenshot.grab(mc.gameDirectory, name, mc.gameRenderer.mainRenderTarget(), 1,
                msg -> LOG.info("SELFTEST 스크린샷: {}", msg.getString()));
    }
}
