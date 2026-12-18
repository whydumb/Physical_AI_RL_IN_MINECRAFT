package com.whydumb.g1.mod;

import net.neoforged.api.distmarker.Dist;
import net.neoforged.bus.api.IEventBus;
import net.neoforged.fml.common.Mod;
import net.neoforged.neoforge.common.NeoForge;

/**
 * G1 균형 모드. 클라이언트 전용: 물리와 균형 제어를 플레이어 컴퓨터에서 돌리고 그린다.
 * 명령: /g1 spawn [policy|stance|hold|off], /g1 push N [forward|back|left|right], /g1 mode, /g1 walk, /g1 status, /g1 clear.
 */
@Mod(value = G1BalanceMod.MODID, dist = Dist.CLIENT)
public final class G1BalanceMod {
    public static final String MODID = "g1balance";

    public G1BalanceMod(IEventBus modBus) {
        modBus.addListener(G1Client::onRegisterKeys);
        NeoForge.EVENT_BUS.addListener(G1Client::onClientTick);
        NeoForge.EVENT_BUS.addListener(G1Client::onSubmitGeometry);
        NeoForge.EVENT_BUS.addListener(G1Client::onRegisterCommands);
        if (G1SelfTest.ENABLED) {
            NeoForge.EVENT_BUS.addListener(G1SelfTest::onScreenInit);
            NeoForge.EVENT_BUS.addListener(G1SelfTest::onClientTick);
        }
    }
}
