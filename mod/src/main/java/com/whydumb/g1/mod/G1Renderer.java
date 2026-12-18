package com.whydumb.g1.mod;

import com.mojang.blaze3d.vertex.PoseStack;
import com.mojang.blaze3d.vertex.VertexConsumer;
import com.mojang.math.Axis;
import java.util.Collection;
import net.minecraft.client.Minecraft;
import net.minecraft.client.multiplayer.ClientLevel;
import net.minecraft.client.renderer.SubmitNodeCollector;
import net.minecraft.client.renderer.rendertype.RenderType;
import net.minecraft.client.renderer.rendertype.RenderTypes;
import net.minecraft.client.renderer.texture.OverlayTexture;
import net.minecraft.core.BlockPos;
import net.minecraft.resources.Identifier;
import net.minecraft.util.LightCoordsUtil;
import net.minecraft.world.level.LightLayer;
import net.minecraft.world.phys.Vec3;
import org.joml.Quaternionf;

/**
 * 로봇 몸마다 링크 위치·회전으로 옮겨 삼각형을 낸다(마인크래프트 26의 submit 방식).
 * entitySolid는 사각형 단위라 삼각형마다 마지막 꼭짓점을 한 번 더 넣는다.
 */
public final class G1Renderer {
    private static final Identifier WHITE = Identifier.fromNamespaceAndPath(G1BalanceMod.MODID, "textures/misc/white.png");

    private G1Renderer() {}

    /** cam은 카메라 위치(월드 좌표). poseStack은 단위 행렬에서 시작하며 카메라 기준 좌표를 쓴다. */
    public static void submit(Collection<G1Robot> robots, G1Meshes.BodyMesh[] meshes, SubmitNodeCollector out,
                              PoseStack ps, Vec3 cam, float partialTick) {
        ClientLevel level = Minecraft.getInstance().level;
        if (level == null || meshes == null || robots.isEmpty()) return;
        RenderType type = RenderTypes.entitySolid(WHITE);

        for (G1Robot robot : robots) {
            BlockPos lp = BlockPos.containing(robot.rootMinecraft().add(0, 0.5, 0));
            int light = LightCoordsUtil.pack(level.getBrightness(LightLayer.BLOCK, lp), level.getBrightness(LightLayer.SKY, lp));
            Vec3 o = robot.origin();
            ps.pushPose();
            ps.translate(o.x - cam.x, o.y - cam.y, o.z - cam.z);
            // 물리 좌표(z 위)를 마인크래프트 좌표(y 위)로: x축으로 -90도
            ps.rotate(Axis.XP.rotationDegrees(-90));
            for (int i = 0; i < meshes.length; i++) {
                G1Meshes.BodyMesh m = meshes[i];
                if (m.triangles() == 0) continue;
                double[] p = robot.renderPos(i, partialTick);
                double[] q = robot.renderQuat(i, partialTick);
                ps.pushPose();
                ps.translate(p[0], p[1], p[2]);
                ps.rotate(new Quaternionf((float) q[1], (float) q[2], (float) q[3], (float) q[0]));
                out.submitCustomGeometry(ps, type, (pose, vc) -> drawBody(vc, pose, m, light));
                ps.popPose();
            }
            ps.popPose();
        }
    }

    private static void drawBody(VertexConsumer vc, PoseStack.Pose pose, G1Meshes.BodyMesh m, int light) {
        float[] v = m.vertices, n = m.normals, c = m.colors;
        for (int t = 0, nt = m.triangles(); t < nt; t++) {
            int o = t * 9;
            float nx = n[t * 3], ny = n[t * 3 + 1], nz = n[t * 3 + 2];
            float r = c[t * 4], g = c[t * 4 + 1], b = c[t * 4 + 2], a = c[t * 4 + 3];
            for (int k = 0; k < 4; k++) {
                int vi = o + Math.min(k, 2) * 3;
                vc.addVertex(pose, v[vi], v[vi + 1], v[vi + 2])
                        .setColor(r, g, b, a)
                        .setUv(0, 0)
                        .setOverlay(OverlayTexture.NO_OVERLAY)
                        .setLight(light)
                        .setNormal(pose, nx, ny, nz);
            }
        }
    }
}
