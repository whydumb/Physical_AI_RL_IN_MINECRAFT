package com.whydumb.g1.mod;

import com.whydumb.g1.core.Mat3;
import com.whydumb.g1.core.RobotModel;
import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Optional;
import net.minecraft.resources.Identifier;
import net.minecraft.server.packs.resources.Resource;
import net.minecraft.server.packs.resources.ResourceManager;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

/**
 * 몸마다 그릴 삼각형을 링크 좌표계로 미리 바꿔 둔다.
 * 메쉬는 Unitree G1 STL을 tools/decimate_stl.py로 줄인 것 (assets/g1balance/g1/meshes).
 */
public final class G1Meshes {
    private static final Logger LOG = LoggerFactory.getLogger("g1balance");

    /** 몸 하나의 삼각형들: 9개씩 꼭짓점 좌표, 3개씩 법선, 4개씩 색. */
    public static final class BodyMesh {
        public float[] vertices = new float[0];
        public float[] normals = new float[0];
        public float[] colors = new float[0];

        public int triangles() {
            return normals.length / 3;
        }
    }

    private G1Meshes() {}

    public static BodyMesh[] load(ResourceManager resources, RobotModel model) {
        BodyMesh[] out = new BodyMesh[model.bodies.size()];
        for (int i = 0; i < out.length; i++) {
            RobotModel.Body body = model.bodies.get(i);
            List<float[]> verts = new ArrayList<>();
            List<float[]> norms = new ArrayList<>();
            List<float[]> cols = new ArrayList<>();
            for (RobotModel.Visual v : body.visuals) {
                float[] tri = readStl(resources, v.file);
                if (tri == null) continue;
                double[] r = Mat3.fromQuat(v.quat);
                float[] tv = new float[tri.length];
                for (int k = 0; k < tri.length; k += 3) {
                    double[] p = Mat3.add(Mat3.apply(r, new double[] {tri[k], tri[k + 1], tri[k + 2]}), v.pos);
                    tv[k] = (float) p[0];
                    tv[k + 1] = (float) p[1];
                    tv[k + 2] = (float) p[2];
                }
                int nt = tv.length / 9;
                float[] tn = new float[nt * 3];
                float[] tc = new float[nt * 4];
                for (int t = 0; t < nt; t++) {
                    int o = t * 9;
                    float ux = tv[o + 3] - tv[o], uy = tv[o + 4] - tv[o + 1], uz = tv[o + 5] - tv[o + 2];
                    float wx = tv[o + 6] - tv[o], wy = tv[o + 7] - tv[o + 1], wz = tv[o + 8] - tv[o + 2];
                    float nx = uy * wz - uz * wy, ny = uz * wx - ux * wz, nz = ux * wy - uy * wx;
                    float len = (float) Math.sqrt(nx * nx + ny * ny + nz * nz);
                    if (len < 1e-12f) len = 1;
                    tn[t * 3] = nx / len;
                    tn[t * 3 + 1] = ny / len;
                    tn[t * 3 + 2] = nz / len;
                    System.arraycopy(v.rgba, 0, tc, t * 4, 4);
                }
                verts.add(tv);
                norms.add(tn);
                cols.add(tc);
            }
            BodyMesh m = new BodyMesh();
            m.vertices = concat(verts);
            m.normals = concat(norms);
            m.colors = concat(cols);
            out[i] = m;
        }
        return out;
    }

    private static float[] readStl(ResourceManager resources, String file) {
        Identifier rl = Identifier.fromNamespaceAndPath(G1BalanceMod.MODID,
                "g1/meshes/" + file.toLowerCase(Locale.ROOT));
        Optional<Resource> res = resources.getResource(rl);
        if (res.isEmpty()) {
            LOG.warn("G1 메쉬가 없습니다: {}", rl);
            return null;
        }
        try (InputStream in = res.get().open()) {
            ByteBuffer buf = ByteBuffer.wrap(in.readAllBytes()).order(ByteOrder.LITTLE_ENDIAN);
            int n = buf.getInt(80);
            float[] out = new float[n * 9];
            for (int t = 0; t < n; t++) {
                int o = 84 + t * 50 + 12; // 법선 12바이트는 건너뛴다
                for (int k = 0; k < 9; k++) out[t * 9 + k] = buf.getFloat(o + k * 4);
            }
            return out;
        } catch (IOException | IndexOutOfBoundsException e) {
            LOG.warn("G1 메쉬를 읽지 못했습니다: {}", rl, e);
            return null;
        }
    }

    private static float[] concat(List<float[]> parts) {
        int n = 0;
        for (float[] p : parts) n += p.length;
        float[] out = new float[n];
        int o = 0;
        for (float[] p : parts) {
            System.arraycopy(p, 0, out, o, p.length);
            o += p.length;
        }
        return out;
    }
}
