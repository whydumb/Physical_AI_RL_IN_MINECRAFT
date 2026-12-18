package com.whydumb.g1.core;

import java.io.DataInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.HashMap;
import java.util.Map;

/**
 * Unitree unitree_rl_gym이 공개한 G1 사전학습 정책(deploy/pre_train/g1/motion.pt)을 Java로 옮긴 것.
 * 구조: LSTM(47→64) → Linear(64→32) → ELU → Linear(32→12). PyTorch LSTM 게이트 순서(i, f, g, o)를 따른다.
 * 가중치는 tools/extract_torchscript_weights.py와 tools/pack_policy.py로 뽑은 policy.bin에서 읽는다.
 */
public final class LstmPolicy {
    private final int in;
    private final int hidden;
    private final float[] wih, whh, bih, bhh;
    private final float[] w0, b0, w2, b2;
    private final int mid, out;
    private final double[] h, c;

    public LstmPolicy(Map<String, float[]> t, Map<String, int[]> shapes) {
        int[] s = shapes.get("memory.weight_ih_l0");
        hidden = s[0] / 4;
        in = s[1];
        wih = t.get("memory.weight_ih_l0");
        whh = t.get("memory.weight_hh_l0");
        bih = t.get("memory.bias_ih_l0");
        bhh = t.get("memory.bias_hh_l0");
        w0 = t.get("actor.0.weight");
        b0 = t.get("actor.0.bias");
        w2 = t.get("actor.2.weight");
        b2 = t.get("actor.2.bias");
        mid = shapes.get("actor.0.weight")[0];
        out = shapes.get("actor.2.weight")[0];
        h = new double[hidden];
        c = new double[hidden];
    }

    public static LstmPolicy load(InputStream stream) throws IOException {
        DataInputStream inp = new DataInputStream(stream);
        byte[] magic = new byte[4];
        inp.readFully(magic);
        if (magic[0] != 'G' || magic[1] != '1' || magic[2] != 'P' || magic[3] != 'W') {
            throw new IOException("정책 파일 형식이 아닙니다");
        }
        int count = inp.readInt();
        Map<String, float[]> tensors = new HashMap<>();
        Map<String, int[]> shapes = new HashMap<>();
        for (int i = 0; i < count; i++) {
            String name = inp.readUTF();
            int dims = inp.readInt();
            int[] shape = new int[dims];
            int n = 1;
            for (int d = 0; d < dims; d++) {
                shape[d] = inp.readInt();
                n *= shape[d];
            }
            float[] data = new float[n];
            for (int k = 0; k < n; k++) data[k] = inp.readFloat();
            tensors.put(name, data);
            shapes.put(name, shape);
        }
        return new LstmPolicy(tensors, shapes);
    }

    public int inputSize() {
        return in;
    }

    public int outputSize() {
        return out;
    }

    public void reset() {
        java.util.Arrays.fill(h, 0);
        java.util.Arrays.fill(c, 0);
    }

    /** 관측 하나를 넣고 행동을 돌려준다. LSTM 상태는 안에 남는다. */
    public double[] act(double[] x) {
        int g4 = 4 * hidden;
        double[] gates = new double[g4];
        for (int r = 0; r < g4; r++) {
            double sum = bih[r] + bhh[r];
            int oi = r * in;
            for (int k = 0; k < in; k++) sum += wih[oi + k] * x[k];
            int oh = r * hidden;
            for (int k = 0; k < hidden; k++) sum += whh[oh + k] * h[k];
            gates[r] = sum;
        }
        for (int k = 0; k < hidden; k++) {
            double ig = sigmoid(gates[k]);
            double fg = sigmoid(gates[hidden + k]);
            double gg = Math.tanh(gates[2 * hidden + k]);
            double og = sigmoid(gates[3 * hidden + k]);
            c[k] = fg * c[k] + ig * gg;
            h[k] = og * Math.tanh(c[k]);
        }
        double[] a = new double[mid];
        for (int r = 0; r < mid; r++) {
            double sum = b0[r];
            for (int k = 0; k < hidden; k++) sum += w0[r * hidden + k] * h[k];
            a[r] = sum > 0 ? sum : Math.expm1(sum); // ELU(alpha=1)
        }
        double[] y = new double[out];
        for (int r = 0; r < out; r++) {
            double sum = b2[r];
            for (int k = 0; k < mid; k++) sum += w2[r * mid + k] * a[k];
            y[r] = sum;
        }
        return y;
    }

    private static double sigmoid(double v) {
        return 1.0 / (1.0 + Math.exp(-v));
    }
}
