package com.whydumb.g1.core;

import java.util.ArrayList;
import java.util.List;

/**
 * MuJoCo MJCF에서 읽은 로봇 구조. 길이는 미터, 각도는 라디안, z축이 위쪽이다.
 * 몸(링크)은 부모가 자식보다 앞에 오도록 나열된다.
 */
public final class RobotModel {

    /** 몸 하나. pos/quat는 부모 몸 좌표계 기준이다. */
    public static final class Body {
        public String name;
        public int parent = -1;
        public double[] pos = {0, 0, 0};
        public double[] quat = {1, 0, 0, 0};
        public double mass;
        public double[] inertialPos = {0, 0, 0};
        public double[] inertialQuat = {1, 0, 0, 0};
        public double[] diagInertia = {0, 0, 0};
        /** 부모와 잇는 회전 관절. 뿌리 몸(자유 관절)은 null. */
        public Joint joint;
        public final List<Sphere> contactSpheres = new ArrayList<>();
        public final List<Visual> visuals = new ArrayList<>();
    }

    public static final class Joint {
        public String name;
        public double[] axis = {0, 0, 1};
        public double lower = Double.NEGATIVE_INFINITY;
        public double upper = Double.POSITIVE_INFINITY;
        public double maxTorque = Double.POSITIVE_INFINITY;
        public double armature;
        public double damping;
        public double frictionLoss;
    }

    /** 몸 좌표계 기준 접촉용 구. */
    public static final class Sphere {
        public double radius;
        public double[] pos = {0, 0, 0};
    }

    /** 그리기용 메쉬. 몸 좌표계 기준. */
    public static final class Visual {
        public String mesh;
        public String file;
        public double[] pos = {0, 0, 0};
        public double[] quat = {1, 0, 0, 0};
        public float[] rgba = {0.7f, 0.7f, 0.7f, 1f};
    }

    public final List<Body> bodies = new ArrayList<>();

    /** 관절이 있는 몸의 순서. 정책 입출력 순서와 같다 (MJCF 순서). */
    public final List<Integer> jointBodies = new ArrayList<>();

    public int dof() {
        return jointBodies.size();
    }

    public Joint joint(int i) {
        return bodies.get(jointBodies.get(i)).joint;
    }

    public int indexOf(String bodyName) {
        for (int i = 0; i < bodies.size(); i++) {
            if (bodies.get(i).name.equals(bodyName)) return i;
        }
        return -1;
    }
}
