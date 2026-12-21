package com.whydumb.g1.core;

import java.util.ArrayList;
import java.util.List;
import org.ode4j.math.DMatrix3;
import org.ode4j.math.DMatrix3C;
import org.ode4j.math.DQuaternionC;
import org.ode4j.math.DVector3C;
import org.ode4j.ode.DBody;
import org.ode4j.ode.DContact;
import org.ode4j.ode.DContactBuffer;
import org.ode4j.ode.DGeom;
import org.ode4j.ode.DHingeJoint;
import org.ode4j.ode.DJoint;
import org.ode4j.ode.DJointGroup;
import org.ode4j.ode.DMass;
import org.ode4j.ode.DSpace;
import org.ode4j.ode.DWorld;
import org.ode4j.ode.OdeConstants;
import org.ode4j.ode.OdeHelper;

/**
 * RobotModel을 ODE(ode4j) 강체와 경첩 관절로 만든다. z축이 위, 단위는 미터.
 *
 * <p>MuJoCo와 맞추려고 한 점:
 * <ul>
 *   <li>관절 armature(모터 회전자 관성)는 자식 몸의 관성 텐서에 축 방향으로 더한다.</li>
 *   <li>frictionloss는 ODE 경첩 모터(목표 속도 0, 최대 힘 = frictionloss)로 흉내 낸다.</li>
 *   <li>damping은 토크로 직접 더한다.</li>
 *   <li>발바닥 접촉은 MJCF와 같은 위치의 작은 구 4개다.</li>
 * </ul>
 */
public final class G1Physics {

    public static final double DT = 0.002;
    private static final long ROBOT_BITS = 1;
    private static final long TERRAIN_BITS = 2;
    private static final int MAX_CONTACTS = 4;

    /** 접촉 강도. MuJoCo 기본 solref(0.02, 1)에 가깝게 맞춘 값. */
    public double contactErp = 0.2;
    public double contactCfm = 1e-4;
    public double friction = 1.0;

    private static boolean odeReady;

    private final RobotModel model;
    private final DWorld world;
    private final DSpace space;
    private final DJointGroup contactGroup;
    private final DBody[] bodies;
    private final DHingeJoint[] joints;
    private final List<DGeom> terrain = new ArrayList<>();
    private final List<DBody> movingBodies = new ArrayList<>();
    private final List<DGeom> movingGeoms = new ArrayList<>();
    private DGeom groundPlane;
    private int contactCount;
    private final boolean[] bodyContact;

    /** 링크 원점에서 질량 중심까지 (몸 좌표계). 그리기에 쓴다. */
    private final double[][] comOffset;

    /**
     * (x, y, z)는 로봇이 설 바닥 위의 점, yaw는 바라보는 방향(rad). 모든 관절각 0인 자세로 만들어지며,
     * 이때 발바닥이 바닥에 닿도록 MJCF의 골반 높이(0.793m)가 더해진다.
     */
    public G1Physics(RobotModel model, double x, double y, double z, double yaw) {
        synchronized (G1Physics.class) {
            if (!odeReady) {
                OdeHelper.initODE2(0);
                odeReady = true;
            }
        }
        this.model = model;
        world = OdeHelper.createWorld();
        world.setGravity(0, 0, -9.81);
        world.setERP(0.2);
        world.setCFM(1e-6);
        world.setAutoDisableFlag(false);
        space = OdeHelper.createHashSpace();
        contactGroup = OdeHelper.createJointGroup();

        int n = model.bodies.size();
        bodies = new DBody[n];
        joints = new DHingeJoint[n];
        comOffset = new double[n][];
        bodyContact = new boolean[n];
        double[][] linkPos = new double[n][];
        double[][] linkRot = new double[n][];

        for (int i = 0; i < n; i++) {
            RobotModel.Body b = model.bodies.get(i);
            double[] rel = Mat3.fromQuat(b.quat);
            if (b.parent < 0) {
                linkRot[i] = Mat3.mul(Mat3.rotZ(yaw), rel);
                linkPos[i] = Mat3.add(new double[] {x, y, z}, Mat3.apply(Mat3.rotZ(yaw), b.pos));
            } else {
                linkRot[i] = Mat3.mul(linkRot[b.parent], rel);
                linkPos[i] = Mat3.add(linkPos[b.parent], Mat3.apply(linkRot[b.parent], b.pos));
            }

            // 관성: 관성 주축 회전 Ri, I = Ri diag Ri^T (링크 좌표계, 질량 중심 기준)
            double[] ri = Mat3.fromQuat(b.inertialQuat);
            double[] d = b.diagInertia;
            double[] inertia = Mat3.mul(Mat3.mul(ri, new double[] {d[0], 0, 0, 0, d[1], 0, 0, 0, d[2]}),
                    Mat3.transpose(ri));
            if (b.joint != null && b.joint.armature > 0) {
                double[] a = normalize(b.joint.axis);
                for (int r = 0; r < 3; r++) {
                    for (int c = 0; c < 3; c++) inertia[r * 3 + c] += b.joint.armature * a[r] * a[c];
                }
            }
            comOffset[i] = b.inertialPos.clone();

            DBody body = OdeHelper.createBody(world);
            DMass mass = OdeHelper.createMass();
            mass.setParameters(Math.max(b.mass, 1e-3), 0, 0, 0,
                    inertia[0], inertia[4], inertia[8], inertia[1], inertia[2], inertia[5]);
            body.setMass(mass);
            double[] com = Mat3.add(linkPos[i], Mat3.apply(linkRot[i], b.inertialPos));
            body.setPosition(com[0], com[1], com[2]);
            body.setRotation(toOde(linkRot[i]));
            body.setData(i);
            bodies[i] = body;

            for (RobotModel.Sphere s : b.contactSpheres) {
                DGeom g = OdeHelper.createSphere(space, s.radius);
                attach(g, body, s.pos, b.inertialPos);
            }
            // 넘어졌을 때 땅을 뚫지 않도록 질량 중심에 구를 하나씩 둔다 (서 있을 때는 땅에 닿지 않는다).
            double r = b.parent < 0 ? 0.12 : (b.name.contains("ankle") ? 0.0 : 0.045);
            if (r > 0) {
                DGeom g = OdeHelper.createSphere(space, r);
                attach(g, body, b.inertialPos, b.inertialPos);
            }

            if (b.joint != null) {
                DHingeJoint j = OdeHelper.createHingeJoint(world);
                j.attach(body, bodies[b.parent]);
                j.setAnchor(linkPos[i][0], linkPos[i][1], linkPos[i][2]);
                double[] axis = Mat3.apply(linkRot[i], normalize(b.joint.axis));
                j.setAxis(axis[0], axis[1], axis[2]);
                if (Double.isFinite(b.joint.lower)) j.setParamLoStop(b.joint.lower);
                if (Double.isFinite(b.joint.upper)) j.setParamHiStop(b.joint.upper);
                if (b.joint.frictionLoss > 0) {
                    j.setParamVel(0);
                    j.setParamFMax(b.joint.frictionLoss);
                }
                joints[i] = j;
            }
        }
    }

    private void attach(DGeom g, DBody body, double[] linkLocal, double[] comInLink) {
        g.setBody(body);
        g.setOffsetPosition(linkLocal[0] - comInLink[0], linkLocal[1] - comInLink[1], linkLocal[2] - comInLink[2]);
        g.setCategoryBits(ROBOT_BITS);
        g.setCollideBits(TERRAIN_BITS);
    }

    // ---------------------------------------------------------------- 지형

    /** 무한 평면 바닥 (테스트용). */
    public void setGroundPlane(double height) {
        if (groundPlane != null) groundPlane.destroy();
        groundPlane = OdeHelper.createPlane(space, 0, 0, 1, height);
        groundPlane.setCategoryBits(TERRAIN_BITS);
        groundPlane.setCollideBits(ROBOT_BITS);
    }

    /** 고정된 상자 하나 (마인크래프트 블록). 중심과 크기. */
    public void addStaticBox(double cx, double cy, double cz, double sx, double sy, double sz) {
        DGeom box = OdeHelper.createBox(space, sx, sy, sz);
        box.setPosition(cx, cy, cz);
        box.setCategoryBits(TERRAIN_BITS);
        box.setCollideBits(ROBOT_BITS);
        terrain.add(box);
    }

    public void clearStaticBoxes() {
        for (DGeom g : terrain) g.destroy();
        terrain.clear();
    }

    /**
     * 정해진 속도로 움직이는 상자 (플레이어 몸). 로봇을 밀지만 로봇에게 밀리지는 않는다 (kinematic).
     * 중심·크기(m)와 속도(m/s). 속도를 다시 정하기 전까지 그 속도로 계속 움직인다. 반환값은 상자 번호.
     */
    public int addMovingBox(double cx, double cy, double cz, double sx, double sy, double sz,
            double vx, double vy, double vz) {
        DBody body = OdeHelper.createBody(world);
        body.setKinematic();
        body.setPosition(cx, cy, cz);
        body.setLinearVel(vx, vy, vz);
        DGeom box = OdeHelper.createBox(space, sx, sy, sz);
        box.setBody(body);
        box.setCategoryBits(TERRAIN_BITS);
        box.setCollideBits(ROBOT_BITS);
        movingBodies.add(body);
        movingGeoms.add(box);
        return movingBodies.size() - 1;
    }

    /** 움직이는 상자의 위치와 속도를 다시 정한다. */
    public void setMovingBox(int index, double cx, double cy, double cz, double vx, double vy, double vz) {
        DBody body = movingBodies.get(index);
        body.setPosition(cx, cy, cz);
        body.setLinearVel(vx, vy, vz);
    }

    public int movingBoxCount() {
        return movingBodies.size();
    }

    public void clearMovingBoxes() {
        for (DGeom g : movingGeoms) g.destroy();
        for (DBody b : movingBodies) b.destroy();
        movingGeoms.clear();
        movingBodies.clear();
    }

    // ---------------------------------------------------------------- 시뮬레이션

    /** 관절 토크(관절 순서, Nm)를 걸고 DT만큼 진행한다. 토크는 관절 한계로 자른다. */
    public void step(double[] torques) {
        for (int k = 0; k < model.dof(); k++) {
            int bi = model.jointBodies.get(k);
            RobotModel.Joint j = model.joint(k);
            double tau = torques == null ? 0 : torques[k];
            tau = Math.max(-j.maxTorque, Math.min(j.maxTorque, tau));
            tau -= j.damping * joints[bi].getAngleRate();
            joints[bi].addTorque(tau);
        }
        contactCount = 0;
        java.util.Arrays.fill(bodyContact, false);
        space.collide(null, this::nearCallback);
        world.step(DT);
        contactGroup.empty();
    }

    private void nearCallback(Object data, DGeom o1, DGeom o2) {
        DBody b1 = o1.getBody();
        DBody b2 = o2.getBody();
        // 로봇 geom은 지형·움직이는 상자와만 부딪힌다 (category/collide 비트). 로봇끼리는 여기 오지 않는다.
        DContactBuffer contacts = new DContactBuffer(MAX_CONTACTS);
        int n = OdeHelper.collide(o1, o2, MAX_CONTACTS, contacts.getGeomBuffer());
        for (int i = 0; i < n; i++) {
            DContact c = contacts.get(i);
            c.surface.mode = OdeConstants.dContactSoftERP | OdeConstants.dContactSoftCFM | OdeConstants.dContactApprox1;
            c.surface.mu = friction;
            c.surface.soft_erp = contactErp;
            c.surface.soft_cfm = contactCfm;
            DJoint cj = OdeHelper.createContactJoint(world, contactGroup, c);
            cj.attach(b1, b2);
            contactCount++;
            // 발 접촉 상태는 고정 지형(몸이 없는 geom)에 닿은 것만 센다.
            if (b1 == null && b2.getData() instanceof Integer idx) bodyContact[idx] = true;
            if (b2 == null && b1.getData() instanceof Integer idx) bodyContact[idx] = true;
        }
    }

    // ---------------------------------------------------------------- 상태 읽기

    public RobotModel model() {
        return model;
    }

    public int contactCount() {
        return contactCount;
    }

    /** 몸 i가 마지막 스텝에서 지형에 닿았는지. 발 접촉 상태를 볼 때 쓴다. */
    public boolean bodyInContact(int i) {
        return bodyContact[i];
    }

    public double jointAngle(int k) {
        return joints[model.jointBodies.get(k)].getAngle();
    }

    public double jointRate(int k) {
        return joints[model.jointBodies.get(k)].getAngleRate();
    }

    /** 뿌리 몸(골반)의 링크 원점 위치. */
    public double[] rootPosition() {
        return linkPosition(0);
    }

    /** 몸 i의 링크 원점 위치 (월드). */
    public double[] linkPosition(int i) {
        DVector3C p = bodies[i].getPosition();
        double[] r = rotation(i);
        double[] off = Mat3.apply(r, comOffset[i]);
        return new double[] {p.get0() - off[0], p.get1() - off[1], p.get2() - off[2]};
    }

    /** 몸 i의 회전 행렬 (링크 좌표계 → 월드). */
    public double[] rotation(int i) {
        DMatrix3C m = bodies[i].getRotation();
        return new double[] {
            m.get00(), m.get01(), m.get02(),
            m.get10(), m.get11(), m.get12(),
            m.get20(), m.get21(), m.get22()
        };
    }

    /** 뿌리 몸의 사원수 (w, x, y, z). */
    public double[] rootQuat() {
        DQuaternionC q = bodies[0].getQuaternion();
        return new double[] {q.get0(), q.get1(), q.get2(), q.get3()};
    }

    /** 뿌리 몸의 각속도 (몸 좌표계). MuJoCo 자유 관절 qvel[3:6]과 같은 뜻. */
    public double[] rootAngularVelocityLocal() {
        DVector3C w = bodies[0].getAngularVel();
        return Mat3.applyT(rotation(0), new double[] {w.get0(), w.get1(), w.get2()});
    }

    public double[] rootLinearVelocity() {
        DVector3C v = bodies[0].getLinearVel();
        return new double[] {v.get0(), v.get1(), v.get2()};
    }

    /** 뿌리 몸 질량 중심에 힘을 건다 (월드 좌표, N). 한 스텝 동안만 유효하다. */
    public void pushRoot(double fx, double fy, double fz) {
        bodies[0].addForce(fx, fy, fz);
    }

    public double totalMass() {
        double m = 0;
        for (RobotModel.Body b : model.bodies) m += b.mass;
        return m;
    }

    public void destroy() {
        clearStaticBoxes();
        clearMovingBoxes();
        if (groundPlane != null) groundPlane.destroy();
        contactGroup.destroy();
        space.destroy();
        world.destroy();
    }

    private static double[] normalize(double[] v) {
        double n = Math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        return new double[] {v[0] / n, v[1] / n, v[2] / n};
    }

    private static DMatrix3 toOde(double[] m) {
        return new DMatrix3(m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8]);
    }
}
