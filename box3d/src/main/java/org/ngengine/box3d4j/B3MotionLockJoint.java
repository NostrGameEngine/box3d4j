package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3AddMM;
import static org.ngengine.box3d4j.B3.b3Blend2;
import static org.ngengine.box3d4j.B3.b3Blend3;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Det;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3DotQuat;
import static org.ngengine.box3d4j.B3.b3InvMulQuat;
import static org.ngengine.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3NegateQuat;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Solve2;
import static org.ngengine.box3d4j.B3.b3Solve3;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;

import java.util.Arrays;
import org.ngengine.box3d4j.B3WorldPort.BodySlot;
import org.ngengine.box3d4j.B3WorldPort.Softness;

/**
 * Solves the enabled translation axes as one block. The angular block leaves twist free.
 */
final class B3MotionLockJoint extends B3JointSolver {
    final boolean[] locked;
    boolean lockAngular;
    Softness softness;
    private BodySlot body;
    private b3Quat local;
    private b3Quat frameA;
    private b3Quat frameB;
    private b3Vec3 anchorA;
    private b3Vec3 anchorB;
    private b3Vec3 separation;
    private b3Vec3 perpX = new b3Vec3();
    private b3Vec3 perpY = new b3Vec3();
    private float angularX;
    private float angularY;
    private boolean diagonal;
    private final float[] linear = new float[3];
    private final int[] indices = new int[3];
    private final float[] rhs = new float[3];
    private final float[] impulse = new float[3];
    private final float[][] matrix = new float[3][3];
    private final b3Vec3[] axes = new b3Vec3[3];
    private final b3Vec3[] sA = new b3Vec3[3];
    private final b3Vec3[] sB = new b3Vec3[3];

    B3MotionLockJoint(b3MotionLockJointDef def) {
        locked = new boolean[] { def.lockLinearX, def.lockLinearY, def.lockLinearZ };
        lockAngular = def.lockAngularXY;
    }

    boolean linearEnabled(int axis) {
        if (axis < 0 || axis >= 3) {
            throw new IllegalArgumentException("Expected an axis from 0 to 2");
        }
        return locked[axis];
    }

    void enableLinear(int axis, boolean flag) {
        if (linearEnabled(axis) != flag) {
            locked[axis] = flag;
            linear[axis] = 0;
        }
    }

    void enableAngular(boolean flag) {
        if (flag != lockAngular) {
            lockAngular = flag;
            angularX = 0;
            angularY = 0;
        }
    }

    @Override
    b3Vec3 force(float invH) {
        if (body == null) {
            return new b3Vec3();
        }
        b3Vec3 force = b3MulSV(invH, new b3Vec3(linear[0], linear[1], linear[2]));
        return b3RotateVector(body.rotation, b3RotateVector(local, force));
    }

    @Override
    b3Vec3 torque(float invH) {
        return b3MulSV(invH, b3Blend2(angularX, perpX, angularY, perpY));
    }

    private static boolean zero(b3Matrix3 m) {
        return m.cx.x == 0 && m.cy.y == 0 && m.cz.z == 0;
    }

    @Override
    void prepareAxes(BodySlot bodyA, BodySlot bodyB, b3Transform localA, b3Transform localB,
            boolean warm, float h) {
        body = bodyA;
        local = localA.q;
        frameA = b3MulQuat(bodyA.rotation, localA.q);
        frameB = b3MulQuat(bodyB.rotation, localB.q);
        anchorA = b3RotateVector(bodyA.rotation, b3Sub(localA.p, bodyA.localCenter));
        anchorB = b3RotateVector(bodyB.rotation, b3Sub(localB.p, bodyB.localCenter));
        separation = b3SubPos(b3OffsetPos(bodyB.worldCenter, anchorB),
                b3OffsetPos(bodyA.worldCenter, anchorA));
        diagonal = zero(inertiaA) && (zero(inertiaB) || anchorB.x == 0 && anchorB.y == 0 && anchorB.z == 0);
        fixed = b3Det(b3AddMM(inertiaA, inertiaB)) < 1000.0f * Float.MIN_NORMAL;
        updateAxes(frameA, frameB);
        if (!warm) {
            Arrays.fill(linear, 0);
        }
        if (!warm || fixed) {
            angularX = 0;
            angularY = 0;
        }
    }

    private b3Quat updateAxes(b3Quat qa, b3Quat qb) {
        b3Quat relative = b3InvMulQuat(qa, b3DotQuat(qa, qb) < 0 ? b3NegateQuat(qb) : qb);
        perpX = B3WorldPort.parallelAxis(qa, relative, b3Vec3_axisX);
        perpY = B3WorldPort.parallelAxis(qa, relative, b3Vec3_axisY);
        return relative;
    }

    private b3Vec3 delta(b3Vec3 rA, b3Vec3 rB) {
        b3Vec3 dpA = b3Add(a.deltaPosition, b3Sub(rA, anchorA));
        b3Vec3 dpB = b3Add(b.deltaPosition, b3Sub(rB, anchorB));
        return b3Add(separation, b3Sub(dpB, dpA));
    }

    private void rotate(b3Vec3 torqueA, b3Vec3 torqueB) {
        if (dynamicA) {
            a.angularVelocity = b3Sub(a.angularVelocity, b3MulMV(inertiaA, torqueA));
        }
        if (dynamicB) {
            b.angularVelocity = b3Add(b.angularVelocity, b3MulMV(inertiaB, torqueB));
        }
    }

    @Override
    void writeSnapshot(B3SnapshotWriter w) {
        w.vec3OrZero(anchorA);
        w.quatOrZero(frameA);
        w.vec3OrZero(anchorB);
        w.quatOrZero(frameB);
        w.vec3OrZero(separation);
        w.f32(linear[0]);
        w.f32(linear[1]);
        w.f32(linear[2]);
        w.f32(angularX);
        w.f32(angularY);
        w.vec3(perpX);
        w.vec3(perpY);
        w.i32(indexA);
        w.i32(indexB);
        w.u8(locked[0] ? 1 : 0);
        w.u8(locked[1] ? 1 : 0);
        w.u8(locked[2] ? 1 : 0);
        w.u8(lockAngular ? 1 : 0);
        w.u8(diagonal ? 1 : 0);
    }

    @Override
    void readSnapshot(B3RecordingPort.WireReader r) {
        anchorA = r.vec3();
        frameA = r.quat();
        anchorB = r.vec3();
        frameB = r.quat();
        separation = r.vec3();
        linear[0] = r.f32();
        linear[1] = r.f32();
        linear[2] = r.f32();
        angularX = r.f32();
        angularY = r.f32();
        perpX = r.vec3();
        perpY = r.vec3();
        indexA = r.i32();
        indexB = r.i32();
        locked[0] = r.bool();
        locked[1] = r.bool();
        locked[2] = r.bool();
        lockAngular = r.bool();
        diagonal = r.bool();
    }

    @Override
    void warmStart() {
        b3Vec3 rA = b3RotateVector(a.deltaRotation, anchorA);
        b3Vec3 rB = b3RotateVector(b.deltaRotation, anchorB);
        b3Matrix3 m = b3MakeMatrixFromQuat(b3MulQuat(a.deltaRotation, frameA));
        b3Vec3 p = b3Blend3(linear[0], m.cx, linear[1], m.cy, linear[2], m.cz);
        b3Vec3 angular = b3Blend2(angularX, perpX, angularY, perpY);
        applyLinear(p);
        rotate(b3Add(b3Cross(b3Add(rA, delta(rA, rB)), p), angular), b3Add(b3Cross(rB, p), angular));
    }

    @Override
    void solve(float h, boolean useBias) {
        b3Quat qa = b3MulQuat(a.deltaRotation, frameA);
        float massScale = useBias ? softness.massScale : 1;
        float impulseScale = useBias ? softness.impulseScale : 0;
        float bias = useBias ? softness.biasRate : 0;
        if (lockAngular && !fixed) {
            b3Quat relative = updateAxes(qa, b3MulQuat(b.deltaRotation, frameB));
            b3Matrix3 sum = b3AddMM(inertiaA, inertiaB);
            b3Vec3 kx = b3MulMV(sum, perpX);
            float xy = b3Dot(perpY, kx);
            b3Matrix2 k = new b3Matrix2(new b3Vec2(b3Dot(perpX, kx), xy),
                    new b3Vec2(xy, b3Dot(perpY, b3MulMV(sum, perpY))));
            b3Vec3 w = b3Sub(b.angularVelocity, a.angularVelocity);
            b3Vec2 solution = b3Solve2(k, new b3Vec2(b3Dot(w, perpX) + bias * relative.v.x,
                    b3Dot(w, perpY) + bias * relative.v.y));
            float x = -massScale * solution.x - impulseScale * angularX;
            float y = -massScale * solution.y - impulseScale * angularY;
            angularX += x;
            angularY += y;
            b3Vec3 angular = b3Blend2(x, perpX, y, perpY);
            rotate(angular, angular);
        }
        int count = 0;
        for (int i = 0; i < 3; ++i) {
            if (locked[i]) {
                indices[count++] = i;
            }
        }
        if (count == 0) {
            return;
        }
        b3Vec3 rA = b3RotateVector(a.deltaRotation, anchorA);
        b3Vec3 rB = b3RotateVector(b.deltaRotation, anchorB);
        b3Vec3 d = delta(rA, rB);
        b3Vec3 rAd = b3Add(rA, d);
        b3Matrix3 frame = b3MakeMatrixFromQuat(qa);
        b3Vec3 vRel = b3Sub(b3Add(b.linearVelocity, b3Cross(b.angularVelocity, rB)),
                b3Add(a.linearVelocity, b3Cross(a.angularVelocity, rAd)));
        for (int i = 0; i < count; ++i) {
            b3Vec3 axis = indices[i] == 0 ? frame.cx : indices[i] == 1 ? frame.cy : frame.cz;
            axes[i] = axis;
            sA[i] = b3Cross(rAd, axis);
            sB[i] = b3Cross(rB, axis);
            rhs[i] = b3Dot(vRel, axis) + bias * b3Dot(d, axis);
        }
        float mass = massA + massB;
        if (!diagonal) {
            solveBlock(count, mass);
        }
        float inverse = mass > 0 ? 1.0f / mass : 0;
        b3Vec3 p = new b3Vec3();
        b3Vec3 la = new b3Vec3();
        b3Vec3 lb = new b3Vec3();
        for (int i = 0; i < count; ++i) {
            float delta = diagonal ? -massScale * inverse * rhs[i] : -massScale * impulse[i];
            delta -= impulseScale * linear[indices[i]];
            linear[indices[i]] += delta;
            p = b3MulAdd(p, delta, axes[i]);
            la = b3MulAdd(la, delta, sA[i]);
            lb = b3MulAdd(lb, delta, sB[i]);
        }
        applyLinear(p);
        if (!diagonal) {
            rotate(la, lb);
        }
    }

    private void solveBlock(int count, float mass) {
        for (int i = 0; i < count; ++i) {
            b3Vec3 ia = b3MulMV(inertiaA, sA[i]);
            b3Vec3 ib = b3MulMV(inertiaB, sB[i]);
            for (int j = i; j < count; ++j) {
                float k = b3Dot(sA[j], ia) + b3Dot(sB[j], ib);
                if (i == j) {
                    k += mass;
                }
                matrix[i][j] = k;
                matrix[j][i] = k;
            }
        }
        if (count == 1) {
            impulse[0] = matrix[0][0] > 0 ? rhs[0] / matrix[0][0] : 0;
        } else if (count == 2) {
            b3Matrix2 k = new b3Matrix2(new b3Vec2(matrix[0][0], matrix[1][0]),
                    new b3Vec2(matrix[0][1], matrix[1][1]));
            b3Vec2 result = b3Solve2(k, new b3Vec2(rhs[0], rhs[1]));
            impulse[0] = result.x;
            impulse[1] = result.y;
        } else {
            b3Matrix3 k = new b3Matrix3(column(0), column(1), column(2));
            b3Vec3 result = b3Solve3(k, new b3Vec3(rhs[0], rhs[1], rhs[2]));
            impulse[0] = result.x;
            impulse[1] = result.y;
            impulse[2] = result.z;
        }
    }

    private b3Vec3 column(int index) {
        return new b3Vec3(matrix[0][index], matrix[1][index], matrix[2][index]);
    }
}
