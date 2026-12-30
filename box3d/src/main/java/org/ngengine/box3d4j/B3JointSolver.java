package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3IsNormalized;
import static org.ngengine.box3d4j.B3.b3IsValidVec3;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3MulSub;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.B3WorldPort.BodySlot;
import org.ngengine.box3d4j.B3WorldPort.SolverState;

/**
 * Per-joint state shared by the graph and overflow passes of both backends.
 */
abstract class B3JointSolver {
    private static final SolverState STATIC = new SolverState();

    static {
        STATIC.deltaRotation.s = 1;
    }

    SolverState a;
    SolverState b;
    float massA;
    float massB;
    b3Matrix3 inertiaA;
    b3Matrix3 inertiaB;
    int indexA;
    int indexB;
    boolean fixed;
    boolean dynamicA;
    boolean dynamicB;

    final void prepare(BodySlot bodyA, BodySlot bodyB, SolverState sa, SolverState sb, b3Transform localA,
            b3Transform localB, boolean warm, float h) {
        a = sa == null ? STATIC : sa;
        b = sb == null ? STATIC : sb;
        dynamicA = sa != null && bodyA.type == b3_dynamicBody;
        dynamicB = sb != null && bodyB.type == b3_dynamicBody;
        massA = dynamicA ? bodyA.inverseMass : 0;
        massB = dynamicB ? bodyB.inverseMass : 0;
        inertiaA = dynamicA ? bodyA.worldInverseInertia : new b3Matrix3();
        inertiaB = dynamicB ? bodyB.worldInverseInertia : new b3Matrix3();
        prepareAxes(bodyA, bodyB, localA, localB, warm, h);
    }

    abstract void prepareAxes(BodySlot bodyA, BodySlot bodyB, b3Transform localA, b3Transform localB,
            boolean warm, float h);

    abstract void writeSnapshot(B3SnapshotWriter writer);

    abstract void readSnapshot(B3RecordingPort.WireReader reader);

    abstract void warmStart();

    abstract void solve(float h, boolean useBias);

    abstract b3Vec3 force(float invH);

    b3Vec3 torque(float invH) {
        return new b3Vec3();
    }

    final void applyLinear(b3Vec3 impulse) {
        if (dynamicA) {
            a.linearVelocity = b3MulSub(a.linearVelocity, massA, impulse);
        }
        if (dynamicB) {
            b.linearVelocity = b3MulAdd(b.linearVelocity, massB, impulse);
        }
    }

    final void applyAtAnchors(b3Vec3 impulse, b3Vec3 rA, b3Vec3 rB) {
        applyLinear(impulse);
        if (dynamicA) {
            a.angularVelocity = b3Sub(a.angularVelocity, b3MulMV(inertiaA, b3Cross(rA, impulse)));
        }
        if (dynamicB) {
            b.angularVelocity = b3Add(b.angularVelocity, b3MulMV(inertiaB, b3Cross(rB, impulse)));
        }
    }

    final float effectiveMass(b3Vec3 rA, b3Vec3 rB, b3Vec3 normal) {
        b3Vec3 rnA = b3Cross(rA, normal);
        b3Vec3 rnB = b3Cross(rB, normal);
        float k = massA + massB + b3Dot(rnA, b3MulMV(inertiaA, rnA)) + b3Dot(rnB, b3MulMV(inertiaB, rnB));
        return k > 0 ? 1.0f / k : 0;
    }

    static void checkVector(b3Vec3 value) {
        if (value == null || !b3IsValidVec3(value)) {
            throw new IllegalArgumentException("Expected a finite vector");
        }
    }

    static void checkNormal(b3Vec3 value) {
        checkVector(value);
        if (!b3IsNormalized(value)) {
            throw new IllegalArgumentException("Expected a unit normal");
        }
    }
}
