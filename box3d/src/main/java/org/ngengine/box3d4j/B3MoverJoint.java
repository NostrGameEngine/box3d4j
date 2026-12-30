package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Blend2;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Sub;

import org.ngengine.box3d4j.B3WorldPort.BodySlot;

/**
 * Tracks relative velocity in the XZ plane of frame B without applying torque.
 */
final class B3MoverJoint extends B3JointSolver {
    b3Vec3 linearVelocity;
    float maxForce;
    private b3Vec3 axisX = new b3Vec3();
    private b3Vec3 axisZ = new b3Vec3();
    private float linearMass;
    float impulseX;
    float impulseZ;

    B3MoverJoint(b3MoverJointDef def) {
        checkVector(def.linearVelocity);
        B3WorldPort.checkJointParameter(def.maxForce);
        linearVelocity = def.linearVelocity.copy();
        maxForce = def.maxForce;
    }

    @Override
    void prepareAxes(BodySlot bodyA, BodySlot bodyB, b3Transform localA, b3Transform localB,
            boolean warm, float h) {
        b3Matrix3 axes = b3MakeMatrixFromQuat(b3MulQuat(bodyB.rotation, localB.q));
        axisX = axes.cx;
        axisZ = axes.cz;
        float k = massA + massB;
        linearMass = k > 0 ? 1.0f / k : 0;
        if (!warm) {
            impulseX = 0;
            impulseZ = 0;
        }
    }

    @Override
    void writeSnapshot(B3SnapshotWriter w) {
        w.vec3(linearVelocity);
        w.f32(maxForce);
        w.vec3(axisX);
        w.vec3(axisZ);
        w.f32(impulseX);
        w.f32(impulseZ);
        w.i32(indexA);
        w.i32(indexB);
        w.f32(linearMass);
    }

    @Override
    void readSnapshot(B3RecordingPort.WireReader r) {
        axisX = r.vec3();
        axisZ = r.vec3();
        impulseX = r.f32();
        impulseZ = r.f32();
        indexA = r.i32();
        indexB = r.i32();
        linearMass = r.f32();
    }

    @Override
    void warmStart() {
        applyLinear(b3Blend2(impulseX, axisX, impulseZ, axisZ));
    }

    @Override
    void solve(float h, boolean useBias) {
        b3Vec3 vr = b3Sub(b3Sub(b.linearVelocity, a.linearVelocity), linearVelocity);
        float x = impulseX - linearMass * b3Dot(vr, axisX);
        float z = impulseZ - linearMass * b3Dot(vr, axisZ);
        float limit = h * maxForce;
        float lengthSquared = x * x + z * z;
        if (lengthSquared > limit * limit) {
            float scale = limit / (float) Math.sqrt(lengthSquared);
            x *= scale;
            z *= scale;
        }
        applyLinear(b3Blend2(x - impulseX, axisX, z - impulseZ, axisZ));
        impulseX = x;
        impulseZ = z;
    }

    @Override
    b3Vec3 force(float invH) {
        return b3MulSV(invH, b3Blend2(impulseX, axisX, impulseZ, axisZ));
    }
}
