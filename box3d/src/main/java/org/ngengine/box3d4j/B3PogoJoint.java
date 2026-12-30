package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3SpringDamper;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;

import org.ngengine.box3d4j.B3WorldPort.BodySlot;

/**
 * The spring corrects height along frame B's Y axis and applies force along the contact normal.
 */
final class B3PogoJoint extends B3JointSolver {
    b3Vec3 normal;
    float restLength;
    float hertz;
    float dampingRatio;
    float maxTensionForce;
    float maxCompressionForce;
    float impulse;
    float velocity;
    private b3Vec3 anchorA;
    private b3Vec3 anchorB;
    private b3Quat frameA;
    private b3Quat frameB;
    private b3Vec3 axis;
    private b3Vec3 deltaCenter;
    private float linearMass;

    B3PogoJoint(b3PogoJointDef def) {
        checkNormal(def.normal);
        B3WorldPort.checkJointParameter(def.restLength);
        B3WorldPort.checkJointParameter(def.hertz);
        B3WorldPort.checkJointParameter(def.dampingRatio);
        B3WorldPort.checkJointParameter(def.maxTensionForce);
        B3WorldPort.checkJointParameter(def.maxCompressionForce);
        if (!Float.isFinite(def.impulse) || !Float.isFinite(def.velocity)) {
            throw new IllegalArgumentException("Invalid initial pogo state");
        }
        normal = def.normal.copy();
        restLength = def.restLength;
        hertz = def.hertz;
        dampingRatio = def.dampingRatio;
        maxTensionForce = def.maxTensionForce;
        maxCompressionForce = def.maxCompressionForce;
        impulse = def.impulse;
        velocity = def.velocity;
    }

    @Override
    void prepareAxes(BodySlot bodyA, BodySlot bodyB, b3Transform localA, b3Transform localB,
            boolean warm, float h) {
        anchorA = b3RotateVector(bodyA.rotation, b3Sub(localA.p, bodyA.localCenter));
        anchorB = b3RotateVector(bodyB.rotation, b3Sub(localB.p, bodyB.localCenter));
        frameA = b3MulQuat(bodyA.rotation, localA.q);
        frameB = b3MulQuat(bodyB.rotation, localB.q);
        axis = b3RotateVector(frameB, b3Vec3_axisY);
        deltaCenter = b3SubPos(bodyB.worldCenter, bodyA.worldCenter);
        linearMass = effectiveMass(anchorA, anchorB, normal);
        if (!warm) {
            velocity = 0;
            impulse = 0;
        }
    }

    @Override
    void writeSnapshot(B3SnapshotWriter w) {
        w.vec3(normal);
        w.f32(restLength);
        w.f32(hertz);
        w.f32(dampingRatio);
        w.f32(maxTensionForce);
        w.f32(maxCompressionForce);
        w.f32(impulse);
        w.i32(indexA);
        w.i32(indexB);
        w.vec3OrZero(anchorA);
        w.quatOrZero(frameA);
        w.vec3OrZero(anchorB);
        w.quatOrZero(frameB);
        w.vec3OrZero(deltaCenter);
        w.f32(linearMass);
        w.f32(velocity);
    }

    @Override
    void readSnapshot(B3RecordingPort.WireReader r) {
        indexA = r.i32();
        indexB = r.i32();
        anchorA = r.vec3();
        frameA = r.quat();
        anchorB = r.vec3();
        frameB = r.quat();
        deltaCenter = r.vec3();
        linearMass = r.f32();
        velocity = r.f32();
    }

    @Override
    void warmStart() {
        if (hertz == 0) {
            impulse = 0;
            return;
        }
        applyAtAnchors(b3MulSV(impulse, normal), b3RotateVector(a.deltaRotation, anchorA),
                b3RotateVector(b.deltaRotation, anchorB));
    }

    @Override
    void solve(float h, boolean useBias) {
        if (hertz == 0) {
            impulse = 0;
            velocity = 0;
            return;
        }
        b3Vec3 rA = b3RotateVector(a.deltaRotation, anchorA);
        b3Vec3 rB = b3RotateVector(b.deltaRotation, anchorB);
        float bias = 0;
        if (useBias) {
            b3Vec3 d = b3Add(b3Add(b3Sub(b.deltaPosition, a.deltaPosition), b3Sub(rB, rA)), deltaCenter);
            float error = b3Dot(axis, d) - restLength;
            velocity = b3SpringDamper(hertz, dampingRatio, error, velocity, h);
            bias = -velocity;
        }
        b3Vec3 vA = b3Add(a.linearVelocity, b3Cross(a.angularVelocity, rA));
        b3Vec3 vB = b3Add(b.linearVelocity, b3Cross(b.angularVelocity, rB));
        float cdot = b3Dot(normal, b3Sub(vB, vA));
        float old = impulse;
        impulse = b3ClampFloat(old - linearMass * (cdot + bias), -h * maxTensionForce,
                h * maxCompressionForce);
        applyAtAnchors(b3MulSV(impulse - old, normal), rA, rB);
    }

    @Override
    b3Vec3 force(float invH) {
        return b3MulSV(invH * impulse, normal);
    }
}
