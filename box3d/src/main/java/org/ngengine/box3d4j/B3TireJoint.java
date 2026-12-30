package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3InvRotateVector;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3MulSub;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Perp;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3SubPos;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;

import org.ngengine.box3d4j.B3WorldPort.BodySlot;
import org.ngengine.box3d4j.B3WorldPort.Softness;

/**
 * Resolves suspension travel and bump stops before projecting tire friction onto an ellipse.
 */
final class B3TireJoint extends B3JointSolver {
    private static final float MIN_COSINE = 0.25f;
    final BodySlot bodyA;
    private final BodySlot bodyB;
    b3Transform localA;
    b3Transform localB;
    Softness contact;
    float contactSpeed;
    boolean saturated;
    b3Vec3 localNormal;
    private b3Vec3 normal = new b3Vec3();
    private b3Vec3 lateral = new b3Vec3();
    private b3Vec3 rolling = new b3Vec3();
    private b3Vec3 axis;
    private b3Vec3 origin;
    private b3Vec3 mount;
    private b3Vec3 deltaCenter;
    private b3Vec3 anchorA;
    private b3Vec3 anchorB;
    private b3Vec3 frictionAnchor;
    private float cosine;
    private float contactRadius;
    private float normalMass;
    private float lateralMass;
    private float rollingMass;
    private Softness spring;
    private Softness bump;
    private Softness stop;
    final float radius;
    private final float halfWidth;
    final float maxSuspensionLength;
    private final float restLength;
    private final float suspensionHertz;
    private final float suspensionDampingRatio;
    private final float bumpDampingRatio;
    private final float maxSuspensionForce;
    private final float bumpStopHertz;
    private final float bumpStopDampingRatio;
    private final float lateralFriction;
    private final float rollingFriction;
    private final float rollingResistance;
    float brakeForce;
    private final float tireForceHeight;
    float suspensionImpulse;
    float stopImpulse;
    float lateralImpulse;
    float rollingImpulse;

    B3TireJoint(b3TireJointDef def, BodySlot bodyA, BodySlot bodyB) {
        indexA = -1;
        indexB = -1;
        this.bodyA = bodyA;
        this.bodyB = bodyB;
        checkNormal(def.normal);
        localNormal = b3InvRotateVector(bodyA.rotation, def.normal);
        if (def.halfWidth > def.radius || !Float.isFinite(def.tireForceHeight)
                || !Float.isFinite(def.suspensionImpulse) || !Float.isFinite(def.stopImpulse)
                || !Float.isFinite(def.lateralImpulse) || !Float.isFinite(def.rollingImpulse)) {
            throw new IllegalArgumentException("Invalid tire geometry or initial state");
        }
        B3WorldPort.checkJointParameter(def.radius);
        B3WorldPort.checkJointParameter(def.halfWidth);
        B3WorldPort.checkJointParameter(def.maxSuspensionLength);
        B3WorldPort.checkJointParameter(def.restLength);
        B3WorldPort.checkJointParameter(def.suspensionHertz);
        B3WorldPort.checkJointParameter(def.suspensionDampingRatio);
        B3WorldPort.checkJointParameter(def.bumpDampingRatio);
        B3WorldPort.checkJointParameter(def.maxSuspensionForce);
        B3WorldPort.checkJointParameter(def.bumpStopHertz);
        B3WorldPort.checkJointParameter(def.bumpStopDampingRatio);
        B3WorldPort.checkJointParameter(def.lateralFriction);
        B3WorldPort.checkJointParameter(def.rollingFriction);
        B3WorldPort.checkJointParameter(def.rollingResistance);
        B3WorldPort.checkJointParameter(def.brakeForce);
        radius = def.radius;
        halfWidth = def.halfWidth;
        maxSuspensionLength = def.maxSuspensionLength;
        restLength = def.restLength;
        suspensionHertz = def.suspensionHertz;
        suspensionDampingRatio = def.suspensionDampingRatio;
        bumpDampingRatio = def.bumpDampingRatio;
        maxSuspensionForce = def.maxSuspensionForce;
        bumpStopHertz = def.bumpStopHertz;
        bumpStopDampingRatio = def.bumpStopDampingRatio;
        lateralFriction = def.lateralFriction;
        rollingFriction = def.rollingFriction;
        rollingResistance = def.rollingResistance;
        brakeForce = def.brakeForce;
        tireForceHeight = def.tireForceHeight;
        suspensionImpulse = b3MaxFloat(def.suspensionImpulse, 0);
        stopImpulse = b3MaxFloat(def.stopImpulse, 0);
        lateralImpulse = def.lateralImpulse;
        rollingImpulse = def.rollingImpulse;
    }

    boolean setContact(b3Vec3 point, b3Vec3 direction) {
        checkVector(point);
        checkNormal(direction);
        b3Vec3 next = b3InvRotateVector(bodyA.rotation, direction);
        if (localA.p.x == point.x && localA.p.y == point.y && localA.p.z == point.z
                && localNormal.x == next.x && localNormal.y == next.y && localNormal.z == next.z) {
            return false;
        }
        localA.p.set(point);
        localNormal = next;
        return true;
    }

    b3Vec3 normal() {
        return b3RotateVector(bodyA.rotation, localNormal);
    }

    private float radiusAt(b3Vec3 direction, b3Vec3 axle) {
        float lean = b3Dot(direction, axle);
        float upright = (float) Math.sqrt(b3MaxFloat(0, 1 - lean * lean));
        return (radius - halfWidth) * upright + halfWidth;
    }

    float length() {
        b3Pos start = b3OffsetPos(bodyA.position, b3RotateVector(bodyA.rotation, localA.p));
        b3Pos end = b3OffsetPos(bodyB.position, b3RotateVector(bodyB.rotation, localB.p));
        b3Vec3 direction = normal();
        b3Quat frame = b3MulQuat(bodyB.rotation, localB.q);
        b3Vec3 axis = b3RotateVector(frame, b3Vec3_axisX);
        b3Vec3 axle = b3RotateVector(frame, b3Vec3_axisZ);
        float clearance = b3Dot(b3SubPos(end, start), direction) - radiusAt(direction, axle);
        return clearance / b3MaxFloat(b3Dot(axis, direction), MIN_COSINE);
    }

    @Override
    b3Vec3 force(float invH) {
        b3Vec3 impulse = b3MulSV(suspensionImpulse + stopImpulse, normal);
        impulse = b3MulAdd(impulse, lateralImpulse, lateral);
        return b3MulSV(invH, b3MulAdd(impulse, rollingImpulse, rolling));
    }

    @Override
    void prepareAxes(BodySlot bodyA, BodySlot bodyB, b3Transform localA, b3Transform localB,
            boolean warm, float h) {
        b3Quat frame = b3MulQuat(bodyB.rotation, localB.q);
        origin = b3RotateVector(bodyA.rotation, b3Sub(localA.p, bodyA.localCenter));
        mount = b3RotateVector(bodyB.rotation, b3Sub(localB.p, bodyB.localCenter));
        axis = b3RotateVector(frame, b3Vec3_axisX);
        deltaCenter = b3SubPos(bodyB.worldCenter, bodyA.worldCenter);
        normal = normal();
        cosine = b3MaxFloat(b3Dot(axis, normal), MIN_COSINE);
        b3Vec3 axle = b3RotateVector(frame, b3Vec3_axisZ);
        contactRadius = radiusAt(normal, axle);
        b3Vec3 separation = b3Sub(b3Add(deltaCenter, mount), origin);
        float clearance = b3Dot(separation, normal) - contactRadius;
        float length = b3ClampFloat(clearance / cosine, 0, maxSuspensionLength);
        anchorB = b3Sub(b3MulSub(mount, length, axis), b3MulSV(contactRadius, normal));
        b3Vec3 point = b3Add(deltaCenter, anchorB);
        anchorA = b3MulSub(point, b3Dot(b3Sub(point, origin), normal), normal);
        frictionAnchor = b3MulAdd(anchorB, tireForceHeight, normal);
        b3Vec3 projected = b3MulSub(axle, b3Dot(axle, normal), normal);
        lateral = b3Length(projected) < 0.1f ? b3Perp(normal) : b3Normalize(projected);
        rolling = b3Cross(normal, lateral);
        normalMass = effectiveMass(anchorA, anchorB, normal);
        lateralMass = effectiveMass(anchorA, frictionAnchor, lateral);
        rollingMass = effectiveMass(anchorA, frictionAnchor, rolling);
        spring = B3WorldPort.makeSoft(suspensionHertz, suspensionDampingRatio, h);
        bump = B3WorldPort.makeSoft(suspensionHertz, bumpDampingRatio, h);
        stop = B3WorldPort.makeSoft(bumpStopHertz, bumpStopDampingRatio, h);
        if (!warm) {
            suspensionImpulse = 0;
            stopImpulse = 0;
            rollingImpulse = 0;
            lateralImpulse = 0;
        }
    }

    private static void writeSoftness(B3SnapshotWriter w, Softness value) {
        if (value == null) {
            w.zeros(12);
        } else {
            w.f32(value.biasRate);
            w.f32(value.massScale);
            w.f32(value.impulseScale);
        }
    }

    @Override
    void writeSnapshot(B3SnapshotWriter w) {
        w.vec3OrZero(localNormal);
        w.f32(radius);
        w.f32(halfWidth);
        w.f32(maxSuspensionLength);
        w.f32(restLength);
        w.f32(suspensionHertz);
        w.f32(suspensionDampingRatio);
        w.f32(bumpDampingRatio);
        w.f32(maxSuspensionForce);
        w.f32(bumpStopHertz);
        w.f32(bumpStopDampingRatio);
        w.f32(lateralFriction);
        w.f32(rollingFriction);
        w.f32(rollingResistance);
        w.f32(brakeForce);
        w.f32(tireForceHeight);
        w.f32(suspensionImpulse);
        w.f32(stopImpulse);
        w.f32(lateralImpulse);
        w.f32(rollingImpulse);
        w.i32(indexA);
        w.i32(indexB);
        w.vec3OrZero(origin);
        w.vec3OrZero(mount);
        w.vec3OrZero(axis);
        w.vec3OrZero(deltaCenter);
        w.vec3(normal);
        w.vec3(lateral);
        w.vec3(rolling);
        w.vec3OrZero(anchorA);
        w.vec3OrZero(anchorB);
        w.vec3OrZero(frictionAnchor);
        w.f32(normalMass);
        w.f32(lateralMass);
        w.f32(rollingMass);
        w.f32(cosine);
        w.f32(contactRadius);
        writeSoftness(w, spring);
        writeSoftness(w, bump);
        writeSoftness(w, stop);
        w.u8(saturated ? 1 : 0);
    }

    @Override
    void readSnapshot(B3RecordingPort.WireReader r) {
        indexA = r.i32();
        indexB = r.i32();
        origin = r.vec3();
        mount = r.vec3();
        axis = r.vec3();
        deltaCenter = r.vec3();
        normal = r.vec3();
        lateral = r.vec3();
        rolling = r.vec3();
        anchorA = r.vec3();
        anchorB = r.vec3();
        frictionAnchor = r.vec3();
        normalMass = r.f32();
        lateralMass = r.f32();
        rollingMass = r.f32();
        cosine = r.f32();
        contactRadius = r.f32();
        spring = new Softness(r.f32(), r.f32(), r.f32());
        bump = new Softness(r.f32(), r.f32(), r.f32());
        stop = new Softness(r.f32(), r.f32(), r.f32());
        saturated = r.bool();
    }

    @Override
    void warmStart() {
        b3Vec3 load = b3MulSV(suspensionImpulse + stopImpulse, normal);
        b3Vec3 friction = b3MulAdd(b3MulSV(lateralImpulse, lateral), rollingImpulse, rolling);
        b3Vec3 p = b3Add(load, friction);
        applyLinear(p);
        if (dynamicA) {
            a.angularVelocity = b3Sub(a.angularVelocity, b3MulMV(inertiaA, b3Cross(anchorA, p)));
        }
        if (dynamicB) {
            b3Vec3 spin = b3Add(b3Cross(anchorB, load), b3Cross(frictionAnchor, friction));
            b.angularVelocity = b3Add(b.angularVelocity, b3MulMV(inertiaB, spin));
        }
    }

    private b3Vec3 relativeVelocity(b3Vec3 rB) {
        b3Vec3 vA = b3Add(a.linearVelocity, b3Cross(a.angularVelocity, anchorA));
        b3Vec3 vB = b3Add(b.linearVelocity, b3Cross(b.angularVelocity, rB));
        return b3Sub(vB, vA);
    }

    @Override
    void solve(float h, boolean useBias) {
        b3Vec3 rA = b3RotateVector(a.deltaRotation, origin);
        b3Vec3 rB = b3RotateVector(b.deltaRotation, mount);
        b3Vec3 dp = b3Sub(b.deltaPosition, a.deltaPosition);
        b3Vec3 separation = b3Add(b3Add(dp, deltaCenter), b3Sub(rB, rA));
        float clearance = b3Dot(separation, normal) - contactRadius;
        float old = suspensionImpulse;
        suspensionImpulse = suspension(clearance, h, useBias);
        applyAtAnchors(b3MulSV(suspensionImpulse - old, normal), anchorA, anchorB);
        old = stopImpulse;
        stopImpulse = bumpStop(clearance, h, useBias);
        applyAtAnchors(b3MulSV(stopImpulse - old, normal), anchorA, anchorB);
        solveFriction(h);
    }

    private float suspension(float clearance, float h, boolean useBias) {
        if (suspensionHertz == 0) {
            return 0;
        }
        float band = B3_LINEAR_SLOP();
        float extension = clearance - maxSuspensionLength * cosine;
        if (extension <= -band) {
            float c = clearance - restLength * cosine;
            float vn = b3Dot(relativeVelocity(anchorB), normal);
            Softness softness = vn < 0 ? bump : spring;
            float impulse = -softness.massScale * normalMass * (vn + softness.biasRate * c)
                    - softness.impulseScale * suspensionImpulse;
            return b3ClampFloat(suspensionImpulse + impulse, 0, h * maxSuspensionForce);
        }
        float omega = 2.0f * B3_PI * suspensionHertz;
        float preload = normalMass * omega * omega * ((restLength - maxSuspensionLength) * cosine + band);
        float limit = h * b3MinFloat(preload, maxSuspensionForce);
        if (limit <= 0) {
            return 0;
        }
        float delta = limitImpulse(extension, h, useBias, suspensionImpulse);
        return b3ClampFloat(suspensionImpulse + delta, 0, limit);
    }

    private float bumpStop(float clearance, float h, boolean useBias) {
        float delta;
        if (bumpStopHertz > 0) {
            if (clearance > 0) {
                return 0;
            }
            float bias = stop.massScale * stop.biasRate * clearance;
            float vn = b3Dot(relativeVelocity(anchorB), normal);
            delta = -normalMass * (stop.massScale * vn + bias) - stop.impulseScale * stopImpulse;
        } else {
            delta = limitImpulse(clearance, h, useBias, stopImpulse);
        }
        return b3MaxFloat(stopImpulse + delta, 0);
    }

    private float limitImpulse(float distance, float h, boolean useBias, float old) {
        float bias = 0;
        float massScale = 1;
        float impulseScale = 0;
        if (distance > 0) {
            bias = distance * (1.0f / h);
        } else if (useBias) {
            massScale = contact.massScale;
            impulseScale = contact.impulseScale;
            bias = b3MaxFloat(massScale * contact.biasRate * distance, -contactSpeed);
        }
        float vn = b3Dot(relativeVelocity(anchorB), normal);
        return -normalMass * (massScale * vn + bias) - impulseScale * old;
    }

    private void solveFriction(float h) {
        b3Vec3 dv = relativeVelocity(frictionAnchor);
        float load = suspensionImpulse + stopImpulse;
        float side = lateralImpulse - lateralMass * b3Dot(dv, lateral);
        float forward = rollingImpulse - rollingMass * b3Dot(dv, rolling);
        float brake = h * brakeForce + rollingResistance * load;
        forward = b3ClampFloat(forward, -brake, brake);
        float maxSide = lateralFriction * load;
        float maxForward = rollingFriction * load;
        saturated = false;
        if (maxSide > 0 && maxForward > 0) {
            float x = side / maxSide;
            float y = forward / maxForward;
            float squared = x * x + y * y;
            if (squared > 1) {
                float scale = 1.0f / (float) Math.sqrt(squared);
                side *= scale;
                forward *= scale;
                saturated = true;
            }
        } else {
            side = b3ClampFloat(side, -maxSide, maxSide);
            forward = b3ClampFloat(forward, -maxForward, maxForward);
        }
        b3Vec3 p = b3MulAdd(b3MulSV(side - lateralImpulse, lateral), forward - rollingImpulse, rolling);
        lateralImpulse = side;
        rollingImpulse = forward;
        applyAtAnchors(p, anchorA, frictionAnchor);
    }
}
