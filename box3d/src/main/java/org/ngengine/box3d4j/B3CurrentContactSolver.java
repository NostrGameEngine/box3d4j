package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3WorldPort.ConstraintPoint;
import static org.ngengine.box3d4j.B3WorldPort.ContactConstraint;
import static org.ngengine.box3d4j.B3WorldPort.ManifoldConstraint;
import static org.ngengine.box3d4j.B3WorldPort.SolverBodyStore;
import static org.ngengine.box3d4j.B3WorldPort.WorldSlot;

/**
 * Allocation-free scalar evaluation of the current contact equations.
 */
final class B3CurrentContactSolver {
    private static final b3Vec3 ZERO = new b3Vec3();
    private static final ThreadLocal<Scratch> SCRATCH = ThreadLocal.withInitial(Scratch::new);

    private B3CurrentContactSolver() {
    }

    static void warmStart(ContactConstraint c) {
        warmStart(c, null);
    }

    static void warmStart(ContactConstraint c, SolverBodyStore store) {
        Scratch s = bind(c, store);
        b3Vec3 linear = s.linear.set(0, 0, 0);
        b3Vec3 angularA = s.angularA.set(0, 0, 0);
        b3Vec3 angularB = s.angularB.set(0, 0, 0);
        for (ManifoldConstraint m : c.manifolds) {
            float total = 0;
            b3Vec3 momentA = s.momentA.set(0, 0, 0);
            b3Vec3 momentB = s.momentB.set(0, 0, 0);
            for (ConstraintPoint p : m.points) {
                total += p.normalImpulse;
                addScaled(momentA, p.normalImpulse, p.rA);
                addScaled(momentB, p.normalImpulse, p.rB);
            }
            b3Vec3 friction = s.friction.set(m.frictionImpulse.x * m.tangent1.x,
                    m.frictionImpulse.x * m.tangent1.y, m.frictionImpulse.x * m.tangent1.z);
            addScaled(friction, m.frictionImpulse.y, m.tangent2);
            linear.set(linear.x + (friction.x + total * m.normal.x),
                    linear.y + (friction.y + total * m.normal.y),
                    linear.z + (friction.z + total * m.normal.z));
            cross(s.a, momentA, m.normal);
            cross(s.b, m.originA, friction);
            s.manifoldA.set((s.a.x + s.b.x) + m.twistImpulse * m.normal.x,
                    (s.a.y + s.b.y) + m.twistImpulse * m.normal.y,
                    (s.a.z + s.b.z) + m.twistImpulse * m.normal.z);
            cross(s.a, momentB, m.normal);
            cross(s.b, m.originB, friction);
            s.manifoldB.set((s.a.x + s.b.x) + m.twistImpulse * m.normal.x,
                    (s.a.y + s.b.y) + m.twistImpulse * m.normal.y,
                    (s.a.z + s.b.z) + m.twistImpulse * m.normal.z);
            if (c.rollingResistance != 0) {
                s.manifoldA.set(s.manifoldA.x + m.rollingImpulse.x, s.manifoldA.y + m.rollingImpulse.y,
                        s.manifoldA.z + m.rollingImpulse.z);
                s.manifoldB.set(s.manifoldB.x + m.rollingImpulse.x, s.manifoldB.y + m.rollingImpulse.y,
                        s.manifoldB.z + m.rollingImpulse.z);
            }
            angularA.set(angularA.x + s.manifoldA.x, angularA.y + s.manifoldA.y, angularA.z + s.manifoldA.z);
            angularB.set(angularB.x + s.manifoldB.x, angularB.y + s.manifoldB.y, angularB.z + s.manifoldB.z);
        }
        applyAngular(c, angularA, angularB, s);
        applyLinear(c, linear, s);
        save(c, store, s);
    }

    static void solve(WorldSlot world, ContactConstraint c, float invH, boolean push) {
        solve(world, c, invH, push, null);
    }

    static void solve(WorldSlot world, ContactConstraint c, float invH, boolean push, SolverBodyStore store) {
        Scratch s = bind(c, store);
        b3Vec3 vA = s.vA;
        b3Vec3 vB = s.vB;
        b3Vec3 wA = s.wA;
        b3Vec3 wB = s.wB;
        b3Vec3 dpA = s.dpA;
        b3Vec3 dpB = s.dpB;
        float dpX = dpB.x - dpA.x;
        float dpY = dpB.y - dpA.y;
        float dpZ = dpB.z - dpA.z;
        for (ManifoldConstraint m : c.manifolds) {
            b3Vec3 n = m.normal;
            invRotate(s.normalA, s.dqA, n);
            invRotate(s.normalB, s.dqB, n);
            float normalSeparation = n.x * dpX + n.y * dpY + n.z * dpZ;
            float dx = vB.x - vA.x;
            float dy = vB.y - vA.y;
            float dz = vB.z - vA.z;
            float linearNormalVelocity = n.x * dx + n.y * dy + n.z * dz;
            float manifoldImpulse = 0;
            float total = 0;
            float twistLimit = 0;
            for (ConstraintPoint p : m.points) {
                float separation = (normalSeparation + (dot(s.normalB, p.rB) - dot(s.normalA, p.rA)))
                        + p.baseSeparation;
                float bias;
                float massScale = 1;
                float impulseScale = 0;
                if (push) {
                    if (separation > 0) {
                        bias = separation * invH;
                    } else {
                        bias = max(c.softness.massScale * c.softness.biasRate * separation,
                                -world.contactSpeed);
                        massScale = c.softness.massScale;
                        impulseScale = c.softness.impulseScale;
                    }
                } else {
                    bias = max(0, separation * invH);
                }
                cross(s.uA, p.rA, n);
                cross(s.uB, p.rB, n);
                mul(s.gA, c.invIA, s.uA);
                mul(s.gB, c.invIB, s.uB);
                float vn = linearNormalVelocity + (dot(s.uB, wB) - dot(s.uA, wA));
                float negative = push
                        ? p.normalMass * (massScale * vn + bias) + impulseScale * p.normalImpulse
                        : p.normalMass * (vn + bias);
                float impulse = max(-negative, -p.normalImpulse);
                p.normalImpulse += impulse;
                if (!push) {
                    p.totalNormalImpulse += p.normalImpulse;
                    total += p.normalImpulse;
                    twistLimit += p.leverArm * p.normalImpulse;
                }
                linearNormalVelocity += (c.invMassA + c.invMassB) * impulse;
                manifoldImpulse += impulse;
                applyScaledAngular(c, impulse, s.gA, s.gB, s);
            }
            if (push) {
                s.a.set(manifoldImpulse * n.x, manifoldImpulse * n.y, manifoldImpulse * n.z);
                applyLinear(c, s.a, s);
                continue;
            }
            float tangentVelocity1 = (m.tangent1.x * dx + m.tangent1.y * dy + m.tangent1.z * dz)
                    - m.tangentVelocity1;
            float tangentVelocity2 = (m.tangent2.x * dx + m.tangent2.y * dy + m.tangent2.z * dz)
                    - m.tangentVelocity2;
            if (c.rollingResistance > 0) {
                s.a.set(wA.x - wB.x, wA.y - wB.y, wA.z - wB.z);
                mul(s.b, c.rollingMass, s.a);
                float oldX = m.rollingImpulse.x;
                float oldY = m.rollingImpulse.y;
                float oldZ = m.rollingImpulse.z;
                float x = oldX + s.b.x;
                float y = oldY + s.b.y;
                float z = oldZ + s.b.z;
                float limit = c.rollingResistance * total;
                float length = x * x + y * y + z * z;
                float scale = length > Math.ulp(1f) + limit * limit
                        ? limit / ((float) Math.sqrt(length) + Math.ulp(1f))
                        : 1;
                m.rollingImpulse.set(scale * x, scale * y, scale * z);
                s.a.set(m.rollingImpulse.x - oldX, m.rollingImpulse.y - oldY, m.rollingImpulse.z - oldZ);
                applyAngular(c, s.a, s.a, s);
            }
            float twistSpeed = n.x * (wB.x - wA.x) + n.y * (wB.y - wA.y) + n.z * (wB.z - wA.z);
            float limit = c.friction * twistLimit;
            float old = m.twistImpulse;
            float impulse = -(m.twistMass * twistSpeed);
            impulse = max(-limit - old, min(impulse, limit - old));
            m.twistImpulse = old + impulse;
            mul(s.gA, c.invIA, n);
            mul(s.gB, c.invIB, n);
            applyScaledAngular(c, impulse, s.gA, s.gB, s);
            cross(s.a, wB, m.originB);
            cross(s.b, wA, m.originA);
            float ax = s.a.x - s.b.x;
            float ay = s.a.y - s.b.y;
            float az = s.a.z - s.b.z;
            float vt1 = tangentVelocity1 + (ax * m.tangent1.x + ay * m.tangent1.y + az * m.tangent1.z);
            float vt2 = tangentVelocity2 + (ax * m.tangent2.x + ay * m.tangent2.y + az * m.tangent2.z);
            float fx = -(m.tangentMass.cx.x * vt1 + m.tangentMass.cy.x * vt2);
            float fy = -(m.tangentMass.cx.y * vt1 + m.tangentMass.cy.y * vt2);
            float nextX = m.frictionImpulse.x + fx;
            float nextY = m.frictionImpulse.y + fy;
            limit = c.friction * total;
            float length = nextX * nextX + nextY * nextY;
            float scale = length > limit * limit ? limit / ((float) Math.sqrt(length) + Math.ulp(1f)) : 1;
            nextX = scale * nextX;
            nextY = scale * nextY;
            fx = nextX - m.frictionImpulse.x;
            fy = nextY - m.frictionImpulse.y;
            m.frictionImpulse.set(nextX, nextY);
            s.friction.set(fx * m.tangent1.x + fy * m.tangent2.x, fx * m.tangent1.y + fy * m.tangent2.y,
                    fx * m.tangent1.z + fy * m.tangent2.z);
            cross(s.a, m.originA, s.friction);
            cross(s.b, m.originB, s.friction);
            applyAngular(c, s.a, s.b, s);
            addScaled(s.friction, manifoldImpulse, n);
            applyLinear(c, s.friction, s);
        }
        save(c, store, s);
    }

    static void restitution(WorldSlot world, ContactConstraint c) {
        restitution(world, c, null);
    }

    static void restitution(WorldSlot world, ContactConstraint c, SolverBodyStore store) {
        if (!world.enableRestitutionPropagation && c.restitution == 0) {
            return;
        }
        Scratch s = bind(c, store);
        b3Vec3 vA = s.vA;
        b3Vec3 vB = s.vB;
        b3Vec3 wA = s.wA;
        b3Vec3 wB = s.wB;
        b3Vec3 dpA = s.dpA;
        b3Vec3 dpB = s.dpB;
        for (ManifoldConstraint m : c.manifolds) {
            b3Vec3 n = m.normal;
            invRotate(s.normalA, s.dqA, n);
            invRotate(s.normalB, s.dqB, n);
            float normalSeparation = n.x * (dpB.x - dpA.x) + n.y * (dpB.y - dpA.y) + n.z * (dpB.z - dpA.z);
            for (ConstraintPoint p : m.points) {
                float compression = p.totalNormalImpulse - p.restitutionImpulse;
                boolean armed = c.restitution > 0 && p.relativeVelocity < -world.restitutionThreshold
                        && compression > 0;
                float separation;
                if (c.wide) {
                    separation = (normalSeparation + (dot(s.normalB, p.rB) - dot(s.normalA, p.rA)))
                            + p.baseSeparation;
                } else {
                    rotate(s.rotatedA, s.dqA, p.rA);
                    rotate(s.rotatedB, s.dqB, p.rB);
                    b3Vec3 a = s.rotatedA;
                    b3Vec3 b = s.rotatedB;
                    separation = ((dpB.x - dpA.x) + (b.x - a.x)) * n.x + ((dpB.y - dpA.y) + (b.y - a.y)) * n.y
                            + ((dpB.z - dpA.z) + (b.z - a.z)) * n.z + p.baseSeparation;
                }
                float bias = armed ? c.restitution * p.relativeVelocity : max(0, separation * world.lastInvH);
                float vn = ((vB.x + (wB.y * p.rB.z - wB.z * p.rB.y))
                        - (vA.x + (wA.y * p.rA.z - wA.z * p.rA.y))) * n.x
                        + ((vB.y + (wB.z * p.rB.x - wB.x * p.rB.z))
                                - (vA.y + (wA.z * p.rA.x - wA.x * p.rA.z))) * n.y
                        + ((vB.z + (wB.x * p.rB.y - wB.y * p.rB.x))
                                - (vA.z + (wA.x * p.rA.y - wA.y * p.rA.x))) * n.z;
                float normalMass = world.enableRestitutionPropagation || c.restitution > 0 ? p.normalMass : 0;
                float next = max(p.normalImpulse - normalMass * (vn + bias), 0);
                float impulse = next - p.normalImpulse;
                float approach = min(max(-(normalMass * vn), 0), max(impulse, 0));
                if (armed) {
                    float allowance = c.restitution * (compression + approach) - p.restitutionImpulse;
                    impulse = min(impulse, approach + max(allowance, 0));
                }
                p.normalImpulse += impulse;
                p.restitutionImpulse += impulse - approach;
                p.totalNormalImpulse += impulse;
                s.friction.set(impulse * n.x, impulse * n.y, impulse * n.z);
                cross(s.a, p.rA, s.friction);
                cross(s.b, p.rB, s.friction);
                applyAngular(c, s.a, s.b, s);
                applyLinear(c, s.friction, s);
            }
        }
        save(c, store, s);
    }

    static void prepareRolling(ContactConstraint c) {
        b3Matrix3 a = c.invIA;
        b3Matrix3 b = c.invIB;
        b3Matrix3 out = c.rollingMassStorage;
        float xx = a.cx.x + b.cx.x;
        float xy = a.cx.y + b.cx.y;
        float xz = a.cx.z + b.cx.z;
        float yy = a.cy.y + b.cy.y;
        float yz = a.cy.z + b.cy.z;
        float zz = a.cz.z + b.cz.z;
        float cxx = yy * zz - yz * yz;
        float cxy = xz * yz - xy * zz;
        float cxz = xy * yz - xz * yy;
        float cyy = xx * zz - xz * xz;
        float cyz = xy * xz - xx * yz;
        float czz = xx * yy - xy * xy;
        float det = xx * cxx + (xy * cxy + xz * cxz);
        float inv = Math.abs(det) > 1000.0f * Float.MIN_NORMAL ? 1.0f / det : 0;
        out.cx.set(inv * cxx, inv * cxy, inv * cxz);
        out.cy.set(inv * cxy, inv * cyy, inv * cyz);
        out.cz.set(inv * cxz, inv * cyz, inv * czz);
        c.rollingMass = out;
    }

    static float dotMul(b3Vec3 a, b3Matrix3 m, b3Vec3 b) {
        float x = m.cx.x * b.x + (m.cx.y * b.y + m.cx.z * b.z);
        float y = m.cx.y * b.x + (m.cy.y * b.y + m.cy.z * b.z);
        float z = m.cx.z * b.x + (m.cy.z * b.y + m.cz.z * b.z);
        return a.x * x + a.y * y + a.z * z;
    }

    private static void applyLinear(ContactConstraint c, b3Vec3 impulse, Scratch s) {
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            b3Vec3 v = s.vA;
            v.set(v.x - c.invMassA * impulse.x, v.y - c.invMassA * impulse.y, v.z - c.invMassA * impulse.z);
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            b3Vec3 v = s.vB;
            v.set(v.x + c.invMassB * impulse.x, v.y + c.invMassB * impulse.y, v.z + c.invMassB * impulse.z);
        }
    }

    private static void applyAngular(ContactConstraint c, b3Vec3 a, b3Vec3 b, Scratch s) {
        if (c.wide) {
            mul(s.gA, c.invIA, a);
            mul(s.gB, c.invIB, b);
        } else {
            mulFull(s.gA, c.invIA, a);
            mulFull(s.gB, c.invIB, b);
        }
        applyScaledAngular(c, 1, s.gA, s.gB, s);
    }

    private static void applyScaledAngular(ContactConstraint c, float impulse, b3Vec3 a, b3Vec3 b,
            Scratch s) {
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            b3Vec3 w = s.wA;
            w.set(w.x - impulse * a.x, w.y - impulse * a.y, w.z - impulse * a.z);
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            b3Vec3 w = s.wB;
            w.set(w.x + impulse * b.x, w.y + impulse * b.y, w.z + impulse * b.z);
        }
    }

    private static void mul(b3Vec3 out, b3Matrix3 m, b3Vec3 b) {
        out.set(m.cx.x * b.x + (m.cx.y * b.y + m.cx.z * b.z), m.cx.y * b.x + (m.cy.y * b.y + m.cy.z * b.z),
                m.cx.z * b.x + (m.cy.z * b.y + m.cz.z * b.z));
    }

    private static void mulFull(b3Vec3 out, b3Matrix3 m, b3Vec3 b) {
        out.set(m.cx.x * b.x + m.cy.x * b.y + m.cz.x * b.z, m.cx.y * b.x + m.cy.y * b.y + m.cz.y * b.z,
                m.cx.z * b.x + m.cy.z * b.y + m.cz.z * b.z);
    }

    private static void invRotate(b3Vec3 out, b3Quat q, b3Vec3 a) {
        float x = q.v.y * a.z - q.v.z * a.y;
        float y = q.v.z * a.x - q.v.x * a.z;
        float z = q.v.x * a.y - q.v.y * a.x;
        x = x + x;
        y = y + y;
        z = z + z;
        out.set((a.x - q.s * x) + (q.v.y * z - q.v.z * y), (a.y - q.s * y) + (q.v.z * x - q.v.x * z),
                (a.z - q.s * z) + (q.v.x * y - q.v.y * x));
    }

    private static void cross(b3Vec3 out, b3Vec3 a, b3Vec3 b) {
        out.set(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
    }

    private static void addScaled(b3Vec3 out, float scale, b3Vec3 a) {
        out.set(out.x + scale * a.x, out.y + scale * a.y, out.z + scale * a.z);
    }

    private static float dot(b3Vec3 a, b3Vec3 b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    private static float max(float a, float b) {
        return a >= b ? a : b;
    }

    private static float min(float a, float b) {
        return a <= b ? a : b;
    }

    private static Scratch bind(ContactConstraint c, SolverBodyStore store) {
        Scratch s = SCRATCH.get();
        if (store == null) {
            s.vA = c.stateA == null ? ZERO : c.stateA.linearVelocity;
            s.wA = c.stateA == null ? ZERO : c.stateA.angularVelocity;
            s.vB = c.stateB == null ? ZERO : c.stateB.linearVelocity;
            s.wB = c.stateB == null ? ZERO : c.stateB.angularVelocity;
            s.dpA = c.stateA == null ? ZERO : c.stateA.deltaPosition;
            s.dpB = c.stateB == null ? ZERO : c.stateB.deltaPosition;
            s.dqA = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
            s.dqB = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
        } else {
            s.slotA = c.stateA == null ? 0 : c.bodyA.index + 1;
            s.slotB = c.stateB == null ? 0 : c.bodyB.index + 1;
            s.vA = s.localVA;
            s.wA = s.localWA;
            s.vB = s.localVB;
            s.wB = s.localWB;
            s.dpA = s.localDPA;
            s.dpB = s.localDPB;
            s.dqA = s.localDQA;
            s.dqB = s.localDQB;
            read(store, s.slotA, s.vA, s.wA, s.dpA, s.dqA);
            read(store, s.slotB, s.vB, s.wB, s.dpB, s.dqB);
        }
        return s;
    }

    private static void read(SolverBodyStore store, int slot, b3Vec3 v, b3Vec3 w, b3Vec3 dp, b3Quat dq) {
        v.set(store.linearVelocityX[slot], store.linearVelocityY[slot], store.linearVelocityZ[slot]);
        w.set(store.angularVelocityX[slot], store.angularVelocityY[slot], store.angularVelocityZ[slot]);
        dp.set(store.deltaPositionX[slot], store.deltaPositionY[slot], store.deltaPositionZ[slot]);
        dq.v.set(store.deltaRotationX[slot], store.deltaRotationY[slot], store.deltaRotationZ[slot]);
        dq.s = store.deltaRotationS[slot];
    }

    private static void save(ContactConstraint c, SolverBodyStore store, Scratch s) {
        if (store == null) {
            return;
        }
        if (s.slotA != 0 && c.bodyA.type == b3_dynamicBody) {
            write(store, s.slotA, s.vA, s.wA);
        }
        if (s.slotB != 0 && c.bodyB.type == b3_dynamicBody) {
            write(store, s.slotB, s.vB, s.wB);
        }
    }

    private static void write(SolverBodyStore store, int slot, b3Vec3 v, b3Vec3 w) {
        store.linearVelocityX[slot] = v.x;
        store.linearVelocityY[slot] = v.y;
        store.linearVelocityZ[slot] = v.z;
        store.angularVelocityX[slot] = w.x;
        store.angularVelocityY[slot] = w.y;
        store.angularVelocityZ[slot] = w.z;
    }

    private static void rotate(b3Vec3 out, b3Quat q, b3Vec3 v) {
        float ax = q.v.y * v.z - q.v.z * v.y;
        float ay = q.v.z * v.x - q.v.x * v.z;
        float az = q.v.x * v.y - q.v.y * v.x;
        float bx = ax + q.s * v.x;
        float by = ay + q.s * v.y;
        float bz = az + q.s * v.z;
        out.set(v.x + 2 * (q.v.y * bz - q.v.z * by), v.y + 2 * (q.v.z * bx - q.v.x * bz),
                v.z + 2 * (q.v.x * by - q.v.y * bx));
    }

    private static final class Scratch {
        b3Vec3 vA;
        b3Vec3 wA;
        b3Vec3 vB;
        b3Vec3 wB;
        b3Vec3 dpA;
        b3Vec3 dpB;
        b3Quat dqA;
        b3Quat dqB;
        int slotA;
        int slotB;
        final b3Vec3 localVA = new b3Vec3();
        final b3Vec3 localWA = new b3Vec3();
        final b3Vec3 localVB = new b3Vec3();
        final b3Vec3 localWB = new b3Vec3();
        final b3Vec3 localDPA = new b3Vec3();
        final b3Vec3 localDPB = new b3Vec3();
        final b3Vec3 rotatedA = new b3Vec3();
        final b3Vec3 rotatedB = new b3Vec3();
        final b3Quat localDQA = new b3Quat();
        final b3Quat localDQB = new b3Quat();
        final b3Vec3 manifoldA = new b3Vec3();
        final b3Vec3 manifoldB = new b3Vec3();
        final b3Vec3 linear = new b3Vec3();
        final b3Vec3 angularA = new b3Vec3();
        final b3Vec3 angularB = new b3Vec3();
        final b3Vec3 momentA = new b3Vec3();
        final b3Vec3 momentB = new b3Vec3();
        final b3Vec3 friction = new b3Vec3();
        final b3Vec3 normalA = new b3Vec3();
        final b3Vec3 normalB = new b3Vec3();
        final b3Vec3 uA = new b3Vec3();
        final b3Vec3 uB = new b3Vec3();
        final b3Vec3 gA = new b3Vec3();
        final b3Vec3 gB = new b3Vec3();
        final b3Vec3 a = new b3Vec3();
        final b3Vec3 b = new b3Vec3();
    }
}
