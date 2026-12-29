package org.box3d4j;

import static org.box3d4j.B3.b3Add;
import static org.box3d4j.B3.b3ClampFloat;
import static org.box3d4j.B3.b3LengthSquared;
import static org.box3d4j.B3.b3MaxFloat;
import static org.box3d4j.B3.b3MulMV;
import static org.box3d4j.B3.b3MulSV;
import static org.box3d4j.B3.b3Neg;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3Sub;
import static org.box3d4j.B3.b3_dynamicBody;

/**
 * Java 11 scalar contact-solver backend.
 */
public class B3ScalarSolver implements B3SolverBackend {
    private static final b3Vec3 ZERO = new b3Vec3();

    @Override
    public String id() {
        return "scalar";
    }

    @Override
    public void beginStep() {
    }

    @Override
    public Object prepareContacts(B3WorldPort.SolverBodyStore bodyStore,
            boolean useBodyStore,
            B3WorldPort.ContactConstraint[] constraints) {
        return constraints;
    }

    @Override
    public void warmStartContacts(Object prepared, int start, int end) {
        B3WorldPort.ContactConstraint[] constraints = contacts(prepared);
        for (int constraintIndex = start; constraintIndex < end; ++constraintIndex) {
            B3WorldPort.ContactConstraint c = constraints[constraintIndex];
            if (c.current) {
                B3CurrentContactSolver.warmStart(c);
                continue;
            }
            for (B3WorldPort.ManifoldConstraint mc : c.manifolds) {
                for (B3WorldPort.ConstraintPoint cp : mc.points) {
                    applyLinearImpulse(c, cp.rA, cp.rB, cp.normalImpulse * mc.normal.x,
                            cp.normalImpulse * mc.normal.y, cp.normalImpulse * mc.normal.z);
                }
                float frictionX = mc.frictionImpulse.x * mc.tangent1.x
                        + mc.frictionImpulse.y * mc.tangent2.x;
                float frictionY = mc.frictionImpulse.x * mc.tangent1.y
                        + mc.frictionImpulse.y * mc.tangent2.y;
                float frictionZ = mc.frictionImpulse.x * mc.tangent1.z
                        + mc.frictionImpulse.y * mc.tangent2.z;
                applyLinearImpulse(c, mc.originA, mc.originB, frictionX, frictionY, frictionZ);
                applyAngularImpulse(c, mc.twistImpulse * mc.normal.x,
                        mc.twistImpulse * mc.normal.y, mc.twistImpulse * mc.normal.z);
                applyAngularImpulse(c, mc.rollingImpulse.x, mc.rollingImpulse.y, mc.rollingImpulse.z);
            }
        }
    }

    @Override
    public void solveContacts(B3WorldPort.WorldSlot world,
            Object prepared,
            int start,
            int end,
            float inverseStep,
            boolean useBias) {
        B3WorldPort.ContactConstraint[] constraints = contacts(prepared);
        for (int constraintIndex = start; constraintIndex < end; ++constraintIndex) {
            B3WorldPort.ContactConstraint c = constraints[constraintIndex];
            if (c.current && c.wide) {
                B3CurrentContactSolver.solve(world, c, inverseStep, useBias);
                continue;
            }
            b3Vec3 dpA = c.stateA == null ? ZERO : c.stateA.deltaPosition;
            b3Vec3 dpB = c.stateB == null ? ZERO : c.stateB.deltaPosition;
            b3Quat dqA = c.stateA == null ? b3Quat_identity : c.stateA.deltaRotation;
            b3Quat dqB = c.stateB == null ? b3Quat_identity : c.stateB.deltaRotation;
            float dpX = dpB.x - dpA.x;
            float dpY = dpB.y - dpA.y;
            float dpZ = dpB.z - dpA.z;
            for (B3WorldPort.ManifoldConstraint mc : c.manifolds) {
                float totalNormalImpulse = 0.0f;
                float totalTwistLimit = 0.0f;
                for (B3WorldPort.ConstraintPoint cp : mc.points) {
                    float t1Ax = dqA.v.y * cp.rA.z - dqA.v.z * cp.rA.y;
                    float t1Ay = dqA.v.z * cp.rA.x - dqA.v.x * cp.rA.z;
                    float t1Az = dqA.v.x * cp.rA.y - dqA.v.y * cp.rA.x;
                    float t2Ax = t1Ax + dqA.s * cp.rA.x;
                    float t2Ay = t1Ay + dqA.s * cp.rA.y;
                    float t2Az = t1Az + dqA.s * cp.rA.z;
                    float t3Ax = dqA.v.y * t2Az - dqA.v.z * t2Ay;
                    float t3Ay = dqA.v.z * t2Ax - dqA.v.x * t2Az;
                    float t3Az = dqA.v.x * t2Ay - dqA.v.y * t2Ax;
                    float rotatedAx = cp.rA.x + 2.0f * t3Ax;
                    float rotatedAy = cp.rA.y + 2.0f * t3Ay;
                    float rotatedAz = cp.rA.z + 2.0f * t3Az;
                    float t1Bx = dqB.v.y * cp.rB.z - dqB.v.z * cp.rB.y;
                    float t1By = dqB.v.z * cp.rB.x - dqB.v.x * cp.rB.z;
                    float t1Bz = dqB.v.x * cp.rB.y - dqB.v.y * cp.rB.x;
                    float t2Bx = t1Bx + dqB.s * cp.rB.x;
                    float t2By = t1By + dqB.s * cp.rB.y;
                    float t2Bz = t1Bz + dqB.s * cp.rB.z;
                    float t3Bx = dqB.v.y * t2Bz - dqB.v.z * t2By;
                    float t3By = dqB.v.z * t2Bx - dqB.v.x * t2Bz;
                    float t3Bz = dqB.v.x * t2By - dqB.v.y * t2Bx;
                    float rotatedBx = cp.rB.x + 2.0f * t3Bx;
                    float rotatedBy = cp.rB.y + 2.0f * t3By;
                    float rotatedBz = cp.rB.z + 2.0f * t3Bz;
                    float dsX = dpX + (rotatedBx - rotatedAx);
                    float dsY = dpY + (rotatedBy - rotatedAy);
                    float dsZ = dpZ + (rotatedBz - rotatedAz);
                    float separation = dsX * mc.normal.x + dsY * mc.normal.y + dsZ * mc.normal.z
                            + cp.baseSeparation;
                    float velocityBias = 0.0f;
                    float massScale = 1.0f;
                    float impulseScale = 0.0f;
                    if (separation > 0.0f) {
                        velocityBias = separation * inverseStep;
                    } else if (useBias) {
                        float softBias = c.softness.massScale * c.softness.biasRate * separation;
                        velocityBias = c.wide ? wideMax(softBias, -world.contactSpeed)
                                : b3MaxFloat(softBias, -world.contactSpeed);
                        massScale = c.softness.massScale;
                        impulseScale = c.softness.impulseScale;
                    }
                    float vn = relativeVelocityAlong(c, cp.rA, cp.rB, mc.normal);
                    float candidateImpulse;
                    if (c.wide) {
                        float negImpulse = cp.normalMass * (massScale * vn + velocityBias)
                                + impulseScale * cp.normalImpulse;
                        candidateImpulse = cp.normalImpulse - negImpulse;
                    } else {
                        float deltaImpulse = -cp.normalMass * (massScale * vn + velocityBias)
                                - impulseScale * cp.normalImpulse;
                        candidateImpulse = cp.normalImpulse + deltaImpulse;
                    }
                    float newImpulse = c.wide ? wideMax(candidateImpulse, 0.0f)
                            : b3MaxFloat(candidateImpulse, 0.0f);
                    float deltaImpulse = newImpulse - cp.normalImpulse;
                    cp.normalImpulse = newImpulse;
                    if (!c.current || !useBias) {
                        cp.totalNormalImpulse += newImpulse;
                    }
                    totalNormalImpulse += newImpulse;
                    totalTwistLimit += cp.leverArm * newImpulse;
                    applyLinearImpulse(c, cp.rA, cp.rB, deltaImpulse * mc.normal.x,
                            deltaImpulse * mc.normal.y, deltaImpulse * mc.normal.z);
                }
                if (useBias) {
                    continue;
                }
                solveFriction(c, mc, totalNormalImpulse, totalTwistLimit);
            }
        }
    }

    protected final void solveFrictionOnly(B3WorldPort.ContactConstraint[] constraints,
            int start,
            int end) {
        for (int constraintIndex = start; constraintIndex < end; ++constraintIndex) {
            B3WorldPort.ContactConstraint constraint = constraints[constraintIndex];
            for (B3WorldPort.ManifoldConstraint manifold : constraint.manifolds) {
                float totalNormalImpulse = 0.0f;
                float totalTwistLimit = 0.0f;
                for (B3WorldPort.ConstraintPoint point : manifold.points) {
                    totalNormalImpulse += point.normalImpulse;
                    totalTwistLimit += point.leverArm * point.normalImpulse;
                }
                solveFriction(constraint, manifold, totalNormalImpulse, totalTwistLimit);
            }
        }
    }

    private static void solveFriction(B3WorldPort.ContactConstraint c,
            B3WorldPort.ManifoldConstraint mc,
            float totalNormalImpulse,
            float totalTwistLimit) {
        if (!c.wide) {
            b3Vec3 angularA = angularVelocity(c.stateA);
            b3Vec3 angularB = angularVelocity(c.stateB);
            float twistSpeed = mc.normal.x * (angularB.x - angularA.x)
                    + mc.normal.y * (angularB.y - angularA.y) + mc.normal.z * (angularB.z - angularA.z);
            float maxTwist = c.friction * totalTwistLimit;
            float oldTwist = mc.twistImpulse;
            mc.twistImpulse = b3ClampFloat(oldTwist - mc.twistMass * twistSpeed, -maxTwist, maxTwist);
            float appliedTwist = mc.twistImpulse - oldTwist;
            applyAngularImpulse(c, appliedTwist * mc.normal.x, appliedTwist * mc.normal.y,
                    appliedTwist * mc.normal.z);
        }

        if (c.rollingResistance > 0.0f) {
            b3Vec3 old = mc.rollingImpulse;
            b3Vec3 delta;
            if (c.wide) {
                delta = mulSymmetric(c.rollingMass,
                        b3Sub(angularVelocity(c.stateA), angularVelocity(c.stateB)));
            } else {
                delta = b3Neg(b3MulMV(c.rollingMass,
                        b3Sub(angularVelocity(c.stateB), angularVelocity(c.stateA))));
            }
            mc.rollingImpulse = b3Add(old, delta);
            float maxImpulse = c.rollingResistance * totalNormalImpulse;
            float lengthSquared = b3LengthSquared(mc.rollingImpulse);
            if (lengthSquared > Math.ulp(1.0f) + maxImpulse * maxImpulse) {
                float denominator = (float) Math.sqrt(lengthSquared)
                        + (c.wide ? Math.ulp(1.0f) : 0.0f);
                mc.rollingImpulse = b3MulSV(maxImpulse / denominator, mc.rollingImpulse);
            }
            b3Vec3 applied = b3Sub(mc.rollingImpulse, old);
            applyAngularImpulse(c, applied.x, applied.y, applied.z);
        }

        if (c.wide) {
            b3Vec3 angularA = angularVelocity(c.stateA);
            b3Vec3 angularB = angularVelocity(c.stateB);
            float twistSpeed = mc.normal.x * (angularB.x - angularA.x)
                    + mc.normal.y * (angularB.y - angularA.y) + mc.normal.z * (angularB.z - angularA.z);
            float maxTwist = c.friction * totalTwistLimit;
            float oldTwist = mc.twistImpulse;
            mc.twistImpulse = symmetricWideClamp(oldTwist - mc.twistMass * twistSpeed, maxTwist);
            float appliedTwist = mc.twistImpulse - oldTwist;
            applyAngularImpulse(c, appliedTwist * mc.normal.x, appliedTwist * mc.normal.y,
                    appliedTwist * mc.normal.z);
        }

        b3Vec3 linearA = linearVelocity(c.stateA);
        b3Vec3 angularA = angularVelocity(c.stateA);
        b3Vec3 linearB = linearVelocity(c.stateB);
        b3Vec3 angularB = angularVelocity(c.stateB);
        float vrAx = linearA.x + (angularA.y * mc.originA.z - angularA.z * mc.originA.y);
        float vrAy = linearA.y + (angularA.z * mc.originA.x - angularA.x * mc.originA.z);
        float vrAz = linearA.z + (angularA.x * mc.originA.y - angularA.y * mc.originA.x);
        float vrBx = linearB.x + (angularB.y * mc.originB.z - angularB.z * mc.originB.y);
        float vrBy = linearB.y + (angularB.z * mc.originB.x - angularB.x * mc.originB.z);
        float vrBz = linearB.z + (angularB.x * mc.originB.y - angularB.y * mc.originB.x);
        float relativeX = vrBx - vrAx;
        float relativeY = vrBy - vrAy;
        float relativeZ = vrBz - vrAz;
        float tangentSpeedX = (relativeX * mc.tangent1.x + relativeY * mc.tangent1.y
                + relativeZ * mc.tangent1.z) - mc.tangentVelocity1;
        float tangentSpeedY = (relativeX * mc.tangent2.x + relativeY * mc.tangent2.y
                + relativeZ * mc.tangent2.z) - mc.tangentVelocity2;
        float tmX = mc.tangentMass.cx.x * tangentSpeedX + mc.tangentMass.cy.x * tangentSpeedY;
        float tmY = mc.tangentMass.cx.y * tangentSpeedX + mc.tangentMass.cy.y * tangentSpeedY;
        float nextX = mc.frictionImpulse.x - tmX;
        float nextY = mc.frictionImpulse.y - tmY;
        float maxFriction = c.friction * totalNormalImpulse;
        float lengthSquared = nextX * nextX + nextY * nextY;
        if (lengthSquared > maxFriction * maxFriction) {
            float denominator = (float) Math.sqrt(lengthSquared) + (c.wide ? Math.ulp(1.0f) : 0.0f);
            float scale = maxFriction / denominator;
            nextX *= scale;
            nextY *= scale;
        }
        float deltaX = nextX - mc.frictionImpulse.x;
        float deltaY = nextY - mc.frictionImpulse.y;
        mc.frictionImpulse.x = nextX;
        mc.frictionImpulse.y = nextY;
        applyLinearImpulse(c, mc.originA, mc.originB,
                deltaX * mc.tangent1.x + deltaY * mc.tangent2.x,
                deltaX * mc.tangent1.y + deltaY * mc.tangent2.y,
                deltaX * mc.tangent1.z + deltaY * mc.tangent2.z);
    }

    @Override
    public void applyRestitution(B3WorldPort.WorldSlot world,
            Object prepared,
            int start,
            int end) {
        B3WorldPort.ContactConstraint[] constraints = contacts(prepared);
        for (int ci = start; ci < end; ++ci) {
            B3WorldPort.ContactConstraint c = constraints[ci];
            if (c.current) {
                B3CurrentContactSolver.restitution(world, c);
                continue;
            }
            if (c.restitution == 0.0f) {
                continue;
            }
            for (B3WorldPort.ManifoldConstraint mc : c.manifolds) {
                for (B3WorldPort.ConstraintPoint cp : mc.points) {
                    if (cp.relativeVelocity > -world.restitutionThreshold || cp.totalNormalImpulse == 0.0f) {
                        continue;
                    }
                    float vn = relativeVelocityAlong(c, cp.rA, cp.rB, mc.normal);
                    float negImpulse = cp.normalMass * (vn + c.restitution * cp.relativeVelocity);
                    float next = b3MaxFloat(cp.normalImpulse - negImpulse, 0.0f);
                    float impulse = next - cp.normalImpulse;
                    cp.normalImpulse = next;
                    cp.totalNormalImpulse += impulse;
                    applyLinearImpulse(c, cp.rA, cp.rB, impulse * mc.normal.x,
                            impulse * mc.normal.y, impulse * mc.normal.z);
                }
            }
        }
    }

    @Override
    public void storeImpulses(Object prepared, int start, int end) {
        B3WorldPort.ContactConstraint[] constraints = contacts(prepared);
        for (int ci = start; ci < end; ++ci) {
            B3WorldPort.ContactConstraint c = constraints[ci];
            for (B3WorldPort.ManifoldConstraint mc : c.manifolds) {
                b3Manifold manifold = mc.manifold;
                manifold.twistImpulse = mc.twistImpulse;
                manifold.frictionImpulse.set(
                        mc.frictionImpulse.x * mc.tangent1.x + mc.frictionImpulse.y * mc.tangent2.x,
                        mc.frictionImpulse.x * mc.tangent1.y + mc.frictionImpulse.y * mc.tangent2.y,
                        mc.frictionImpulse.x * mc.tangent1.z + mc.frictionImpulse.y * mc.tangent2.z);
                manifold.rollingImpulse.set(mc.rollingImpulse);
                for (int i = 0; i < mc.points.length; ++i) {
                    B3WorldPort.ConstraintPoint cp = mc.points[i];
                    b3ManifoldPoint point = manifold.points[i];
                    point.normalImpulse = cp.normalImpulse;
                    point.totalNormalImpulse = cp.totalNormalImpulse;
                    point.normalVelocity = c.current && !c.enableHitEvents ? 0 : cp.relativeVelocity;
                }
            }
        }
    }

    private static b3Vec3 linearVelocity(B3WorldPort.SolverState state) {
        return state == null ? ZERO : state.linearVelocity;
    }

    protected static B3WorldPort.ContactConstraint[] contacts(Object prepared) {
        return (B3WorldPort.ContactConstraint[]) prepared;
    }

    private static b3Vec3 angularVelocity(B3WorldPort.SolverState state) {
        return state == null ? ZERO : state.angularVelocity;
    }

    private static float relativeVelocityAlong(B3WorldPort.ContactConstraint c, b3Vec3 rA,
            b3Vec3 rB, b3Vec3 axis) {
        b3Vec3 vA = linearVelocity(c.stateA);
        b3Vec3 wA = angularVelocity(c.stateA);
        b3Vec3 vB = linearVelocity(c.stateB);
        b3Vec3 wB = angularVelocity(c.stateB);
        float ax = vA.x + (wA.y * rA.z - wA.z * rA.y);
        float ay = vA.y + (wA.z * rA.x - wA.x * rA.z);
        float az = vA.z + (wA.x * rA.y - wA.y * rA.x);
        float bx = vB.x + (wB.y * rB.z - wB.z * rB.y);
        float by = vB.y + (wB.z * rB.x - wB.x * rB.z);
        float bz = vB.z + (wB.x * rB.y - wB.y * rB.x);
        return (bx - ax) * axis.x + (by - ay) * axis.y + (bz - az) * axis.z;
    }

    private static void applyLinearImpulse(B3WorldPort.ContactConstraint c, b3Vec3 rA, b3Vec3 rB,
            float px, float py, float pz) {
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            b3Vec3 v = c.stateA.linearVelocity;
            b3Vec3 w = c.stateA.angularVelocity;
            v.x -= c.invMassA * px;
            v.y -= c.invMassA * py;
            v.z -= c.invMassA * pz;
            float cx = rA.y * pz - rA.z * py;
            float cy = rA.z * px - rA.x * pz;
            float cz = rA.x * py - rA.y * px;
            b3Matrix3 m = c.invIA;
            float ix;
            float iy;
            float iz;
            if (c.wide) {
                ix = m.cx.x * cx + (m.cx.y * cy + m.cx.z * cz);
                iy = m.cx.y * cx + (m.cy.y * cy + m.cy.z * cz);
                iz = m.cx.z * cx + (m.cy.z * cy + m.cz.z * cz);
            } else {
                ix = m.cx.x * cx + m.cy.x * cy + m.cz.x * cz;
                iy = m.cx.y * cx + m.cy.y * cy + m.cz.y * cz;
                iz = m.cx.z * cx + m.cy.z * cy + m.cz.z * cz;
            }
            w.x -= ix;
            w.y -= iy;
            w.z -= iz;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            b3Vec3 v = c.stateB.linearVelocity;
            b3Vec3 w = c.stateB.angularVelocity;
            v.x += c.invMassB * px;
            v.y += c.invMassB * py;
            v.z += c.invMassB * pz;
            float cx = rB.y * pz - rB.z * py;
            float cy = rB.z * px - rB.x * pz;
            float cz = rB.x * py - rB.y * px;
            b3Matrix3 m = c.invIB;
            float ix;
            float iy;
            float iz;
            if (c.wide) {
                ix = m.cx.x * cx + (m.cx.y * cy + m.cx.z * cz);
                iy = m.cx.y * cx + (m.cy.y * cy + m.cy.z * cz);
                iz = m.cx.z * cx + (m.cy.z * cy + m.cz.z * cz);
            } else {
                ix = m.cx.x * cx + m.cy.x * cy + m.cz.x * cz;
                iy = m.cx.y * cx + m.cy.y * cy + m.cz.y * cz;
                iz = m.cx.z * cx + m.cy.z * cy + m.cz.z * cz;
            }
            w.x += ix;
            w.y += iy;
            w.z += iz;
        }
    }

    private static void applyAngularImpulse(B3WorldPort.ContactConstraint c, float px, float py, float pz) {
        if (c.stateA != null && c.bodyA.type == b3_dynamicBody) {
            b3Matrix3 m = c.invIA;
            b3Vec3 w = c.stateA.angularVelocity;
            float ix;
            float iy;
            float iz;
            if (c.wide) {
                ix = m.cx.x * px + (m.cx.y * py + m.cx.z * pz);
                iy = m.cx.y * px + (m.cy.y * py + m.cy.z * pz);
                iz = m.cx.z * px + (m.cy.z * py + m.cz.z * pz);
            } else {
                ix = m.cx.x * px + m.cy.x * py + m.cz.x * pz;
                iy = m.cx.y * px + m.cy.y * py + m.cz.y * pz;
                iz = m.cx.z * px + m.cy.z * py + m.cz.z * pz;
            }
            w.x -= ix;
            w.y -= iy;
            w.z -= iz;
        }
        if (c.stateB != null && c.bodyB.type == b3_dynamicBody) {
            b3Matrix3 m = c.invIB;
            b3Vec3 w = c.stateB.angularVelocity;
            float ix;
            float iy;
            float iz;
            if (c.wide) {
                ix = m.cx.x * px + (m.cx.y * py + m.cx.z * pz);
                iy = m.cx.y * px + (m.cy.y * py + m.cy.z * pz);
                iz = m.cx.z * px + (m.cy.z * py + m.cz.z * pz);
            } else {
                ix = m.cx.x * px + m.cy.x * py + m.cz.x * pz;
                iy = m.cx.y * px + m.cy.y * py + m.cz.y * pz;
                iz = m.cx.z * px + m.cy.z * py + m.cz.z * pz;
            }
            w.x += ix;
            w.y += iy;
            w.z += iz;
        }
    }

    private static b3Vec3 mulSymmetric(b3Matrix3 m, b3Vec3 v) {
        return new b3Vec3(
                m.cx.x * v.x + (m.cx.y * v.y + m.cx.z * v.z),
                m.cx.y * v.x + (m.cy.y * v.y + m.cy.z * v.z),
                m.cx.z * v.x + (m.cy.z * v.y + m.cz.z * v.z));
    }

    private static float symmetricWideClamp(float value, float limit) {
        float result = value <= limit ? value : limit;
        return result <= -limit ? -limit : result;
    }

    private static float wideMax(float a, float b) {
        return a >= b ? a : b;
    }
}
