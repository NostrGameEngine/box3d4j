package org.box3d4j;

import static jdk.incubator.vector.VectorOperators.EQ;
import static jdk.incubator.vector.VectorOperators.GT;
import static org.box3d4j.B3.b3_dynamicBody;
import static org.box3d4j.B3SimdSolver.bodyGet;
import static org.box3d4j.B3SimdSolver.bodyPut;

import java.util.ArrayList;
import java.util.Arrays;
import jdk.incubator.vector.FloatVector;
import jdk.incubator.vector.VectorMask;
import jdk.incubator.vector.VectorSpecies;

/**
 * Persistent compact contact storage and vector kernels for the current native reference.
 * Body fields use one slot per contact. Manifold fields use a separate stream with
 * WIDTH slots for each manifold in a batch, bounded by WIDTH times the actual count.
 * Graph colors give each worker exclusive access to the dynamic bodies it writes.
 */
final class B3CurrentSimdContacts {
    // Keep Vector API loads and constant construction at their arithmetic call sites.
    // Project wrappers and cached vector objects can prevent C2 from eliminating
    // boxing in these large kernels, especially across loop-carried vector values.
    private static final VectorSpecies<Float> SPECIES = B3SimdSolver.contactSpecies();
    private static final int WIDTH = SPECIES.length();
    private static final boolean VECTOR_WIDE_ENABLED = B3SimdSolver.contactVectorEnabled();

    private static final int MAX_POINTS = 4;
    private static final int VAX = 0;
    private static final int VAY = VAX + WIDTH;
    private static final int VAZ = VAY + WIDTH;
    private static final int WAX = VAZ + WIDTH;
    private static final int WAY = WAX + WIDTH;
    private static final int WAZ = WAY + WIDTH;
    private static final int VBX = WAZ + WIDTH;
    private static final int VBY = VBX + WIDTH;
    private static final int VBZ = VBY + WIDTH;
    private static final int WBX = VBZ + WIDTH;
    private static final int WBY = WBX + WIDTH;
    private static final int WBZ = WBY + WIDTH;
    private static final int DPX = WBZ + WIDTH;
    private static final int DPY = DPX + WIDTH;
    private static final int DPZ = DPY + WIDTH;
    private static final int DQAX = DPZ + WIDTH;
    private static final int DQAY = DQAX + WIDTH;
    private static final int DQAZ = DQAY + WIDTH;
    private static final int DQAS = DQAZ + WIDTH;
    private static final int DQBX = DQAS + WIDTH;
    private static final int DQBY = DQBX + WIDTH;
    private static final int DQBZ = DQBY + WIDTH;
    private static final int DQBS = DQBZ + WIDTH;
    private static final int BODY_SCRATCH_SIZE = DQBS + WIDTH;
    private static final int MANIFOLD_IMPULSE = 0;
    private static final int TOTAL_NORMAL_IMPULSE = WIDTH;
    private static final int TOTAL_TWIST_LIMIT = 2 * WIDTH;

    private static final ThreadLocal<Scratch> SCRATCH = ThreadLocal.withInitial(Scratch::new);
    private static final ThreadLocal<Pool> COLORS = ThreadLocal.withInitial(Pool::new);

    static boolean owns(Object prepared) {
        return prepared instanceof Prepared;
    }

    static void beginStep() {
        COLORS.get().cursor = 0;
    }

    static Object prepare(B3WorldPort.SolverBodyStore store, boolean useStore,
            B3WorldPort.ContactConstraint[] source) {
        Pool pool = COLORS.get();
        if (pool.cursor == pool.colors.size()) {
            pool.colors.add(new Prepared());
        }
        Prepared prepared = pool.colors.get(pool.cursor++);
        prepared.begin(store, useStore, source);
        return prepared;
    }

    // Each batch belongs to the external task containing its first contact. Stream boundaries
    // need not be aligned, so a task may complete a whole batch beyond its external range end.
    private static int first(Color color, int externalStart) {
        int local = Math.max(0, externalStart - color.base);
        return ((local + WIDTH - 1) / WIDTH) * WIDTH;
    }

    private static int last(Color color, int externalEnd) {
        return Math.min(color.count, externalEnd - color.base);
    }

    static void prepareRange(Object prepared, int start, int end) {
        Prepared p = (Prepared) prepared;
        if (!VECTOR_WIDE_ENABLED || !p.wide) {
            return;
        }
        p.convex.prepareRange(first(p.convex, start), last(p.convex, end));
        p.mesh.prepareRange(first(p.mesh, start), last(p.mesh, end));
    }

    static void warmStart(Object prepared, int start, int end) {
        Prepared p = (Prepared) prepared;
        if (VECTOR_WIDE_ENABLED && p.wide) {
            Scratch s = SCRATCH.get();
            warmStartCurrentWideRange(p.convex, first(p.convex, start), last(p.convex, end), s);
            warmStartCurrentWideRange(p.mesh, first(p.mesh, start), last(p.mesh, end), s);
            return;
        }
        for (int i = start; i < end; i++) {
            B3WorldPort.ContactConstraint c = p.constraints[i];
            if (c.wide) {
                B3CurrentContactSolver.warmStart(c, p.useBodyStore ? p.bodyStore : null);
            } else {
                B3WorldPort.warmStartContactsScalar(p.constraints, i, i + 1);
            }
        }
    }

    static void solve(B3WorldPort.WorldSlot world, Object prepared, int start, int end, float invH,
            boolean push) {
        Prepared p = (Prepared) prepared;
        if (VECTOR_WIDE_ENABLED && p.wide) {
            Scratch s = SCRATCH.get();
            solveCurrentWideRange(world, p.convex, first(p.convex, start), last(p.convex, end), invH, push,
                    s);
            solveCurrentWideRange(world, p.mesh, first(p.mesh, start), last(p.mesh, end), invH, push, s);
            return;
        }
        for (int i = start; i < end; i++) {
            B3WorldPort.ContactConstraint c = p.constraints[i];
            if (c.wide) {
                B3CurrentContactSolver.solve(world, c, invH, push, p.useBodyStore ? p.bodyStore : null);
            } else {
                B3WorldPort.solveContactsScalar(world, p.constraints, i, i + 1, invH, push);
            }
        }
    }

    static void restitution(B3WorldPort.WorldSlot world, Object prepared, int start, int end) {
        Prepared p = (Prepared) prepared;
        if (VECTOR_WIDE_ENABLED && p.wide) {
            Scratch s = SCRATCH.get();
            applyCurrentRestitutionWideRange(world, p.convex, first(p.convex, start), last(p.convex, end), s);
            applyCurrentRestitutionWideRange(world, p.mesh, first(p.mesh, start), last(p.mesh, end), s);
            return;
        }
        for (int i = start; i < end; i++) {
            B3CurrentContactSolver.restitution(world, p.constraints[i], p.useBodyStore ? p.bodyStore : null);
        }
    }

    static void store(Object prepared, int start, int end) {
        Prepared p = (Prepared) prepared;
        if (!VECTOR_WIDE_ENABLED || !p.wide) {
            B3WorldPort.storeImpulsesScalar(p.constraints, start, end);
            return;
        }
        storeColor(p.convex, first(p.convex, start), last(p.convex, end));
        storeColor(p.mesh, first(p.mesh, start), last(p.mesh, end));
    }

    private static void storeColor(Color p, int start, int end) {
        for (int batch = start; batch < end; batch += WIDTH) {
            for (int lane = 0; lane < p.batchLaneCount(batch); lane++) {
                B3WorldPort.ContactConstraint c = p.constraints[batch + lane];
                for (int m = 0; m < c.sourceManifolds.length; m++) {
                    b3Manifold target = c.sourceManifolds[m];
                    int slot = p.manifoldStarts[batch] + m * WIDTH + lane;
                    target.twistImpulse = p.twistImpulse[slot];
                    target.frictionImpulse.set(
                            p.frictionImpulse1[slot] * p.tangent1.x[slot]
                                    + p.frictionImpulse2[slot] * p.tangent2.x[slot],
                            p.frictionImpulse1[slot] * p.tangent1.y[slot]
                                    + p.frictionImpulse2[slot] * p.tangent2.y[slot],
                            p.frictionImpulse1[slot] * p.tangent1.z[slot]
                                    + p.frictionImpulse2[slot] * p.tangent2.z[slot]);
                    target.rollingImpulse.set(p.rollingImpulse.x[slot], p.rollingImpulse.y[slot],
                            p.rollingImpulse.z[slot]);
                    for (int pointIndex = 0; pointIndex < target.pointCount; pointIndex++) {
                        PointSoa source = p.points[pointIndex];
                        b3ManifoldPoint point = target.points[pointIndex];
                        point.normalImpulse = source.normalImpulse[slot];
                        point.totalNormalImpulse = source.totalNormalImpulse[slot];
                        point.normalVelocity = c.enableHitEvents ? source.relativeVelocity[slot] : 0;
                    }
                }
            }
        }
    }

    static long[] storageForTest(Object prepared) {
        Prepared p = (Prepared) prepared;
        return new long[] { p.convex.manifoldSlots, p.mesh.manifoldSlots,
                System.identityHashCode(p.convex.points[0].normalImpulse),
                System.identityHashCode(p.mesh.points[0].normalImpulse), p.convex.count, p.mesh.count };
    }

    private static final class Pool {
        final ArrayList<Prepared> colors = new ArrayList<>();
        int cursor;
    }

    private static final class Prepared {
        final Color convex = new Color();
        final Color mesh = new Color();
        B3WorldPort.ContactConstraint[] constraints;
        B3WorldPort.SolverBodyStore bodyStore;
        boolean wide;
        boolean useBodyStore;

        void begin(B3WorldPort.SolverBodyStore store, boolean useStore,
                B3WorldPort.ContactConstraint[] source) {
            constraints = source;
            bodyStore = store;
            useBodyStore = useStore;
            wide = source.length > 0 && source[0].wide;
            if (!VECTOR_WIDE_ENABLED || !wide) {
                return;
            }
            int meshCount = 0;
            for (B3WorldPort.ContactConstraint constraint : source) {
                if (constraint.meshContact) {
                    meshCount++;
                }
            }
            convex.begin(store, useStore, source, false, source.length - meshCount);
            mesh.begin(store, useStore, source, true, meshCount);
            convex.base = 0;
            mesh.base = convex.count;
        }
    }

    private static void computeWideSeparations(Color p, int start, int manifoldStart, Scratch s) {
        FloatVector dpX = FloatVector.fromArray(SPECIES, s.body, DPX);
        FloatVector dpY = FloatVector.fromArray(SPECIES, s.body, DPY);
        FloatVector dpZ = FloatVector.fromArray(SPECIES, s.body, DPZ);
        FloatVector dqAx = FloatVector.fromArray(SPECIES, s.body, DQAX);
        FloatVector dqAy = FloatVector.fromArray(SPECIES, s.body, DQAY);
        FloatVector dqAz = FloatVector.fromArray(SPECIES, s.body, DQAZ);
        FloatVector dqAs = FloatVector.fromArray(SPECIES, s.body, DQAS);
        FloatVector dqBx = FloatVector.fromArray(SPECIES, s.body, DQBX);
        FloatVector dqBy = FloatVector.fromArray(SPECIES, s.body, DQBY);
        FloatVector dqBz = FloatVector.fromArray(SPECIES, s.body, DQBZ);
        FloatVector dqBs = FloatVector.fromArray(SPECIES, s.body, DQBS);
        FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, manifoldStart);
        FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, manifoldStart);
        FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, manifoldStart);
        if (p.current) {
            FloatVector aX = dqAy.mul(nz).sub(dqAz.mul(ny));
            FloatVector aY = dqAz.mul(nx).sub(dqAx.mul(nz));
            FloatVector aZ = dqAx.mul(ny).sub(dqAy.mul(nx));
            aX = aX.add(aX);
            aY = aY.add(aY);
            aZ = aZ.add(aZ);
            FloatVector naX = nx.sub(dqAs.mul(aX)).add(dqAy.mul(aZ).sub(dqAz.mul(aY)));
            FloatVector naY = ny.sub(dqAs.mul(aY)).add(dqAz.mul(aX).sub(dqAx.mul(aZ)));
            FloatVector naZ = nz.sub(dqAs.mul(aZ)).add(dqAx.mul(aY).sub(dqAy.mul(aX)));
            FloatVector bX = dqBy.mul(nz).sub(dqBz.mul(ny));
            FloatVector bY = dqBz.mul(nx).sub(dqBx.mul(nz));
            FloatVector bZ = dqBx.mul(ny).sub(dqBy.mul(nx));
            bX = bX.add(bX);
            bY = bY.add(bY);
            bZ = bZ.add(bZ);
            FloatVector nbX = nx.sub(dqBs.mul(bX)).add(dqBy.mul(bZ).sub(dqBz.mul(bY)));
            FloatVector nbY = ny.sub(dqBs.mul(bY)).add(dqBz.mul(bX).sub(dqBx.mul(bZ)));
            FloatVector nbZ = nz.sub(dqBs.mul(bZ)).add(dqBx.mul(bY).sub(dqBy.mul(bX)));
            FloatVector normalSeparation = nx.mul(dpX).add(ny.mul(dpY)).add(nz.mul(dpZ));
            int count = p.maxPointCount[manifoldStart] & 0xff;
            for (int i = 0; i < count; ++i) {
                PointSoa point = p.points[i];
                FloatVector a = naX.mul(FloatVector.fromArray(SPECIES, point.rA.x, manifoldStart))
                        .add(naY.mul(FloatVector.fromArray(SPECIES, point.rA.y, manifoldStart)))
                        .add(naZ.mul(FloatVector.fromArray(SPECIES, point.rA.z, manifoldStart)));
                FloatVector b = nbX.mul(FloatVector.fromArray(SPECIES, point.rB.x, manifoldStart))
                        .add(nbY.mul(FloatVector.fromArray(SPECIES, point.rB.y, manifoldStart)))
                        .add(nbZ.mul(FloatVector.fromArray(SPECIES, point.rB.z, manifoldStart)));
                normalSeparation.add(b.sub(a))
                        .add(FloatVector.fromArray(SPECIES, point.baseSeparation, manifoldStart))
                        .intoArray(s.separation, i * WIDTH);
            }
            return;
        }
    }

    // Bound each arithmetic kernel so C1 does not exhaust its virtual registers.
    // Keep gather/scatter in the range driver and pass only primitive scratch lanes
    // between phases; no vector objects escape across the helper boundaries.
    private static void solveCurrentWideRange(B3WorldPort.WorldSlot world,
            Color p,
            int start,
            int end,
            float inverseStep,
            boolean useBias,
            Scratch s) {
        while (start < end) {
            if (p.useBodyStore) {
                gatherBodyStore(p, start, s);
            } else {
                gatherBodyStates(p, start, s);
            }
            if (useBias) {
                solveCurrentBiasedWideBatch(world, p, start, inverseStep, s);
            } else {
                solveCurrentRelaxedWideBatch(p, start, inverseStep, s);
            }
            scatterBodyArrays(p, start, s);
            start += WIDTH;
        }
    }

    private static void solveCurrentBiasedWideBatch(B3WorldPort.WorldSlot world, Color p, int start,
            float inverseStep, Scratch s) {
        FloatVector vAx;
        FloatVector vAy;
        FloatVector vAz;
        FloatVector wAx;
        FloatVector wAy;
        FloatVector wAz;
        FloatVector vBx;
        FloatVector vBy;
        FloatVector vBz;
        FloatVector wBx;
        FloatVector wBy;
        FloatVector wBz;
        vAx = FloatVector.fromArray(SPECIES, s.body, VAX);
        vAy = FloatVector.fromArray(SPECIES, s.body, VAY);
        vAz = FloatVector.fromArray(SPECIES, s.body, VAZ);
        wAx = FloatVector.fromArray(SPECIES, s.body, WAX);
        wAy = FloatVector.fromArray(SPECIES, s.body, WAY);
        wAz = FloatVector.fromArray(SPECIES, s.body, WAZ);
        vBx = FloatVector.fromArray(SPECIES, s.body, VBX);
        vBy = FloatVector.fromArray(SPECIES, s.body, VBY);
        vBz = FloatVector.fromArray(SPECIES, s.body, VBZ);
        wBx = FloatVector.fromArray(SPECIES, s.body, WBX);
        wBy = FloatVector.fromArray(SPECIES, s.body, WBY);
        wBz = FloatVector.fromArray(SPECIES, s.body, WBZ);
        for (int manifoldIndex = 0; manifoldIndex < p.manifoldCounts[start]; manifoldIndex++) {
            int manifoldStart = p.manifoldStarts[start] + WIDTH * manifoldIndex;
            computeWideSeparations(p, start, manifoldStart, s);

            FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, manifoldStart);
            FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, manifoldStart);
            FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, manifoldStart);
            FloatVector invMassA = FloatVector.fromArray(SPECIES, p.invMassA, start);
            FloatVector invMassB = FloatVector.fromArray(SPECIES, p.invMassB, start);
            FloatVector softMass = FloatVector.fromArray(SPECIES, p.softMass, start);
            FloatVector impulseScale = FloatVector.fromArray(SPECIES, p.impulseScale, start);
            FloatVector biasRate = FloatVector.fromArray(SPECIES, p.biasRate, start).mul(softMass);

            FloatVector ia00 = FloatVector.fromArray(SPECIES, p.invIA.m00, start);
            FloatVector ia01 = FloatVector.fromArray(SPECIES, p.invIA.m01, start);
            FloatVector ia02 = FloatVector.fromArray(SPECIES, p.invIA.m02, start);
            FloatVector ia11 = FloatVector.fromArray(SPECIES, p.invIA.m11, start);
            FloatVector ia12 = FloatVector.fromArray(SPECIES, p.invIA.m12, start);
            FloatVector ia22 = FloatVector.fromArray(SPECIES, p.invIA.m22, start);
            FloatVector ib00 = FloatVector.fromArray(SPECIES, p.invIB.m00, start);
            FloatVector ib01 = FloatVector.fromArray(SPECIES, p.invIB.m01, start);
            FloatVector ib02 = FloatVector.fromArray(SPECIES, p.invIB.m02, start);
            FloatVector ib11 = FloatVector.fromArray(SPECIES, p.invIB.m11, start);
            FloatVector ib12 = FloatVector.fromArray(SPECIES, p.invIB.m12, start);
            FloatVector ib22 = FloatVector.fromArray(SPECIES, p.invIB.m22, start);

            FloatVector dvX = vBx.sub(vAx);
            FloatVector dvY = vBy.sub(vAy);
            FloatVector dvZ = vBz.sub(vAz);
            FloatVector linearNormalVelocity = nx.mul(dvX).add(ny.mul(dvY)).add(nz.mul(dvZ));
            FloatVector manifoldImpulse = FloatVector.zero(SPECIES);
            int maxPointCount = p.maxPointCount[manifoldStart] & 0xff;
            for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
                PointSoa pointData = p.points[pointIndex];

                FloatVector rAx = FloatVector.fromArray(SPECIES, pointData.rA.x, manifoldStart);
                FloatVector rAy = FloatVector.fromArray(SPECIES, pointData.rA.y, manifoldStart);
                FloatVector rAz = FloatVector.fromArray(SPECIES, pointData.rA.z, manifoldStart);
                FloatVector rBx = FloatVector.fromArray(SPECIES, pointData.rB.x, manifoldStart);
                FloatVector rBy = FloatVector.fromArray(SPECIES, pointData.rB.y, manifoldStart);
                FloatVector rBz = FloatVector.fromArray(SPECIES, pointData.rB.z, manifoldStart);

                FloatVector separation = FloatVector.fromArray(SPECIES, s.separation, pointIndex * WIDTH);
                VectorMask<Float> positive = separation.compare(GT, FloatVector.zero(SPECIES));
                FloatVector velocityBias = biasRate.mul(separation).max(-world.contactSpeed);
                velocityBias = velocityBias.blend(separation.mul(inverseStep), positive);
                FloatVector pointMassScale = softMass.blend(FloatVector.broadcast(SPECIES, 1f), positive);
                FloatVector pointImpulseScale = impulseScale.blend(FloatVector.zero(SPECIES), positive);

                FloatVector uAx = rAy.mul(nz).sub(rAz.mul(ny));
                FloatVector uAy = rAz.mul(nx).sub(rAx.mul(nz));
                FloatVector uAz = rAx.mul(ny).sub(rAy.mul(nx));
                FloatVector uBx = rBy.mul(nz).sub(rBz.mul(ny));
                FloatVector uBy = rBz.mul(nx).sub(rBx.mul(nz));
                FloatVector uBz = rBx.mul(ny).sub(rBy.mul(nx));
                FloatVector gAx = ia00.mul(uAx).add(ia01.mul(uAy).add(ia02.mul(uAz)));
                FloatVector gAy = ia01.mul(uAx).add(ia11.mul(uAy).add(ia12.mul(uAz)));
                FloatVector gAz = ia02.mul(uAx).add(ia12.mul(uAy).add(ia22.mul(uAz)));
                FloatVector gBx = ib00.mul(uBx).add(ib01.mul(uBy).add(ib02.mul(uBz)));
                FloatVector gBy = ib01.mul(uBx).add(ib11.mul(uBy).add(ib12.mul(uBz)));
                FloatVector gBz = ib02.mul(uBx).add(ib12.mul(uBy).add(ib22.mul(uBz)));
                FloatVector vn = linearNormalVelocity.add(uBx.mul(wBx).add(uBy.mul(wBy)).add(uBz.mul(wBz))
                        .sub(uAx.mul(wAx).add(uAy.mul(wAy)).add(uAz.mul(wAz))));

                FloatVector oldImpulse = FloatVector.fromArray(SPECIES, pointData.normalImpulse,
                        manifoldStart);
                FloatVector negImpulse = FloatVector.fromArray(SPECIES, pointData.normalMass, manifoldStart)
                        .mul(pointMassScale.mul(vn).add(velocityBias))
                        .add(pointImpulseScale.mul(oldImpulse));
                FloatVector deltaImpulse = negImpulse.neg().max(oldImpulse.neg());
                FloatVector newImpulse = oldImpulse.add(deltaImpulse);
                newImpulse.intoArray(pointData.normalImpulse, manifoldStart);

                linearNormalVelocity = linearNormalVelocity.add(invMassA.add(invMassB).mul(deltaImpulse));
                manifoldImpulse = manifoldImpulse.add(deltaImpulse);
                wAx = wAx.sub(deltaImpulse.mul(gAx));
                wAy = wAy.sub(deltaImpulse.mul(gAy));
                wAz = wAz.sub(deltaImpulse.mul(gAz));
                wBx = wBx.add(deltaImpulse.mul(gBx));
                wBy = wBy.add(deltaImpulse.mul(gBy));
                wBz = wBz.add(deltaImpulse.mul(gBz));
            }

            FloatVector px = manifoldImpulse.mul(nx);
            FloatVector py = manifoldImpulse.mul(ny);
            FloatVector pz = manifoldImpulse.mul(nz);
            vAx = vAx.sub(invMassA.mul(px));
            vAy = vAy.sub(invMassA.mul(py));
            vAz = vAz.sub(invMassA.mul(pz));
            vBx = vBx.add(invMassB.mul(px));
            vBy = vBy.add(invMassB.mul(py));
            vBz = vBz.add(invMassB.mul(pz));

        }
        vAx.intoArray(s.body, VAX);
        vAy.intoArray(s.body, VAY);
        vAz.intoArray(s.body, VAZ);
        wAx.intoArray(s.body, WAX);
        wAy.intoArray(s.body, WAY);
        wAz.intoArray(s.body, WAZ);
        vBx.intoArray(s.body, VBX);
        vBy.intoArray(s.body, VBY);
        vBz.intoArray(s.body, VBZ);
        wBx.intoArray(s.body, WBX);
        wBy.intoArray(s.body, WBY);
        wBz.intoArray(s.body, WBZ);
    }

    private static void solveCurrentRelaxedWideBatch(Color p, int start, float inverseStep, Scratch s) {
        for (int manifoldIndex = 0; manifoldIndex < p.manifoldCounts[start]; manifoldIndex++) {
            int manifoldStart = p.manifoldStarts[start] + WIDTH * manifoldIndex;
            computeWideSeparations(p, start, manifoldStart, s);
            solveCurrentRelaxedNormals(p, start, manifoldStart, inverseStep, s);
            solveCurrentAngularFriction(p, start, manifoldStart, s);
            solveCurrentTangentFriction(p, start, manifoldStart, s);
        }
    }

    // Relaxation keeps angular normal updates separate from rolling/twist and
    // tangent friction. Linear velocity updates follow this manifold's friction solve.
    private static void solveCurrentRelaxedNormals(Color p, int start, int manifoldStart, float inverseStep,
            Scratch s) {

        FloatVector vAx;
        FloatVector vAy;
        FloatVector vAz;
        FloatVector wAx;
        FloatVector wAy;
        FloatVector wAz;
        FloatVector vBx;
        FloatVector vBy;
        FloatVector vBz;
        FloatVector wBx;
        FloatVector wBy;
        FloatVector wBz;
        vAx = FloatVector.fromArray(SPECIES, s.body, VAX);
        vAy = FloatVector.fromArray(SPECIES, s.body, VAY);
        vAz = FloatVector.fromArray(SPECIES, s.body, VAZ);
        wAx = FloatVector.fromArray(SPECIES, s.body, WAX);
        wAy = FloatVector.fromArray(SPECIES, s.body, WAY);
        wAz = FloatVector.fromArray(SPECIES, s.body, WAZ);
        vBx = FloatVector.fromArray(SPECIES, s.body, VBX);
        vBy = FloatVector.fromArray(SPECIES, s.body, VBY);
        vBz = FloatVector.fromArray(SPECIES, s.body, VBZ);
        wBx = FloatVector.fromArray(SPECIES, s.body, WBX);
        wBy = FloatVector.fromArray(SPECIES, s.body, WBY);
        wBz = FloatVector.fromArray(SPECIES, s.body, WBZ);
        FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, manifoldStart);
        FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, manifoldStart);
        FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, manifoldStart);
        FloatVector invMassA = FloatVector.fromArray(SPECIES, p.invMassA, start);
        FloatVector invMassB = FloatVector.fromArray(SPECIES, p.invMassB, start);
        FloatVector softMass = FloatVector.broadcast(SPECIES, 1f);
        FloatVector impulseScale = FloatVector.zero(SPECIES);

        FloatVector ia00 = FloatVector.fromArray(SPECIES, p.invIA.m00, start);
        FloatVector ia01 = FloatVector.fromArray(SPECIES, p.invIA.m01, start);
        FloatVector ia02 = FloatVector.fromArray(SPECIES, p.invIA.m02, start);
        FloatVector ia11 = FloatVector.fromArray(SPECIES, p.invIA.m11, start);
        FloatVector ia12 = FloatVector.fromArray(SPECIES, p.invIA.m12, start);
        FloatVector ia22 = FloatVector.fromArray(SPECIES, p.invIA.m22, start);
        FloatVector ib00 = FloatVector.fromArray(SPECIES, p.invIB.m00, start);
        FloatVector ib01 = FloatVector.fromArray(SPECIES, p.invIB.m01, start);
        FloatVector ib02 = FloatVector.fromArray(SPECIES, p.invIB.m02, start);
        FloatVector ib11 = FloatVector.fromArray(SPECIES, p.invIB.m11, start);
        FloatVector ib12 = FloatVector.fromArray(SPECIES, p.invIB.m12, start);
        FloatVector ib22 = FloatVector.fromArray(SPECIES, p.invIB.m22, start);

        FloatVector dvX = vBx.sub(vAx);
        FloatVector dvY = vBy.sub(vAy);
        FloatVector dvZ = vBz.sub(vAz);
        FloatVector linearNormalVelocity = nx.mul(dvX).add(ny.mul(dvY)).add(nz.mul(dvZ));
        FloatVector manifoldImpulse = FloatVector.zero(SPECIES);
        FloatVector totalNormalImpulse = FloatVector.zero(SPECIES);
        FloatVector totalTwistLimit = FloatVector.zero(SPECIES);
        int maxPointCount = p.maxPointCount[manifoldStart] & 0xff;
        for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
            PointSoa pointData = p.points[pointIndex];

            FloatVector rAx = FloatVector.fromArray(SPECIES, pointData.rA.x, manifoldStart);
            FloatVector rAy = FloatVector.fromArray(SPECIES, pointData.rA.y, manifoldStart);
            FloatVector rAz = FloatVector.fromArray(SPECIES, pointData.rA.z, manifoldStart);
            FloatVector rBx = FloatVector.fromArray(SPECIES, pointData.rB.x, manifoldStart);
            FloatVector rBy = FloatVector.fromArray(SPECIES, pointData.rB.y, manifoldStart);
            FloatVector rBz = FloatVector.fromArray(SPECIES, pointData.rB.z, manifoldStart);

            FloatVector separation = FloatVector.fromArray(SPECIES, s.separation, pointIndex * WIDTH);
            VectorMask<Float> positive = separation.compare(GT, FloatVector.zero(SPECIES));
            FloatVector velocityBias = FloatVector.zero(SPECIES).max(separation.mul(inverseStep));
            FloatVector pointMassScale = softMass.blend(FloatVector.broadcast(SPECIES, 1f), positive);
            FloatVector pointImpulseScale = impulseScale.blend(FloatVector.zero(SPECIES), positive);

            FloatVector uAx = rAy.mul(nz).sub(rAz.mul(ny));
            FloatVector uAy = rAz.mul(nx).sub(rAx.mul(nz));
            FloatVector uAz = rAx.mul(ny).sub(rAy.mul(nx));
            FloatVector uBx = rBy.mul(nz).sub(rBz.mul(ny));
            FloatVector uBy = rBz.mul(nx).sub(rBx.mul(nz));
            FloatVector uBz = rBx.mul(ny).sub(rBy.mul(nx));
            FloatVector gAx = ia00.mul(uAx).add(ia01.mul(uAy).add(ia02.mul(uAz)));
            FloatVector gAy = ia01.mul(uAx).add(ia11.mul(uAy).add(ia12.mul(uAz)));
            FloatVector gAz = ia02.mul(uAx).add(ia12.mul(uAy).add(ia22.mul(uAz)));
            FloatVector gBx = ib00.mul(uBx).add(ib01.mul(uBy).add(ib02.mul(uBz)));
            FloatVector gBy = ib01.mul(uBx).add(ib11.mul(uBy).add(ib12.mul(uBz)));
            FloatVector gBz = ib02.mul(uBx).add(ib12.mul(uBy).add(ib22.mul(uBz)));
            FloatVector vn = linearNormalVelocity.add(uBx.mul(wBx).add(uBy.mul(wBy)).add(uBz.mul(wBz))
                    .sub(uAx.mul(wAx).add(uAy.mul(wAy)).add(uAz.mul(wAz))));

            FloatVector oldImpulse = FloatVector.fromArray(SPECIES, pointData.normalImpulse, manifoldStart);
            FloatVector negImpulse = FloatVector.fromArray(SPECIES, pointData.normalMass, manifoldStart)
                    .mul(pointMassScale.mul(vn).add(velocityBias))
                    .add(pointImpulseScale.mul(oldImpulse));
            FloatVector deltaImpulse = negImpulse.neg().max(oldImpulse.neg());
            FloatVector newImpulse = oldImpulse.add(deltaImpulse);
            newImpulse.intoArray(pointData.normalImpulse, manifoldStart);

            FloatVector.fromArray(SPECIES, pointData.totalNormalImpulse, manifoldStart).add(newImpulse)
                    .intoArray(pointData.totalNormalImpulse, manifoldStart);
            totalNormalImpulse = totalNormalImpulse.add(newImpulse);
            totalTwistLimit = totalTwistLimit
                    .add(FloatVector.fromArray(SPECIES, pointData.leverArm, manifoldStart).mul(newImpulse));

            linearNormalVelocity = linearNormalVelocity.add(invMassA.add(invMassB).mul(deltaImpulse));
            manifoldImpulse = manifoldImpulse.add(deltaImpulse);
            wAx = wAx.sub(deltaImpulse.mul(gAx));
            wAy = wAy.sub(deltaImpulse.mul(gAy));
            wAz = wAz.sub(deltaImpulse.mul(gAz));
            wBx = wBx.add(deltaImpulse.mul(gBx));
            wBy = wBy.add(deltaImpulse.mul(gBy));
            wBz = wBz.add(deltaImpulse.mul(gBz));
        }

        wAx.intoArray(s.body, WAX);
        wAy.intoArray(s.body, WAY);
        wAz.intoArray(s.body, WAZ);
        wBx.intoArray(s.body, WBX);
        wBy.intoArray(s.body, WBY);
        wBz.intoArray(s.body, WBZ);
        manifoldImpulse.intoArray(s.normalImpulses, MANIFOLD_IMPULSE);
        totalNormalImpulse.intoArray(s.normalImpulses, TOTAL_NORMAL_IMPULSE);
        totalTwistLimit.intoArray(s.normalImpulses, TOTAL_TWIST_LIMIT);
    }

    private static void solveCurrentAngularFriction(Color p, int start, int manifoldStart, Scratch s) {
        FloatVector wAx = FloatVector.fromArray(SPECIES, s.body, WAX);
        FloatVector wAy = FloatVector.fromArray(SPECIES, s.body, WAY);
        FloatVector wAz = FloatVector.fromArray(SPECIES, s.body, WAZ);
        FloatVector wBx = FloatVector.fromArray(SPECIES, s.body, WBX);
        FloatVector wBy = FloatVector.fromArray(SPECIES, s.body, WBY);
        FloatVector wBz = FloatVector.fromArray(SPECIES, s.body, WBZ);
        FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, manifoldStart);
        FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, manifoldStart);
        FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, manifoldStart);

        FloatVector ia00 = FloatVector.fromArray(SPECIES, p.invIA.m00, start);
        FloatVector ia01 = FloatVector.fromArray(SPECIES, p.invIA.m01, start);
        FloatVector ia02 = FloatVector.fromArray(SPECIES, p.invIA.m02, start);
        FloatVector ia11 = FloatVector.fromArray(SPECIES, p.invIA.m11, start);
        FloatVector ia12 = FloatVector.fromArray(SPECIES, p.invIA.m12, start);
        FloatVector ia22 = FloatVector.fromArray(SPECIES, p.invIA.m22, start);
        FloatVector ib00 = FloatVector.fromArray(SPECIES, p.invIB.m00, start);
        FloatVector ib01 = FloatVector.fromArray(SPECIES, p.invIB.m01, start);
        FloatVector ib02 = FloatVector.fromArray(SPECIES, p.invIB.m02, start);
        FloatVector ib11 = FloatVector.fromArray(SPECIES, p.invIB.m11, start);
        FloatVector ib12 = FloatVector.fromArray(SPECIES, p.invIB.m12, start);
        FloatVector ib22 = FloatVector.fromArray(SPECIES, p.invIB.m22, start);

        FloatVector totalNormalImpulse = FloatVector.fromArray(SPECIES, s.normalImpulses,
                TOTAL_NORMAL_IMPULSE);
        FloatVector totalTwistLimit = FloatVector.fromArray(SPECIES, s.normalImpulses, TOTAL_TWIST_LIMIT);
        FloatVector rollingResistance = FloatVector.fromArray(SPECIES, p.rollingResistance, start);
        VectorMask<Float> anyRolling = rollingResistance.compare(GT, FloatVector.zero(SPECIES));
        VectorMask<Float> rollingMask = anyRolling
                .and(FloatVector.fromArray(SPECIES, p.active, manifoldStart).compare(GT,
                        FloatVector.zero(SPECIES)));
        if (anyRolling.anyTrue()) {
            FloatVector dax = wAx.sub(wBx);
            FloatVector day = wAy.sub(wBy);
            FloatVector daz = wAz.sub(wBz);
            FloatVector rm00 = FloatVector.fromArray(SPECIES, p.rollingMass.m00, start);
            FloatVector rm01 = FloatVector.fromArray(SPECIES, p.rollingMass.m01, start);
            FloatVector rm02 = FloatVector.fromArray(SPECIES, p.rollingMass.m02, start);
            FloatVector rm11 = FloatVector.fromArray(SPECIES, p.rollingMass.m11, start);
            FloatVector rm12 = FloatVector.fromArray(SPECIES, p.rollingMass.m12, start);
            FloatVector rm22 = FloatVector.fromArray(SPECIES, p.rollingMass.m22, start);
            FloatVector dx = rm00.mul(dax).add(rm01.mul(day).add(rm02.mul(daz)));
            FloatVector dy = rm01.mul(dax).add(rm11.mul(day).add(rm12.mul(daz)));
            FloatVector dz = rm02.mul(dax).add(rm12.mul(day).add(rm22.mul(daz)));
            FloatVector oldX = FloatVector.fromArray(SPECIES, p.rollingImpulse.x, manifoldStart);
            FloatVector oldY = FloatVector.fromArray(SPECIES, p.rollingImpulse.y, manifoldStart);
            FloatVector oldZ = FloatVector.fromArray(SPECIES, p.rollingImpulse.z, manifoldStart);
            FloatVector nextX = oldX.add(dx);
            FloatVector nextY = oldY.add(dy);
            FloatVector nextZ = oldZ.add(dz);
            FloatVector maxImpulse = rollingResistance.mul(totalNormalImpulse);
            FloatVector lengthSquared = nextX.mul(nextX).add(nextY.mul(nextY)).add(nextZ.mul(nextZ));
            VectorMask<Float> normalizeMask = lengthSquared.compare(GT,
                    FloatVector.broadcast(SPECIES, Math.ulp(1f)).add(maxImpulse.mul(maxImpulse)));
            FloatVector normalize = maxImpulse.div(lengthSquared.lanewise(
                    jdk.incubator.vector.VectorOperators.SQRT)
                    .add(FloatVector.broadcast(SPECIES, Math.ulp(1f))));
            FloatVector scale = FloatVector.broadcast(SPECIES, 1f).blend(normalize, normalizeMask);
            nextX = FloatVector.zero(SPECIES).blend(nextX.mul(scale), rollingMask);
            nextY = FloatVector.zero(SPECIES).blend(nextY.mul(scale), rollingMask);
            nextZ = FloatVector.zero(SPECIES).blend(nextZ.mul(scale), rollingMask);
            nextX.intoArray(p.rollingImpulse.x, manifoldStart);
            nextY.intoArray(p.rollingImpulse.y, manifoldStart);
            nextZ.intoArray(p.rollingImpulse.z, manifoldStart);
            dx = nextX.sub(oldX);
            dy = nextY.sub(oldY);
            dz = nextZ.sub(oldZ);
            wAx = wAx.sub(ia00.mul(dx).add(ia01.mul(dy).add(ia02.mul(dz))));
            wAy = wAy.sub(ia01.mul(dx).add(ia11.mul(dy).add(ia12.mul(dz))));
            wAz = wAz.sub(ia02.mul(dx).add(ia12.mul(dy).add(ia22.mul(dz))));
            wBx = wBx.add(ib00.mul(dx).add(ib01.mul(dy).add(ib02.mul(dz))));
            wBy = wBy.add(ib01.mul(dx).add(ib11.mul(dy).add(ib12.mul(dz))));
            wBz = wBz.add(ib02.mul(dx).add(ib12.mul(dy).add(ib22.mul(dz))));
        }

        FloatVector twistSpeed = wBx.sub(wAx).mul(nx)
                .add(wBy.sub(wAy).mul(ny)).add(wBz.sub(wAz).mul(nz));
        FloatVector maxTwist = FloatVector.fromArray(SPECIES, p.friction, start).mul(totalTwistLimit);
        FloatVector oldTwist = FloatVector.fromArray(SPECIES, p.twistImpulse, manifoldStart);
        FloatVector twistDelta = FloatVector.fromArray(SPECIES, p.twistMass, manifoldStart).mul(twistSpeed)
                .neg();
        twistDelta = maxTwist.neg().sub(oldTwist).max(twistDelta.min(maxTwist.sub(oldTwist)));
        oldTwist.add(twistDelta).intoArray(p.twistImpulse, manifoldStart);
        wAx = wAx.sub(twistDelta.mul(ia00.mul(nx).add(ia01.mul(ny).add(ia02.mul(nz)))));
        wAy = wAy.sub(twistDelta.mul(ia01.mul(nx).add(ia11.mul(ny).add(ia12.mul(nz)))));
        wAz = wAz.sub(twistDelta.mul(ia02.mul(nx).add(ia12.mul(ny).add(ia22.mul(nz)))));
        wBx = wBx.add(twistDelta.mul(ib00.mul(nx).add(ib01.mul(ny).add(ib02.mul(nz)))));
        wBy = wBy.add(twistDelta.mul(ib01.mul(nx).add(ib11.mul(ny).add(ib12.mul(nz)))));
        wBz = wBz.add(twistDelta.mul(ib02.mul(nx).add(ib12.mul(ny).add(ib22.mul(nz)))));

        wAx.intoArray(s.body, WAX);
        wAy.intoArray(s.body, WAY);
        wAz.intoArray(s.body, WAZ);
        wBx.intoArray(s.body, WBX);
        wBy.intoArray(s.body, WBY);
        wBz.intoArray(s.body, WBZ);
    }

    private static void solveCurrentTangentFriction(Color p, int start, int manifoldStart, Scratch s) {

        FloatVector vAx;
        FloatVector vAy;
        FloatVector vAz;
        FloatVector wAx;
        FloatVector wAy;
        FloatVector wAz;
        FloatVector vBx;
        FloatVector vBy;
        FloatVector vBz;
        FloatVector wBx;
        FloatVector wBy;
        FloatVector wBz;
        vAx = FloatVector.fromArray(SPECIES, s.body, VAX);
        vAy = FloatVector.fromArray(SPECIES, s.body, VAY);
        vAz = FloatVector.fromArray(SPECIES, s.body, VAZ);
        wAx = FloatVector.fromArray(SPECIES, s.body, WAX);
        wAy = FloatVector.fromArray(SPECIES, s.body, WAY);
        wAz = FloatVector.fromArray(SPECIES, s.body, WAZ);
        vBx = FloatVector.fromArray(SPECIES, s.body, VBX);
        vBy = FloatVector.fromArray(SPECIES, s.body, VBY);
        vBz = FloatVector.fromArray(SPECIES, s.body, VBZ);
        wBx = FloatVector.fromArray(SPECIES, s.body, WBX);
        wBy = FloatVector.fromArray(SPECIES, s.body, WBY);
        wBz = FloatVector.fromArray(SPECIES, s.body, WBZ);
        FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, manifoldStart);
        FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, manifoldStart);
        FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, manifoldStart);
        FloatVector invMassA = FloatVector.fromArray(SPECIES, p.invMassA, start);
        FloatVector invMassB = FloatVector.fromArray(SPECIES, p.invMassB, start);

        FloatVector ia00 = FloatVector.fromArray(SPECIES, p.invIA.m00, start);
        FloatVector ia01 = FloatVector.fromArray(SPECIES, p.invIA.m01, start);
        FloatVector ia02 = FloatVector.fromArray(SPECIES, p.invIA.m02, start);
        FloatVector ia11 = FloatVector.fromArray(SPECIES, p.invIA.m11, start);
        FloatVector ia12 = FloatVector.fromArray(SPECIES, p.invIA.m12, start);
        FloatVector ia22 = FloatVector.fromArray(SPECIES, p.invIA.m22, start);
        FloatVector ib00 = FloatVector.fromArray(SPECIES, p.invIB.m00, start);
        FloatVector ib01 = FloatVector.fromArray(SPECIES, p.invIB.m01, start);
        FloatVector ib02 = FloatVector.fromArray(SPECIES, p.invIB.m02, start);
        FloatVector ib11 = FloatVector.fromArray(SPECIES, p.invIB.m11, start);
        FloatVector ib12 = FloatVector.fromArray(SPECIES, p.invIB.m12, start);
        FloatVector ib22 = FloatVector.fromArray(SPECIES, p.invIB.m22, start);

        FloatVector dvX = vBx.sub(vAx);
        FloatVector dvY = vBy.sub(vAy);
        FloatVector dvZ = vBz.sub(vAz);
        FloatVector linearTangentVelocity1 = FloatVector.fromArray(SPECIES, p.tangent1.x, manifoldStart)
                .mul(dvX)
                .add(FloatVector.fromArray(SPECIES, p.tangent1.y, manifoldStart).mul(dvY))
                .add(FloatVector.fromArray(SPECIES, p.tangent1.z, manifoldStart).mul(dvZ))
                .sub(FloatVector.fromArray(SPECIES, p.tangentVelocity1, manifoldStart));
        FloatVector linearTangentVelocity2 = FloatVector.fromArray(SPECIES, p.tangent2.x, manifoldStart)
                .mul(dvX)
                .add(FloatVector.fromArray(SPECIES, p.tangent2.y, manifoldStart).mul(dvY))
                .add(FloatVector.fromArray(SPECIES, p.tangent2.z, manifoldStart).mul(dvZ))
                .sub(FloatVector.fromArray(SPECIES, p.tangentVelocity2, manifoldStart));
        FloatVector manifoldImpulse = FloatVector.fromArray(SPECIES, s.normalImpulses, MANIFOLD_IMPULSE);
        FloatVector totalNormalImpulse = FloatVector.fromArray(SPECIES, s.normalImpulses,
                TOTAL_NORMAL_IMPULSE);
        FloatVector t1x = FloatVector.fromArray(SPECIES, p.tangent1.x, manifoldStart);
        FloatVector t1y = FloatVector.fromArray(SPECIES, p.tangent1.y, manifoldStart);
        FloatVector t1z = FloatVector.fromArray(SPECIES, p.tangent1.z, manifoldStart);
        FloatVector t2x = FloatVector.fromArray(SPECIES, p.tangent2.x, manifoldStart);
        FloatVector t2y = FloatVector.fromArray(SPECIES, p.tangent2.y, manifoldStart);
        FloatVector t2z = FloatVector.fromArray(SPECIES, p.tangent2.z, manifoldStart);
        FloatVector rAx = FloatVector.fromArray(SPECIES, p.centerA.x, manifoldStart);
        FloatVector rAy = FloatVector.fromArray(SPECIES, p.centerA.y, manifoldStart);
        FloatVector rAz = FloatVector.fromArray(SPECIES, p.centerA.z, manifoldStart);
        FloatVector rBx = FloatVector.fromArray(SPECIES, p.centerB.x, manifoldStart);
        FloatVector rBy = FloatVector.fromArray(SPECIES, p.centerB.y, manifoldStart);
        FloatVector rBz = FloatVector.fromArray(SPECIES, p.centerB.z, manifoldStart);
        FloatVector angularX = wBy.mul(rBz).sub(wBz.mul(rBy)).sub(wAy.mul(rAz).sub(wAz.mul(rAy)));
        FloatVector angularY = wBz.mul(rBx).sub(wBx.mul(rBz)).sub(wAz.mul(rAx).sub(wAx.mul(rAz)));
        FloatVector angularZ = wBx.mul(rBy).sub(wBy.mul(rBx)).sub(wAx.mul(rAy).sub(wAy.mul(rAx)));
        FloatVector vt1 = linearTangentVelocity1
                .add(angularX.mul(t1x).add(angularY.mul(t1y)).add(angularZ.mul(t1z)));
        FloatVector vt2 = linearTangentVelocity2
                .add(angularX.mul(t2x).add(angularY.mul(t2y)).add(angularZ.mul(t2z)));
        FloatVector tm00 = FloatVector.fromArray(SPECIES, p.tangentMass.m00, manifoldStart);
        FloatVector tm01 = FloatVector.fromArray(SPECIES, p.tangentMass.m01, manifoldStart);
        FloatVector tm11 = FloatVector.fromArray(SPECIES, p.tangentMass.m11, manifoldStart);
        FloatVector delta1 = tm00.mul(vt1).add(tm01.mul(vt2)).neg();
        FloatVector delta2 = tm01.mul(vt1).add(tm11.mul(vt2)).neg();
        FloatVector old1 = FloatVector.fromArray(SPECIES, p.frictionImpulse1, manifoldStart);
        FloatVector old2 = FloatVector.fromArray(SPECIES, p.frictionImpulse2, manifoldStart);
        FloatVector next1 = old1.add(delta1);
        FloatVector next2 = old2.add(delta2);
        FloatVector maxFriction = FloatVector.fromArray(SPECIES, p.friction, start).mul(totalNormalImpulse);
        FloatVector lengthSquared = next1.mul(next1).add(next2.mul(next2));
        VectorMask<Float> clampMask = lengthSquared.compare(GT, maxFriction.mul(maxFriction));
        FloatVector normalize = maxFriction.div(lengthSquared.lanewise(
                jdk.incubator.vector.VectorOperators.SQRT).add(FloatVector.broadcast(SPECIES, Math.ulp(1f))));
        FloatVector scale = FloatVector.broadcast(SPECIES, 1f).blend(normalize, clampMask);
        next1 = next1.mul(scale);
        next2 = next2.mul(scale);
        next1.intoArray(p.frictionImpulse1, manifoldStart);
        next2.intoArray(p.frictionImpulse2, manifoldStart);
        delta1 = next1.sub(old1);
        delta2 = next2.sub(old2);
        FloatVector px = delta1.mul(t1x).add(delta2.mul(t2x));
        FloatVector py = delta1.mul(t1y).add(delta2.mul(t2y));
        FloatVector pz = delta1.mul(t1z).add(delta2.mul(t2z));

        FloatVector caX = rAy.mul(pz).sub(rAz.mul(py));
        FloatVector caY = rAz.mul(px).sub(rAx.mul(pz));
        FloatVector caZ = rAx.mul(py).sub(rAy.mul(px));
        wAx = wAx.sub(ia00.mul(caX).add(ia01.mul(caY).add(ia02.mul(caZ))));
        wAy = wAy.sub(ia01.mul(caX).add(ia11.mul(caY).add(ia12.mul(caZ))));
        wAz = wAz.sub(ia02.mul(caX).add(ia12.mul(caY).add(ia22.mul(caZ))));

        FloatVector cbX = rBy.mul(pz).sub(rBz.mul(py));
        FloatVector cbY = rBz.mul(px).sub(rBx.mul(pz));
        FloatVector cbZ = rBx.mul(py).sub(rBy.mul(px));
        wBx = wBx.add(ib00.mul(cbX).add(ib01.mul(cbY).add(ib02.mul(cbZ))));
        wBy = wBy.add(ib01.mul(cbX).add(ib11.mul(cbY).add(ib12.mul(cbZ))));
        wBz = wBz.add(ib02.mul(cbX).add(ib12.mul(cbY).add(ib22.mul(cbZ))));
        px = px.add(manifoldImpulse.mul(nx));
        py = py.add(manifoldImpulse.mul(ny));
        pz = pz.add(manifoldImpulse.mul(nz));
        vAx = vAx.sub(invMassA.mul(px));
        vAy = vAy.sub(invMassA.mul(py));
        vAz = vAz.sub(invMassA.mul(pz));
        vBx = vBx.add(invMassB.mul(px));
        vBy = vBy.add(invMassB.mul(py));
        vBz = vBz.add(invMassB.mul(pz));

        vAx.intoArray(s.body, VAX);
        vAy.intoArray(s.body, VAY);
        vAz.intoArray(s.body, VAZ);
        wAx.intoArray(s.body, WAX);
        wAy.intoArray(s.body, WAY);
        wAz.intoArray(s.body, WAZ);
        vBx.intoArray(s.body, VBX);
        vBy.intoArray(s.body, VBY);
        vBz.intoArray(s.body, VBZ);
        wBx.intoArray(s.body, WBX);
        wBy.intoArray(s.body, WBY);
        wBz.intoArray(s.body, WBZ);
    }

    private static void applyCurrentRestitutionWideRange(B3WorldPort.WorldSlot world, Color p,
            int start, int end, Scratch s) {
        while (start < end) {
            FloatVector restitution = FloatVector.fromArray(SPECIES, p.restitution, start);
            if (!world.enableRestitutionPropagation
                    && restitution.compare(EQ, FloatVector.zero(SPECIES)).allTrue()) {
                start += WIDTH;
                continue;
            }
            if (p.useBodyStore) {
                gatherBodyStore(p, start, s);
            } else {
                gatherBodyStates(p, start, s);
            }
            FloatVector vAx = FloatVector.fromArray(SPECIES, s.body, VAX);
            FloatVector vAy = FloatVector.fromArray(SPECIES, s.body, VAY);
            FloatVector vAz = FloatVector.fromArray(SPECIES, s.body, VAZ);
            FloatVector wAx = FloatVector.fromArray(SPECIES, s.body, WAX);
            FloatVector wAy = FloatVector.fromArray(SPECIES, s.body, WAY);
            FloatVector wAz = FloatVector.fromArray(SPECIES, s.body, WAZ);
            FloatVector vBx = FloatVector.fromArray(SPECIES, s.body, VBX);
            FloatVector vBy = FloatVector.fromArray(SPECIES, s.body, VBY);
            FloatVector vBz = FloatVector.fromArray(SPECIES, s.body, VBZ);
            FloatVector wBx = FloatVector.fromArray(SPECIES, s.body, WBX);
            FloatVector wBy = FloatVector.fromArray(SPECIES, s.body, WBY);
            FloatVector wBz = FloatVector.fromArray(SPECIES, s.body, WBZ);
            for (int manifoldIndex = 0; manifoldIndex < p.manifoldCounts[start]; manifoldIndex++) {
                int manifoldStart = p.manifoldStarts[start] + WIDTH * manifoldIndex;
                computeWideSeparations(p, start, manifoldStart, s);
                FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, manifoldStart);
                FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, manifoldStart);
                FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, manifoldStart);
                FloatVector invMassA = FloatVector.fromArray(SPECIES, p.invMassA, start);
                FloatVector invMassB = FloatVector.fromArray(SPECIES, p.invMassB, start);
                FloatVector ia00 = FloatVector.fromArray(SPECIES, p.invIA.m00, start);
                FloatVector ia01 = FloatVector.fromArray(SPECIES, p.invIA.m01, start);
                FloatVector ia02 = FloatVector.fromArray(SPECIES, p.invIA.m02, start);
                FloatVector ia11 = FloatVector.fromArray(SPECIES, p.invIA.m11, start);
                FloatVector ia12 = FloatVector.fromArray(SPECIES, p.invIA.m12, start);
                FloatVector ia22 = FloatVector.fromArray(SPECIES, p.invIA.m22, start);
                FloatVector ib00 = FloatVector.fromArray(SPECIES, p.invIB.m00, start);
                FloatVector ib01 = FloatVector.fromArray(SPECIES, p.invIB.m01, start);
                FloatVector ib02 = FloatVector.fromArray(SPECIES, p.invIB.m02, start);
                FloatVector ib11 = FloatVector.fromArray(SPECIES, p.invIB.m11, start);
                FloatVector ib12 = FloatVector.fromArray(SPECIES, p.invIB.m12, start);
                FloatVector ib22 = FloatVector.fromArray(SPECIES, p.invIB.m22, start);
                VectorMask<Float> noRestitution = restitution.compare(EQ, FloatVector.zero(SPECIES));
                int maxPointCount = p.maxPointCount[manifoldStart] & 0xff;
                for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
                    PointSoa point = p.points[pointIndex];
                    FloatVector relativeVelocity = FloatVector.fromArray(SPECIES, point.relativeVelocity,
                            manifoldStart);
                    FloatVector totalImpulse = FloatVector.fromArray(SPECIES, point.totalNormalImpulse,
                            manifoldStart);
                    FloatVector restitutionImpulse = FloatVector.fromArray(SPECIES, point.restitutionImpulse,
                            manifoldStart);
                    FloatVector compression = totalImpulse.sub(restitutionImpulse);
                    VectorMask<Float> armed = restitution.compare(GT, FloatVector.zero(SPECIES))
                            .and(relativeVelocity.compare(jdk.incubator.vector.VectorOperators.LT,
                                    -world.restitutionThreshold))
                            .and(compression.compare(GT, FloatVector.zero(SPECIES)));
                    FloatVector mass = FloatVector.fromArray(SPECIES, point.normalMass, manifoldStart);
                    if (!world.enableRestitutionPropagation) {
                        mass = mass.blend(FloatVector.zero(SPECIES), noRestitution);
                    }
                    FloatVector velocityBias = FloatVector.zero(SPECIES)
                            .max(FloatVector.fromArray(SPECIES, s.separation, pointIndex * WIDTH)
                                    .mul(world.lastInvH))
                            .blend(restitution.mul(relativeVelocity), armed);
                    FloatVector rAx = FloatVector.fromArray(SPECIES, point.rA.x, manifoldStart);
                    FloatVector rAy = FloatVector.fromArray(SPECIES, point.rA.y, manifoldStart);
                    FloatVector rAz = FloatVector.fromArray(SPECIES, point.rA.z, manifoldStart);
                    FloatVector rBx = FloatVector.fromArray(SPECIES, point.rB.x, manifoldStart);
                    FloatVector rBy = FloatVector.fromArray(SPECIES, point.rB.y, manifoldStart);
                    FloatVector rBz = FloatVector.fromArray(SPECIES, point.rB.z, manifoldStart);
                    FloatVector vrAx = vAx.add(wAy.mul(rAz).sub(wAz.mul(rAy)));
                    FloatVector vrAy = vAy.add(wAz.mul(rAx).sub(wAx.mul(rAz)));
                    FloatVector vrAz = vAz.add(wAx.mul(rAy).sub(wAy.mul(rAx)));
                    FloatVector vrBx = vBx.add(wBy.mul(rBz).sub(wBz.mul(rBy)));
                    FloatVector vrBy = vBy.add(wBz.mul(rBx).sub(wBx.mul(rBz)));
                    FloatVector vrBz = vBz.add(wBx.mul(rBy).sub(wBy.mul(rBx)));
                    FloatVector vn = vrBx.sub(vrAx).mul(nx)
                            .add(vrBy.sub(vrAy).mul(ny)).add(vrBz.sub(vrAz).mul(nz));
                    FloatVector negImpulse = mass.mul(vn.add(velocityBias));
                    FloatVector oldImpulse = FloatVector.fromArray(SPECIES, point.normalImpulse,
                            manifoldStart);
                    FloatVector nextImpulse = oldImpulse.sub(negImpulse).max(FloatVector.zero(SPECIES));
                    FloatVector deltaImpulse = nextImpulse.sub(oldImpulse);
                    FloatVector approach = mass.mul(vn).neg().max(FloatVector.zero(SPECIES))
                            .min(deltaImpulse.max(FloatVector.zero(SPECIES)));
                    FloatVector allowance = restitution.mul(compression.add(approach))
                            .sub(restitutionImpulse);
                    deltaImpulse = deltaImpulse.blend(
                            deltaImpulse.min(approach.add(allowance.max(FloatVector.zero(SPECIES)))), armed);
                    oldImpulse.add(deltaImpulse).intoArray(point.normalImpulse, manifoldStart);
                    restitutionImpulse.add(deltaImpulse.sub(approach)).intoArray(point.restitutionImpulse,
                            manifoldStart);
                    totalImpulse.add(deltaImpulse).intoArray(point.totalNormalImpulse, manifoldStart);
                    FloatVector px = deltaImpulse.mul(nx);
                    FloatVector py = deltaImpulse.mul(ny);
                    FloatVector pz = deltaImpulse.mul(nz);
                    vAx = vAx.sub(invMassA.mul(px));
                    vAy = vAy.sub(invMassA.mul(py));
                    vAz = vAz.sub(invMassA.mul(pz));
                    FloatVector caX = rAy.mul(pz).sub(rAz.mul(py));
                    FloatVector caY = rAz.mul(px).sub(rAx.mul(pz));
                    FloatVector caZ = rAx.mul(py).sub(rAy.mul(px));
                    wAx = wAx.sub(ia00.mul(caX).add(ia01.mul(caY).add(ia02.mul(caZ))));
                    wAy = wAy.sub(ia01.mul(caX).add(ia11.mul(caY).add(ia12.mul(caZ))));
                    wAz = wAz.sub(ia02.mul(caX).add(ia12.mul(caY).add(ia22.mul(caZ))));
                    vBx = vBx.add(invMassB.mul(px));
                    vBy = vBy.add(invMassB.mul(py));
                    vBz = vBz.add(invMassB.mul(pz));
                    FloatVector cbX = rBy.mul(pz).sub(rBz.mul(py));
                    FloatVector cbY = rBz.mul(px).sub(rBx.mul(pz));
                    FloatVector cbZ = rBx.mul(py).sub(rBy.mul(px));
                    wBx = wBx.add(ib00.mul(cbX).add(ib01.mul(cbY).add(ib02.mul(cbZ))));
                    wBy = wBy.add(ib01.mul(cbX).add(ib11.mul(cbY).add(ib12.mul(cbZ))));
                    wBz = wBz.add(ib02.mul(cbX).add(ib12.mul(cbY).add(ib22.mul(cbZ))));
                }
            }
            if (p.useBodyStore) {
                scatterBodyStore(p, start, s, vAx, vAy, vAz, wAx, wAy, wAz,
                        vBx, vBy, vBz, wBx, wBy, wBz);
            } else {
                scatterBodyStates(p, start, s, vAx, vAy, vAz, wAx, wAy, wAz,
                        vBx, vBy, vBz, wBx, wBy, wBz);
            }
            start += WIDTH;
        }
    }

    private static void warmStartCurrentWideRange(Color p, int start, int end, Scratch s) {
        while (start < end) {
            if (p.useBodyStore) {
                gatherBodyVelocitiesStore(p, start, s);
            } else {
                gatherBodyVelocitiesStates(p, start, s);
            }
            warmStartCurrentWideBatch(p, start, s);
            scatterBodyArrays(p, start, s);
            start += WIDTH;
        }
    }

    private static void warmStartCurrentWideBatch(Color p, int start, Scratch s) {
        FloatVector linearX = FloatVector.zero(SPECIES);
        FloatVector linearY = FloatVector.zero(SPECIES);
        FloatVector linearZ = FloatVector.zero(SPECIES);
        FloatVector angularAX = FloatVector.zero(SPECIES);
        FloatVector angularAY = FloatVector.zero(SPECIES);
        FloatVector angularAZ = FloatVector.zero(SPECIES);
        FloatVector angularBX = FloatVector.zero(SPECIES);
        FloatVector angularBY = FloatVector.zero(SPECIES);
        FloatVector angularBZ = FloatVector.zero(SPECIES);
        for (int manifoldIndex = 0; manifoldIndex < p.manifoldCounts[start]; manifoldIndex++) {
            int manifoldStart = p.manifoldStarts[start] + WIDTH * manifoldIndex;
            FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, manifoldStart);
            FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, manifoldStart);
            FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, manifoldStart);
            FloatVector total = FloatVector.zero(SPECIES);
            FloatVector mAx = FloatVector.zero(SPECIES);
            FloatVector mAy = FloatVector.zero(SPECIES);
            FloatVector mAz = FloatVector.zero(SPECIES);
            FloatVector mBx = FloatVector.zero(SPECIES);
            FloatVector mBy = FloatVector.zero(SPECIES);
            FloatVector mBz = FloatVector.zero(SPECIES);
            int maxPointCount = p.maxPointCount[manifoldStart] & 0xff;
            for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
                PointSoa point = p.points[pointIndex];
                FloatVector impulse = FloatVector.fromArray(SPECIES, point.normalImpulse, manifoldStart);
                total = total.add(impulse);
                mAx = mAx.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rA.x, manifoldStart)));
                mAy = mAy.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rA.y, manifoldStart)));
                mAz = mAz.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rA.z, manifoldStart)));
                mBx = mBx.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rB.x, manifoldStart)));
                mBy = mBy.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rB.y, manifoldStart)));
                mBz = mBz.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rB.z, manifoldStart)));
            }
            FloatVector f1 = FloatVector.fromArray(SPECIES, p.frictionImpulse1, manifoldStart);
            FloatVector f2 = FloatVector.fromArray(SPECIES, p.frictionImpulse2, manifoldStart);
            FloatVector fx = f1.mul(FloatVector.fromArray(SPECIES, p.tangent1.x, manifoldStart))
                    .add(f2.mul(FloatVector.fromArray(SPECIES, p.tangent2.x, manifoldStart)));
            FloatVector fy = f1.mul(FloatVector.fromArray(SPECIES, p.tangent1.y, manifoldStart))
                    .add(f2.mul(FloatVector.fromArray(SPECIES, p.tangent2.y, manifoldStart)));
            FloatVector fz = f1.mul(FloatVector.fromArray(SPECIES, p.tangent1.z, manifoldStart))
                    .add(f2.mul(FloatVector.fromArray(SPECIES, p.tangent2.z, manifoldStart)));
            FloatVector twist = FloatVector.fromArray(SPECIES, p.twistImpulse, manifoldStart);
            FloatVector rAx = FloatVector.fromArray(SPECIES, p.centerA.x, manifoldStart);
            FloatVector rAy = FloatVector.fromArray(SPECIES, p.centerA.y, manifoldStart);
            FloatVector rAz = FloatVector.fromArray(SPECIES, p.centerA.z, manifoldStart);
            FloatVector rBx = FloatVector.fromArray(SPECIES, p.centerB.x, manifoldStart);
            FloatVector rBy = FloatVector.fromArray(SPECIES, p.centerB.y, manifoldStart);
            FloatVector rBz = FloatVector.fromArray(SPECIES, p.centerB.z, manifoldStart);
            FloatVector aX = mAy.mul(nz).sub(mAz.mul(ny)).add(rAy.mul(fz).sub(rAz.mul(fy)))
                    .add(twist.mul(nx));
            FloatVector aY = mAz.mul(nx).sub(mAx.mul(nz)).add(rAz.mul(fx).sub(rAx.mul(fz)))
                    .add(twist.mul(ny));
            FloatVector aZ = mAx.mul(ny).sub(mAy.mul(nx)).add(rAx.mul(fy).sub(rAy.mul(fx)))
                    .add(twist.mul(nz));
            FloatVector bX = mBy.mul(nz).sub(mBz.mul(ny)).add(rBy.mul(fz).sub(rBz.mul(fy)))
                    .add(twist.mul(nx));
            FloatVector bY = mBz.mul(nx).sub(mBx.mul(nz)).add(rBz.mul(fx).sub(rBx.mul(fz)))
                    .add(twist.mul(ny));
            FloatVector bZ = mBx.mul(ny).sub(mBy.mul(nx)).add(rBx.mul(fy).sub(rBy.mul(fx)))
                    .add(twist.mul(nz));
            if (!FloatVector.fromArray(SPECIES, p.rollingResistance, start)
                    .compare(EQ, FloatVector.zero(SPECIES)).allTrue()) {
                FloatVector rx = FloatVector.fromArray(SPECIES, p.rollingImpulse.x, manifoldStart);
                FloatVector ry = FloatVector.fromArray(SPECIES, p.rollingImpulse.y, manifoldStart);
                FloatVector rz = FloatVector.fromArray(SPECIES, p.rollingImpulse.z, manifoldStart);
                aX = aX.add(rx);
                aY = aY.add(ry);
                aZ = aZ.add(rz);
                bX = bX.add(rx);
                bY = bY.add(ry);
                bZ = bZ.add(rz);
            }
            angularAX = angularAX.add(aX);
            angularAY = angularAY.add(aY);
            angularAZ = angularAZ.add(aZ);
            angularBX = angularBX.add(bX);
            angularBY = angularBY.add(bY);
            angularBZ = angularBZ.add(bZ);
            linearX = linearX.add(fx.add(total.mul(nx)));
            linearY = linearY.add(fy.add(total.mul(ny)));
            linearZ = linearZ.add(fz.add(total.mul(nz)));
        }
        // Keep these vectors out of the nested manifold/point accumulation loops.
        // The graph color owns each writable body throughout this batch.
        FloatVector vAx = FloatVector.fromArray(SPECIES, s.body, VAX);
        FloatVector vAy = FloatVector.fromArray(SPECIES, s.body, VAY);
        FloatVector vAz = FloatVector.fromArray(SPECIES, s.body, VAZ);
        FloatVector wAx = FloatVector.fromArray(SPECIES, s.body, WAX);
        FloatVector wAy = FloatVector.fromArray(SPECIES, s.body, WAY);
        FloatVector wAz = FloatVector.fromArray(SPECIES, s.body, WAZ);
        FloatVector vBx = FloatVector.fromArray(SPECIES, s.body, VBX);
        FloatVector vBy = FloatVector.fromArray(SPECIES, s.body, VBY);
        FloatVector vBz = FloatVector.fromArray(SPECIES, s.body, VBZ);
        FloatVector wBx = FloatVector.fromArray(SPECIES, s.body, WBX);
        FloatVector wBy = FloatVector.fromArray(SPECIES, s.body, WBY);
        FloatVector wBz = FloatVector.fromArray(SPECIES, s.body, WBZ);
        FloatVector invMassA = FloatVector.fromArray(SPECIES, p.invMassA, start);
        FloatVector invMassB = FloatVector.fromArray(SPECIES, p.invMassB, start);
        FloatVector ia00 = FloatVector.fromArray(SPECIES, p.invIA.m00, start);
        FloatVector ia01 = FloatVector.fromArray(SPECIES, p.invIA.m01, start);
        FloatVector ia02 = FloatVector.fromArray(SPECIES, p.invIA.m02, start);
        FloatVector ia11 = FloatVector.fromArray(SPECIES, p.invIA.m11, start);
        FloatVector ia12 = FloatVector.fromArray(SPECIES, p.invIA.m12, start);
        FloatVector ia22 = FloatVector.fromArray(SPECIES, p.invIA.m22, start);
        FloatVector ib00 = FloatVector.fromArray(SPECIES, p.invIB.m00, start);
        FloatVector ib01 = FloatVector.fromArray(SPECIES, p.invIB.m01, start);
        FloatVector ib02 = FloatVector.fromArray(SPECIES, p.invIB.m02, start);
        FloatVector ib11 = FloatVector.fromArray(SPECIES, p.invIB.m11, start);
        FloatVector ib12 = FloatVector.fromArray(SPECIES, p.invIB.m12, start);
        FloatVector ib22 = FloatVector.fromArray(SPECIES, p.invIB.m22, start);

        FloatVector aX = angularAX;
        FloatVector aY = angularAY;
        FloatVector aZ = angularAZ;
        FloatVector bX = angularBX;
        FloatVector bY = angularBY;
        FloatVector bZ = angularBZ;
        FloatVector px = linearX;
        FloatVector py = linearY;
        FloatVector pz = linearZ;
        wAx = wAx.sub(ia00.mul(aX).add(ia01.mul(aY).add(ia02.mul(aZ))));
        wAy = wAy.sub(ia01.mul(aX).add(ia11.mul(aY).add(ia12.mul(aZ))));
        wAz = wAz.sub(ia02.mul(aX).add(ia12.mul(aY).add(ia22.mul(aZ))));
        wBx = wBx.add(ib00.mul(bX).add(ib01.mul(bY).add(ib02.mul(bZ))));
        wBy = wBy.add(ib01.mul(bX).add(ib11.mul(bY).add(ib12.mul(bZ))));
        wBz = wBz.add(ib02.mul(bX).add(ib12.mul(bY).add(ib22.mul(bZ))));
        vAx = vAx.sub(invMassA.mul(px));
        vAy = vAy.sub(invMassA.mul(py));
        vAz = vAz.sub(invMassA.mul(pz));
        vBx = vBx.add(invMassB.mul(px));
        vBy = vBy.add(invMassB.mul(py));
        vBz = vBz.add(invMassB.mul(pz));

        vAx.intoArray(s.body, VAX);
        vAy.intoArray(s.body, VAY);
        vAz.intoArray(s.body, VAZ);
        wAx.intoArray(s.body, WAX);
        wAy.intoArray(s.body, WAY);
        wAz.intoArray(s.body, WAZ);
        vBx.intoArray(s.body, VBX);
        vBy.intoArray(s.body, VBY);
        vBz.intoArray(s.body, VBZ);
        wBx.intoArray(s.body, WBX);
        wBy.intoArray(s.body, WBY);
        wBz.intoArray(s.body, WBZ);
    }

    private static void gatherBodyStates(Color prepared, int start, Scratch s) {
        B3WorldPort.ContactConstraint[] constraints = prepared.constraints;
        int activeLanes = prepared.batchLaneCount(start);
        for (int lane = 0; lane < WIDTH; ++lane) {
            int index = start + lane;
            B3WorldPort.ContactConstraint constraint = lane < activeLanes && index < constraints.length
                    ? constraints[index]
                    : null;
            if (constraint == null) {
                clearBodyLane(s, lane);
                continue;
            }
            B3WorldPort.SolverState stateA = constraint.stateA;
            B3WorldPort.SolverState stateB = constraint.stateB;
            putState(s.body, VAX, VAY, VAZ, WAX, WAY, WAZ, lane, stateA);
            putState(s.body, VBX, VBY, VBZ, WBX, WBY, WBZ, lane, stateB);
            s.body[DPX + lane] = (stateB == null ? 0.0f : stateB.deltaPosition.x)
                    - (stateA == null ? 0.0f : stateA.deltaPosition.x);
            s.body[DPY + lane] = (stateB == null ? 0.0f : stateB.deltaPosition.y)
                    - (stateA == null ? 0.0f : stateA.deltaPosition.y);
            s.body[DPZ + lane] = (stateB == null ? 0.0f : stateB.deltaPosition.z)
                    - (stateA == null ? 0.0f : stateA.deltaPosition.z);
            putQuaternion(s.body, DQAX, DQAY, DQAZ, DQAS, lane, stateA);
            putQuaternion(s.body, DQBX, DQBY, DQBZ, DQBS, lane, stateB);
        }
    }

    private static void gatherBodyVelocitiesStates(Color prepared, int start, Scratch s) {
        B3WorldPort.ContactConstraint[] constraints = prepared.constraints;
        int activeLanes = prepared.batchLaneCount(start);
        for (int lane = 0; lane < WIDTH; ++lane) {
            int index = start + lane;
            B3WorldPort.ContactConstraint constraint = lane < activeLanes && index < constraints.length
                    ? constraints[index]
                    : null;
            if (constraint == null) {
                clearVelocityLane(s, lane);
                continue;
            }
            putState(s.body, VAX, VAY, VAZ, WAX, WAY, WAZ, lane, constraint.stateA);
            putState(s.body, VBX, VBY, VBZ, WBX, WBY, WBZ, lane, constraint.stateB);
        }
    }

    private static void clearVelocityLane(Scratch s, int lane) {
        s.body[VAX + lane] = s.body[VAY + lane] = s.body[VAZ + lane] = 0.0f;
        s.body[WAX + lane] = s.body[WAY + lane] = s.body[WAZ + lane] = 0.0f;
        s.body[VBX + lane] = s.body[VBY + lane] = s.body[VBZ + lane] = 0.0f;
        s.body[WBX + lane] = s.body[WBY + lane] = s.body[WBZ + lane] = 0.0f;
    }

    private static void clearBodyLane(Scratch s, int lane) {
        s.body[VAX + lane] = s.body[VAY + lane] = s.body[VAZ + lane] = 0.0f;
        s.body[WAX + lane] = s.body[WAY + lane] = s.body[WAZ + lane] = 0.0f;
        s.body[VBX + lane] = s.body[VBY + lane] = s.body[VBZ + lane] = 0.0f;
        s.body[WBX + lane] = s.body[WBY + lane] = s.body[WBZ + lane] = 0.0f;
        s.body[DPX + lane] = s.body[DPY + lane] = s.body[DPZ + lane] = 0.0f;
        s.body[DQAX + lane] = s.body[DQAY + lane] = s.body[DQAZ + lane] = 0.0f;
        s.body[DQAS + lane] = 1.0f;
        s.body[DQBX + lane] = s.body[DQBY + lane] = s.body[DQBZ + lane] = 0.0f;
        s.body[DQBS + lane] = 1.0f;
    }

    private static void gatherBodyStore(Color p, int start, Scratch s) {
        B3WorldPort.SolverBodyStore store = p.bodyStore;
        float[] body = s.body;
        int[] indexA = p.indexA;
        int[] indexB = p.indexB;
        float[] linearX = store.linearVelocityX;
        float[] linearY = store.linearVelocityY;
        float[] linearZ = store.linearVelocityZ;
        float[] angularX = store.angularVelocityX;
        float[] angularY = store.angularVelocityY;
        float[] angularZ = store.angularVelocityZ;
        float[] positionX = store.deltaPositionX;
        float[] positionY = store.deltaPositionY;
        float[] positionZ = store.deltaPositionZ;
        float[] rotationX = store.deltaRotationX;
        float[] rotationY = store.deltaRotationY;
        float[] rotationZ = store.deltaRotationZ;
        float[] rotationS = store.deltaRotationS;
        for (int lane = 0; lane < WIDTH; ++lane) {
            int slotA = indexA[start + lane];
            int slotB = indexB[start + lane];
            body[VAX + lane] = bodyGet(linearX, slotA);
            body[VAY + lane] = bodyGet(linearY, slotA);
            body[VAZ + lane] = bodyGet(linearZ, slotA);
            body[WAX + lane] = bodyGet(angularX, slotA);
            body[WAY + lane] = bodyGet(angularY, slotA);
            body[WAZ + lane] = bodyGet(angularZ, slotA);
            body[VBX + lane] = bodyGet(linearX, slotB);
            body[VBY + lane] = bodyGet(linearY, slotB);
            body[VBZ + lane] = bodyGet(linearZ, slotB);
            body[WBX + lane] = bodyGet(angularX, slotB);
            body[WBY + lane] = bodyGet(angularY, slotB);
            body[WBZ + lane] = bodyGet(angularZ, slotB);
            body[DPX + lane] = bodyGet(positionX, slotB) - bodyGet(positionX, slotA);
            body[DPY + lane] = bodyGet(positionY, slotB) - bodyGet(positionY, slotA);
            body[DPZ + lane] = bodyGet(positionZ, slotB) - bodyGet(positionZ, slotA);
            body[DQAX + lane] = bodyGet(rotationX, slotA);
            body[DQAY + lane] = bodyGet(rotationY, slotA);
            body[DQAZ + lane] = bodyGet(rotationZ, slotA);
            body[DQAS + lane] = bodyGet(rotationS, slotA);
            body[DQBX + lane] = bodyGet(rotationX, slotB);
            body[DQBY + lane] = bodyGet(rotationY, slotB);
            body[DQBZ + lane] = bodyGet(rotationZ, slotB);
            body[DQBS + lane] = bodyGet(rotationS, slotB);
        }
    }

    private static void gatherBodyVelocitiesStore(Color p, int start, Scratch s) {
        B3WorldPort.SolverBodyStore store = p.bodyStore;
        float[] body = s.body;
        int[] indexA = p.indexA;
        int[] indexB = p.indexB;
        float[] linearX = store.linearVelocityX;
        float[] linearY = store.linearVelocityY;
        float[] linearZ = store.linearVelocityZ;
        float[] angularX = store.angularVelocityX;
        float[] angularY = store.angularVelocityY;
        float[] angularZ = store.angularVelocityZ;
        for (int lane = 0; lane < WIDTH; ++lane) {
            int slotA = indexA[start + lane];
            int slotB = indexB[start + lane];
            body[VAX + lane] = bodyGet(linearX, slotA);
            body[VAY + lane] = bodyGet(linearY, slotA);
            body[VAZ + lane] = bodyGet(linearZ, slotA);
            body[WAX + lane] = bodyGet(angularX, slotA);
            body[WAY + lane] = bodyGet(angularY, slotA);
            body[WAZ + lane] = bodyGet(angularZ, slotA);
            body[VBX + lane] = bodyGet(linearX, slotB);
            body[VBY + lane] = bodyGet(linearY, slotB);
            body[VBZ + lane] = bodyGet(linearZ, slotB);
            body[WBX + lane] = bodyGet(angularX, slotB);
            body[WBY + lane] = bodyGet(angularY, slotB);
            body[WBZ + lane] = bodyGet(angularZ, slotB);
        }
    }

    private static void scatterBodyStates(Color prepared, int start, Scratch s,
            FloatVector vAx, FloatVector vAy, FloatVector vAz,
            FloatVector wAx, FloatVector wAy, FloatVector wAz,
            FloatVector vBx, FloatVector vBy, FloatVector vBz,
            FloatVector wBx, FloatVector wBy, FloatVector wBz) {
        vAx.intoArray(s.body, VAX);
        vAy.intoArray(s.body, VAY);
        vAz.intoArray(s.body, VAZ);
        wAx.intoArray(s.body, WAX);
        wAy.intoArray(s.body, WAY);
        wAz.intoArray(s.body, WAZ);
        vBx.intoArray(s.body, VBX);
        vBy.intoArray(s.body, VBY);
        vBz.intoArray(s.body, VBZ);
        wBx.intoArray(s.body, WBX);
        wBy.intoArray(s.body, WBY);
        wBz.intoArray(s.body, WBZ);
        int activeLanes = prepared.batchLaneCount(start);
        for (int lane = 0; lane < activeLanes; ++lane) {
            int index = start + lane;
            if (index >= prepared.constraints.length) {
                continue;
            }
            B3WorldPort.ContactConstraint constraint = prepared.constraints[index];
            if (constraint.stateA != null && constraint.bodyA.type == b3_dynamicBody) {
                constraint.stateA.linearVelocity.set(s.body[VAX + lane], s.body[VAY + lane],
                        s.body[VAZ + lane]);
                constraint.stateA.angularVelocity.set(s.body[WAX + lane], s.body[WAY + lane],
                        s.body[WAZ + lane]);
            }
            if (constraint.stateB != null && constraint.bodyB.type == b3_dynamicBody) {
                constraint.stateB.linearVelocity.set(s.body[VBX + lane], s.body[VBY + lane],
                        s.body[VBZ + lane]);
                constraint.stateB.angularVelocity.set(s.body[WBX + lane], s.body[WBY + lane],
                        s.body[WBZ + lane]);
            }
        }
    }

    private static void scatterBodyArrays(Color p, int start, Scratch s) {
        if (p.useBodyStore) {
            scatterBodyStoreArrays(p, start, s);
            return;
        }
        int activeLanes = p.batchLaneCount(start);
        for (int lane = 0; lane < activeLanes; ++lane) {
            int index = start + lane;
            if (index >= p.constraints.length) {
                continue;
            }
            B3WorldPort.ContactConstraint constraint = p.constraints[index];
            if (constraint.stateA != null && constraint.bodyA.type == b3_dynamicBody) {
                constraint.stateA.linearVelocity.set(s.body[VAX + lane], s.body[VAY + lane],
                        s.body[VAZ + lane]);
                constraint.stateA.angularVelocity.set(s.body[WAX + lane], s.body[WAY + lane],
                        s.body[WAZ + lane]);
            }
            if (constraint.stateB != null && constraint.bodyB.type == b3_dynamicBody) {
                constraint.stateB.linearVelocity.set(s.body[VBX + lane], s.body[VBY + lane],
                        s.body[VBZ + lane]);
                constraint.stateB.angularVelocity.set(s.body[WBX + lane], s.body[WBY + lane],
                        s.body[WBZ + lane]);
            }
        }
    }

    private static void scatterBodyStore(Color p, int start, Scratch s,
            FloatVector vAx, FloatVector vAy, FloatVector vAz,
            FloatVector wAx, FloatVector wAy, FloatVector wAz,
            FloatVector vBx, FloatVector vBy, FloatVector vBz,
            FloatVector wBx, FloatVector wBy, FloatVector wBz) {
        vAx.intoArray(s.body, VAX);
        vAy.intoArray(s.body, VAY);
        vAz.intoArray(s.body, VAZ);
        wAx.intoArray(s.body, WAX);
        wAy.intoArray(s.body, WAY);
        wAz.intoArray(s.body, WAZ);
        vBx.intoArray(s.body, VBX);
        vBy.intoArray(s.body, VBY);
        vBz.intoArray(s.body, VBZ);
        wBx.intoArray(s.body, WBX);
        wBy.intoArray(s.body, WBY);
        wBz.intoArray(s.body, WBZ);
        scatterBodyStoreArrays(p, start, s);
    }

    private static void scatterBodyStoreArrays(Color p, int start, Scratch s) {
        B3WorldPort.SolverBodyStore store = p.bodyStore;
        float[] body = s.body;
        int[] indexA = p.indexA;
        int[] indexB = p.indexB;
        float[] linearX = store.linearVelocityX;
        float[] linearY = store.linearVelocityY;
        float[] linearZ = store.linearVelocityZ;
        float[] angularX = store.angularVelocityX;
        float[] angularY = store.angularVelocityY;
        float[] angularZ = store.angularVelocityZ;
        for (int lane = 0; lane < WIDTH; ++lane) {
            int slotA = indexA[start + lane];
            if ((p.writeMask[start + lane] & 1) != 0) {
                bodyPut(linearX, slotA, body[VAX + lane]);
                bodyPut(linearY, slotA, body[VAY + lane]);
                bodyPut(linearZ, slotA, body[VAZ + lane]);
                bodyPut(angularX, slotA, body[WAX + lane]);
                bodyPut(angularY, slotA, body[WAY + lane]);
                bodyPut(angularZ, slotA, body[WAZ + lane]);
            }
            int slotB = indexB[start + lane];
            if ((p.writeMask[start + lane] & 2) != 0) {
                bodyPut(linearX, slotB, body[VBX + lane]);
                bodyPut(linearY, slotB, body[VBY + lane]);
                bodyPut(linearZ, slotB, body[VBZ + lane]);
                bodyPut(angularX, slotB, body[WBX + lane]);
                bodyPut(angularY, slotB, body[WBY + lane]);
                bodyPut(angularZ, slotB, body[WBZ + lane]);
            }
        }
    }

    private static void putState(float[] body, int vx, int vy, int vz, int wx, int wy, int wz,
            int lane, B3WorldPort.SolverState state) {
        body[vx + lane] = state == null ? 0.0f : state.linearVelocity.x;
        body[vy + lane] = state == null ? 0.0f : state.linearVelocity.y;
        body[vz + lane] = state == null ? 0.0f : state.linearVelocity.z;
        body[wx + lane] = state == null ? 0.0f : state.angularVelocity.x;
        body[wy + lane] = state == null ? 0.0f : state.angularVelocity.y;
        body[wz + lane] = state == null ? 0.0f : state.angularVelocity.z;
    }

    private static void putQuaternion(float[] body, int x, int y, int z, int w, int lane,
            B3WorldPort.SolverState state) {
        if (state == null) {
            body[x + lane] = body[y + lane] = body[z + lane] = 0.0f;
            body[w + lane] = 1.0f;
        } else {
            body[x + lane] = state.deltaRotation.v.x;
            body[y + lane] = state.deltaRotation.v.y;
            body[z + lane] = state.deltaRotation.v.z;
            body[w + lane] = state.deltaRotation.s;
        }
    }

    private static final class Color {
        B3WorldPort.ContactConstraint[] constraints = new B3WorldPort.ContactConstraint[0];
        B3WorldPort.ContactConstraint[] orderScratch = new B3WorldPort.ContactConstraint[0];
        int[] bucketStarts = new int[0];
        int count;
        int base;
        int manifoldSlots;
        B3WorldPort.SolverBodyStore bodyStore;
        boolean useBodyStore;
        boolean anyWide;
        final boolean current = true;
        int[] indexA = new int[0];
        int[] indexB = new int[0];
        int[] manifoldStarts = new int[0];
        int[] manifoldCounts = new int[0];
        byte[] batchLanes = new byte[0];
        byte[] writeMask = new byte[0];
        byte[] maxPointCount = new byte[0];
        float[] invMassA = new float[0];
        float[] invMassB = new float[0];
        float[] biasRate = new float[0];
        float[] softMass = new float[0];
        float[] impulseScale = new float[0];
        float[] friction = new float[0];
        float[] rollingResistance = new float[0];
        float[] restitution = new float[0];
        float[] tangentVelocity1 = new float[0];
        float[] tangentVelocity2 = new float[0];
        float[] twistMass = new float[0];
        float[] twistImpulse = new float[0];
        float[] frictionImpulse1 = new float[0];
        float[] frictionImpulse2 = new float[0];
        float[] active = new float[0];
        final Vec3Soa normal = new Vec3Soa();
        final Vec3Soa tangent1 = new Vec3Soa();
        final Vec3Soa tangent2 = new Vec3Soa();
        final Vec3Soa centerA = new Vec3Soa();
        final Vec3Soa centerB = new Vec3Soa();
        final Vec3Soa rollingImpulse = new Vec3Soa();
        final Sym3Soa invIA = new Sym3Soa();
        final Sym3Soa invIB = new Sym3Soa();
        final Sym3Soa rollingMass = new Sym3Soa();
        final Sym2Soa tangentMass = new Sym2Soa();
        final PointSoa[] points = { new PointSoa(), new PointSoa(), new PointSoa(), new PointSoa() };

        void begin(B3WorldPort.SolverBodyStore store, boolean useStore,
                B3WorldPort.ContactConstraint[] rootSource, boolean meshStream, int streamCount) {
            bodyStore = store;
            useBodyStore = useStore;
            count = streamCount;
            manifoldSlots = 0;
            anyWide = count > 0;
            if (!anyWide) {
                return;
            }
            int capacity = (count + WIDTH - 1) & -WIDTH;
            if (constraints.length < capacity) {
                constraints = new B3WorldPort.ContactConstraint[capacity];
            }
            // Keep each stream stable. Convex-only colors need no partition or sort.
            int maxManifolds = 0;
            if (!meshStream && count == rootSource.length) {
                System.arraycopy(rootSource, 0, constraints, 0, count);
            } else {
                int index = 0;
                for (B3WorldPort.ContactConstraint constraint : rootSource) {
                    if (constraint.meshContact == meshStream) {
                        constraints[index++] = constraint;
                        maxManifolds = Math.max(maxManifolds, constraint.sourceManifolds.length);
                    }
                }
            }
            if (meshStream && count > 1 && maxManifolds > 1) {
                if (bucketStarts.length <= maxManifolds) {
                    bucketStarts = new int[maxManifolds + 1];
                }
                Arrays.fill(bucketStarts, 0, maxManifolds + 1, 0);
                for (int i = 0; i < count; i++) {
                    bucketStarts[constraints[i].sourceManifolds.length]++;
                }
                int offset = 0;
                for (int k = maxManifolds; k >= 0; k--) {
                    int n = bucketStarts[k];
                    bucketStarts[k] = offset;
                    offset += n;
                }
                if (orderScratch.length < capacity) {
                    orderScratch = new B3WorldPort.ContactConstraint[capacity];
                }
                for (int i = 0; i < count; i++) {
                    B3WorldPort.ContactConstraint c = constraints[i];
                    orderScratch[bucketStarts[c.sourceManifolds.length]++] = c;
                }
                B3WorldPort.ContactConstraint[] swap = constraints;
                constraints = orderScratch;
                orderScratch = swap;
            }
            B3WorldPort.ContactConstraint[] source = constraints;
            int size = capacity;
            if (indexA.length < size) {
                indexA = Arrays.copyOf(indexA, size);
                indexB = Arrays.copyOf(indexB, size);
                manifoldStarts = Arrays.copyOf(manifoldStarts, size);
                manifoldCounts = Arrays.copyOf(manifoldCounts, size);
                batchLanes = Arrays.copyOf(batchLanes, size);
                writeMask = Arrays.copyOf(writeMask, size);
            }
            invMassA = grow(invMassA, size);
            invMassB = grow(invMassB, size);
            biasRate = grow(biasRate, size);
            softMass = grow(softMass, size);
            impulseScale = grow(impulseScale, size);
            friction = grow(friction, size);
            rollingResistance = grow(rollingResistance, size);
            restitution = grow(restitution, size);
            invIA.ensureCapacity(size);
            invIB.ensureCapacity(size);
            rollingMass.ensureCapacity(size);
            boolean needsPreparation = false;
            for (int start = 0; start < count; start += WIDTH) {
                int lanes = Math.min(WIDTH, count - start);
                int count = 0;
                for (int lane = 0; lane < lanes; lane++) {
                    needsPreparation |= !source[start + lane].directWide;
                    if (!source[start + lane].wide) {
                        throw new IllegalStateException("mixed overflow graph color");
                    }
                    count = Math.max(count, source[start + lane].sourceManifolds.length);
                }
                batchLanes[start] = (byte) lanes;
                manifoldStarts[start] = manifoldSlots;
                manifoldCounts[start] = count;
                manifoldSlots = Math.addExact(manifoldSlots, Math.multiplyExact(WIDTH, count));
            }
            ensureManifoldCapacity(manifoldSlots);
            for (int start = 0; start < count; start += WIDTH) {
                for (int m = 0; m < manifoldCounts[start]; m++) {
                    int offset = manifoldStarts[start] + WIDTH * m;
                    int count = 0;
                    for (int lane = 0; lane < batchLaneCount(start); lane++) {
                        b3Manifold[] manifolds = source[start + lane].sourceManifolds;
                        if (m < manifolds.length) {
                            count = Math.max(count, manifolds[m].pointCount);
                        }
                    }
                    maxPointCount[offset] = (byte) count;
                }
            }
            if (needsPreparation) {
                prepareRange(0, count);
            }
        }

        private void ensureManifoldCapacity(int size) {
            if (maxPointCount.length < size) {
                maxPointCount = Arrays.copyOf(maxPointCount, size);
            }
            tangentVelocity1 = grow(tangentVelocity1, size);
            tangentVelocity2 = grow(tangentVelocity2, size);
            twistMass = grow(twistMass, size);
            twistImpulse = grow(twistImpulse, size);
            frictionImpulse1 = grow(frictionImpulse1, size);
            frictionImpulse2 = grow(frictionImpulse2, size);
            active = grow(active, size);
            normal.ensureCapacity(size);
            tangent1.ensureCapacity(size);
            tangent2.ensureCapacity(size);
            centerA.ensureCapacity(size);
            centerB.ensureCapacity(size);
            rollingImpulse.ensureCapacity(size);
            tangentMass.ensureCapacity(size);
            for (PointSoa point : points) {
                point.ensureCapacity(size);
            }
        }

        private static float[] grow(float[] values, int capacity) {
            return values.length < capacity ? Arrays.copyOf(values, capacity) : values;
        }

        int batchLaneCount(int start) {
            return batchLanes[start] & 255;
        }

        void prepareRange(int start, int end) {
            if (!VECTOR_WIDE_ENABLED || !anyWide) {
                return;
            }
            while (start < end) {
                int lanes = batchLaneCount(start);
                int count = manifoldCounts[start];
                for (int lane = 0; lane < WIDTH; lane++) {
                    int index = start + lane;
                    if (lane < lanes) {
                        prepareBody(index, constraints[index]);
                    } else {
                        indexA[index] = indexB[index] = 0;
                        writeMask[index] = 0;
                        invMassA[index] = invMassB[index] = 0;
                        biasRate[index] = softMass[index] = impulseScale[index] = 0;
                        friction[index] = rollingResistance[index] = restitution[index] = 0;
                        invIA.clear(index);
                        invIB.clear(index);
                        rollingMass.clear(index);
                    }
                }
                for (int m = 0; m < count; m++) {
                    int offset = manifoldStarts[start] + m * WIDTH;
                    for (int lane = 0; lane < WIDTH; lane++) {
                        int slot = offset + lane;
                        B3WorldPort.ContactConstraint c = lane < lanes ? constraints[start + lane] : null;
                        if (c == null || m >= c.sourceManifolds.length) {
                            clearManifold(slot);
                        } else {
                            prepareManifold(slot, c, c.sourceManifolds[m], maxPointCount[offset] & 255);
                        }
                    }
                }
                start += WIDTH;
            }
        }

        private void prepareBody(int index, B3WorldPort.ContactConstraint c) {
            indexA[index] = c.stateA == null ? 0 : c.bodyA.index + 1;
            indexB[index] = c.stateB == null ? 0 : c.bodyB.index + 1;
            writeMask[index] = (byte) ((c.stateA != null && c.bodyA.type == b3_dynamicBody ? 1 : 0)
                    | (c.stateB != null && c.bodyB.type == b3_dynamicBody ? 2 : 0));
            invMassA[index] = c.invMassA;
            invMassB[index] = c.invMassB;
            invIA.set(index, c.invIA);
            invIB.set(index, c.invIB);
            biasRate[index] = c.softness.biasRate;
            softMass[index] = c.softness.massScale;
            impulseScale[index] = c.softness.impulseScale;
            friction[index] = c.friction;
            rollingResistance[index] = c.rollingResistance;
            restitution[index] = c.restitution;
            invertMatrixSum(rollingMass, index, c.invIA, c.invIB);
        }

        private void clearManifold(int index) {
            active[index] = 0;
            normal.clear(index);
            tangent1.clear(index);
            tangent2.clear(index);
            centerA.clear(index);
            centerB.clear(index);
            rollingImpulse.clear(index);
            tangentMass.clear(index);
            tangentVelocity1[index] = tangentVelocity2[index] = twistMass[index] = twistImpulse[index] = 0;
            frictionImpulse1[index] = frictionImpulse2[index] = 0;
            for (PointSoa point : points) {
                point.set(index, null);
            }
        }

        private void prepareManifold(int index, B3WorldPort.ContactConstraint constraint, b3Manifold manifold,
                int batchPointCount) {
            active[index] = 1;
            B3WorldPort.SolverState stateA = constraint.stateA;
            B3WorldPort.SolverState stateB = constraint.stateB;
            b3Matrix3 matrixA = constraint.invIA;
            b3Matrix3 matrixB = constraint.invIB;
            float mA = constraint.invMassA;
            float mB = constraint.invMassB;
            float warmStartScale = constraint.warmStartScale;
            float nx = manifold.normal.x;
            float ny = manifold.normal.y;
            float nz = manifold.normal.z;
            normal.x[index] = nx;
            normal.y[index] = ny;
            normal.z[index] = nz;
            float t1x;
            float t1y;
            float t1z;
            if (nx < -0.5f || 0.5f < nx) {
                t1x = ny;
                t1y = -nx;
                t1z = 0.0f;
            } else {
                t1x = 0.0f;
                t1y = nz;
                t1z = -ny;
            }
            float tangentLengthSquared = t1x * t1x + t1y * t1y + t1z * t1z;
            if (tangentLengthSquared > 1000.0f * Float.MIN_NORMAL) {
                float scale = 1.0f / (float) Math.sqrt(tangentLengthSquared);
                t1x *= scale;
                t1y *= scale;
                t1z *= scale;
            } else {
                t1x = t1y = t1z = 0.0f;
            }
            float t2x = t1y * nz - t1z * ny;
            float t2y = t1z * nx - t1x * nz;
            float t2z = t1x * ny - t1y * nx;
            tangent1.x[index] = t1x;
            tangent1.y[index] = t1y;
            tangent1.z[index] = t1z;
            tangent2.x[index] = t2x;
            tangent2.y[index] = t2y;
            tangent2.z[index] = t2z;
            b3Vec3 tangentVelocity = constraint.sourceTangentVelocity;
            tangentVelocity1[index] = tangentVelocity.x * t1x + tangentVelocity.y * t1y
                    + tangentVelocity.z * t1z;
            tangentVelocity2[index] = tangentVelocity.x * t2x + tangentVelocity.y * t2y
                    + tangentVelocity.z * t2z;

            float vAx = stateA == null ? 0.0f : stateA.linearVelocity.x;
            float vAy = stateA == null ? 0.0f : stateA.linearVelocity.y;
            float vAz = stateA == null ? 0.0f : stateA.linearVelocity.z;
            float wAx = stateA == null ? 0.0f : stateA.angularVelocity.x;
            float wAy = stateA == null ? 0.0f : stateA.angularVelocity.y;
            float wAz = stateA == null ? 0.0f : stateA.angularVelocity.z;
            float vBx = stateB == null ? 0.0f : stateB.linearVelocity.x;
            float vBy = stateB == null ? 0.0f : stateB.linearVelocity.y;
            float vBz = stateB == null ? 0.0f : stateB.linearVelocity.z;
            float wBx = stateB == null ? 0.0f : stateB.angularVelocity.x;
            float wBy = stateB == null ? 0.0f : stateB.angularVelocity.y;
            float wBz = stateB == null ? 0.0f : stateB.angularVelocity.z;
            float centerAx = 0.0f;
            float centerAy = 0.0f;
            float centerAz = 0.0f;
            float centerBx = 0.0f;
            float centerBy = 0.0f;
            float centerBz = 0.0f;
            float totalWeight = 0.0f;
            float invTau = 1.0f / (4.0f * B3.B3_LINEAR_SLOP());

            for (int pointIndex = 0; pointIndex < manifold.pointCount; ++pointIndex) {
                b3ManifoldPoint source = manifold.points[pointIndex];
                PointSoa point = points[pointIndex];
                point.refs[index] = null;
                float rAx = source.anchorA.x;
                float rAy = source.anchorA.y;
                float rAz = source.anchorA.z;
                float rBx = source.anchorB.x;
                float rBy = source.anchorB.y;
                float rBz = source.anchorB.z;
                point.rA.x[index] = rAx;
                point.rA.y[index] = rAy;
                point.rA.z[index] = rAz;
                point.rB.x[index] = rBx;
                point.rB.y[index] = rBy;
                point.rB.z[index] = rBz;
                float separation = source.separation;
                point.baseSeparation[index] = constraint.solverSeparation(separation)
                        - ((rBx - rAx) * nx + (rBy - rAy) * ny + (rBz - rAz) * nz);
                point.normalImpulse[index] = warmStartScale * source.normalImpulse;
                point.totalNormalImpulse[index] = 0.0f;
                point.restitutionImpulse[index] = 0.0f;

                float rnAx = rAy * nz - rAz * ny;
                float rnAy = rAz * nx - rAx * nz;
                float rnAz = rAx * ny - rAy * nx;
                float rnBx = rBy * nz - rBz * ny;
                float rnBy = rBz * nx - rBx * nz;
                float rnBz = rBx * ny - rBy * nx;
                float kNormal = mA + mB + quadratic(matrixA, rnAx, rnAy, rnAz)
                        + quadratic(matrixB, rnBx, rnBy, rnBz);
                point.normalMass[index] = kNormal > 0.0f ? 1.0f / kNormal : 0.0f;
                if (constraint.restitution == 0 && !constraint.enableHitEvents) {
                    point.relativeVelocity[index] = 0;
                } else {
                    float vrAx = vAx + (wAy * rAz - wAz * rAy);
                    float vrAy = vAy + (wAz * rAx - wAx * rAz);
                    float vrAz = vAz + (wAx * rAy - wAy * rAx);
                    float vrBx = vBx + (wBy * rBz - wBz * rBy);
                    float vrBy = vBy + (wBz * rBx - wBx * rBz);
                    float vrBz = vBz + (wBx * rBy - wBy * rBx);
                    point.relativeVelocity[index] = nx * (vrBx - vrAx) + ny * (vrBy - vrAy)
                            + nz * (vrBz - vrAz);
                }
                float weight = Math.max(1.0e-10f, Math.min(1.0f, 2.0f - separation * invTau));
                centerAx += weight * rAx;
                centerAy += weight * rAy;
                centerAz += weight * rAz;
                centerBx += weight * rBx;
                centerBy += weight * rBy;
                centerBz += weight * rBz;
                totalWeight += weight;
            }
            // Only fields consumed by this batch need clearing. If a later step grows the batch
            // point count, every newly visible lane is written or cleared before its first read.
            for (int pointIndex = manifold.pointCount; pointIndex < batchPointCount; ++pointIndex) {
                points[pointIndex].set(index, null);
            }

            float invWeight = 1.0f / totalWeight;
            centerAx *= invWeight;
            centerAy *= invWeight;
            centerAz *= invWeight;
            centerBx *= invWeight;
            centerBy *= invWeight;
            centerBz *= invWeight;
            centerA.x[index] = centerAx;
            centerA.y[index] = centerAy;
            centerA.z[index] = centerAz;
            centerB.x[index] = centerBx;
            centerB.y[index] = centerBy;
            centerB.z[index] = centerBz;
            for (int pointIndex = 0; pointIndex < manifold.pointCount; ++pointIndex) {
                PointSoa point = points[pointIndex];
                float dx = point.rA.x[index] - centerAx;
                float dy = point.rA.y[index] - centerAy;
                float dz = point.rA.z[index] - centerAz;
                point.leverArm[index] = (float) Math.sqrt(dx * dx + dy * dy + dz * dz);
            }

            float rtA1x = centerAy * t1z - centerAz * t1y;
            float rtA1y = centerAz * t1x - centerAx * t1z;
            float rtA1z = centerAx * t1y - centerAy * t1x;
            float rtA2x = centerAy * t2z - centerAz * t2y;
            float rtA2y = centerAz * t2x - centerAx * t2z;
            float rtA2z = centerAx * t2y - centerAy * t2x;
            float rtB1x = centerBy * t1z - centerBz * t1y;
            float rtB1y = centerBz * t1x - centerBx * t1z;
            float rtB1z = centerBx * t1y - centerBy * t1x;
            float rtB2x = centerBy * t2z - centerBz * t2y;
            float rtB2y = centerBz * t2x - centerBx * t2z;
            float rtB2z = centerBx * t2y - centerBy * t2x;
            float k11 = mA + mB + quadratic(matrixA, rtA1x, rtA1y, rtA1z)
                    + quadratic(matrixB, rtB1x, rtB1y, rtB1z);
            float k22 = mA + mB + quadratic(matrixA, rtA2x, rtA2y, rtA2z)
                    + quadratic(matrixB, rtB2x, rtB2y, rtB2z);
            float k12 = bilinear(matrixA, rtA1x, rtA1y, rtA1z, rtA2x, rtA2y, rtA2z)
                    + bilinear(matrixB, rtB1x, rtB1y, rtB1z, rtB2x, rtB2y, rtB2z);
            float tangentDet = k11 * k22 - k12 * k12;
            if (Math.abs(tangentDet) > 1000.0f * Float.MIN_NORMAL) {
                float invDet = 1.0f / tangentDet;
                tangentMass.m00[index] = invDet * k22;
                tangentMass.m01[index] = -invDet * k12;
                tangentMass.m11[index] = invDet * k11;
            } else {
                tangentMass.clear(index);
            }
            b3Vec3 oldFriction = manifold.frictionImpulse;
            frictionImpulse1[index] = warmStartScale * (oldFriction.x * t1x + oldFriction.y * t1y
                    + oldFriction.z * t1z);
            frictionImpulse2[index] = warmStartScale * (oldFriction.x * t2x + oldFriction.y * t2y
                    + oldFriction.z * t2z);

            float twistK = quadraticSum(matrixA, matrixB, nx, ny, nz);
            twistMass[index] = twistK > 0.0f ? 1.0f / twistK : 0.0f;
            twistImpulse[index] = warmStartScale * manifold.twistImpulse;
            rollingImpulse.x[index] = constraint.rollingResistance > 0
                    ? warmStartScale * manifold.rollingImpulse.x
                    : 0;
            rollingImpulse.y[index] = constraint.rollingResistance > 0
                    ? warmStartScale * manifold.rollingImpulse.y
                    : 0;
            rollingImpulse.z[index] = constraint.rollingResistance > 0
                    ? warmStartScale * manifold.rollingImpulse.z
                    : 0;

        }

        private float quadratic(b3Matrix3 matrix, float x, float y, float z) {
            float mx = current ? matrix.cx.x * x + (matrix.cx.y * y + matrix.cx.z * z)
                    : matrix.cx.x * x + matrix.cy.x * y + matrix.cz.x * z;
            float my = current ? matrix.cx.y * x + (matrix.cy.y * y + matrix.cy.z * z)
                    : matrix.cx.y * x + matrix.cy.y * y + matrix.cz.y * z;
            float mz = current ? matrix.cx.z * x + (matrix.cy.z * y + matrix.cz.z * z)
                    : matrix.cx.z * x + matrix.cy.z * y + matrix.cz.z * z;
            return x * mx + y * my + z * mz;
        }

        private float bilinear(b3Matrix3 matrix, float x, float y, float z,
                float u, float v, float w) {
            float mx = current ? matrix.cx.x * u + (matrix.cx.y * v + matrix.cx.z * w)
                    : matrix.cx.x * u + matrix.cy.x * v + matrix.cz.x * w;
            float my = current ? matrix.cx.y * u + (matrix.cy.y * v + matrix.cy.z * w)
                    : matrix.cx.y * u + matrix.cy.y * v + matrix.cz.y * w;
            float mz = current ? matrix.cx.z * u + (matrix.cy.z * v + matrix.cz.z * w)
                    : matrix.cx.z * u + matrix.cy.z * v + matrix.cz.z * w;
            return x * mx + y * my + z * mz;
        }

        private float quadraticSum(b3Matrix3 a, b3Matrix3 b, float x, float y, float z) {
            if (current) {
                float mx = (a.cx.x + b.cx.x) * x + ((a.cx.y + b.cx.y) * y + (a.cx.z + b.cx.z) * z);
                float my = (a.cx.y + b.cx.y) * x + ((a.cy.y + b.cy.y) * y + (a.cy.z + b.cy.z) * z);
                float mz = (a.cx.z + b.cx.z) * x + ((a.cy.z + b.cy.z) * y + (a.cz.z + b.cz.z) * z);
                return x * mx + y * my + z * mz;
            }
            float mx = (a.cx.x + b.cx.x) * x + (a.cy.x + b.cy.x) * y + (a.cz.x + b.cz.x) * z;
            float my = (a.cx.y + b.cx.y) * x + (a.cy.y + b.cy.y) * y + (a.cz.y + b.cz.y) * z;
            float mz = (a.cx.z + b.cx.z) * x + (a.cy.z + b.cy.z) * y + (a.cz.z + b.cz.z) * z;
            return x * mx + y * my + z * mz;
        }

        private void invertMatrixSum(Sym3Soa out, int index, b3Matrix3 a, b3Matrix3 b) {
            if (current) {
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
                out.m00[index] = inv * cxx;
                out.m01[index] = inv * cxy;
                out.m02[index] = inv * cxz;
                out.m11[index] = inv * cyy;
                out.m12[index] = inv * cyz;
                out.m22[index] = inv * czz;
                return;
            }
            float x0 = a.cx.x + b.cx.x;
            float x1 = a.cx.y + b.cx.y;
            float x2 = a.cx.z + b.cx.z;
            float y0 = a.cy.x + b.cy.x;
            float y1 = a.cy.y + b.cy.y;
            float y2 = a.cy.z + b.cy.z;
            float z0 = a.cz.x + b.cz.x;
            float z1 = a.cz.y + b.cz.y;
            float z2 = a.cz.z + b.cz.z;
            float c0x = y1 * z2 - y2 * z1;
            float c0y = y2 * z0 - y0 * z2;
            float c0z = y0 * z1 - y1 * z0;
            float c1x = z1 * x2 - z2 * x1;
            float c1y = z2 * x0 - z0 * x2;
            float c1z = z0 * x1 - z1 * x0;
            float c2x = x1 * y2 - x2 * y1;
            float c2y = x2 * y0 - x0 * y2;
            float c2z = x0 * y1 - x1 * y0;
            float det = x0 * c0x + x1 * c0y + x2 * c0z;
            if (Math.abs(det) > 1000.0f * Float.MIN_NORMAL) {
                float invDet = 1.0f / det;
                // b3InvertMatrix transposes the three scaled cofactor columns.
                out.m00[index] = invDet * c0x;
                out.m01[index] = invDet * c1x;
                out.m02[index] = invDet * c2x;
                out.m11[index] = invDet * c1y;
                out.m12[index] = invDet * c2y;
                out.m22[index] = invDet * c2z;
            } else {
                out.clear(index);
            }
        }
    }

    private static final class Vec3Soa {
        float[] x = new float[0];
        float[] y = new float[0];
        float[] z = new float[0];

        void ensureCapacity(int size) {
            if (x.length >= size) {
                return;
            }
            x = Arrays.copyOf(x, size);
            y = Arrays.copyOf(y, size);
            z = Arrays.copyOf(z, size);
        }

        void set(int index, b3Vec3 value) {
            x[index] = value.x;
            y[index] = value.y;
            z[index] = value.z;
        }

        void clear(int index) {
            x[index] = y[index] = z[index] = 0.0f;
        }
    }

    private static final class Sym3Soa {
        float[] m00 = new float[0];
        float[] m01 = new float[0];
        float[] m02 = new float[0];
        float[] m11 = new float[0];
        float[] m12 = new float[0];
        float[] m22 = new float[0];

        void ensureCapacity(int size) {
            if (m00.length >= size) {
                return;
            }
            m00 = Arrays.copyOf(m00, size);
            m01 = Arrays.copyOf(m01, size);
            m02 = Arrays.copyOf(m02, size);
            m11 = Arrays.copyOf(m11, size);
            m12 = Arrays.copyOf(m12, size);
            m22 = Arrays.copyOf(m22, size);
        }

        void set(int index, b3Matrix3 matrix) {
            m00[index] = matrix.cx.x;
            m01[index] = matrix.cx.y;
            m02[index] = matrix.cx.z;
            m11[index] = matrix.cy.y;
            m12[index] = matrix.cy.z;
            m22[index] = matrix.cz.z;
        }

        void clear(int index) {
            m00[index] = m01[index] = m02[index] = m11[index] = m12[index] = m22[index] = 0.0f;
        }
    }

    private static final class Sym2Soa {
        float[] m00 = new float[0];
        float[] m01 = new float[0];
        float[] m11 = new float[0];

        void ensureCapacity(int size) {
            if (m00.length >= size) {
                return;
            }
            m00 = Arrays.copyOf(m00, size);
            m01 = Arrays.copyOf(m01, size);
            m11 = Arrays.copyOf(m11, size);
        }

        void set(int index, b3Matrix2 matrix) {
            m00[index] = matrix.cx.x;
            m01[index] = matrix.cx.y;
            m11[index] = matrix.cy.y;
        }

        void clear(int index) {
            m00[index] = m01[index] = m11[index] = 0.0f;
        }
    }

    private static final class PointSoa {
        B3WorldPort.ConstraintPoint[] refs = new B3WorldPort.ConstraintPoint[0];
        final Vec3Soa rA = new Vec3Soa();
        final Vec3Soa rB = new Vec3Soa();
        float[] baseSeparation = new float[0];
        float[] normalMass = new float[0];
        float[] normalImpulse = new float[0];
        float[] totalNormalImpulse = new float[0];
        float[] relativeVelocity = new float[0];
        float[] leverArm = new float[0];
        float[] restitutionImpulse = new float[0];

        void ensureCapacity(int size) {
            if (refs.length >= size) {
                return;
            }
            refs = Arrays.copyOf(refs, size);
            rA.ensureCapacity(size);
            rB.ensureCapacity(size);
            baseSeparation = Arrays.copyOf(baseSeparation, size);
            normalMass = Arrays.copyOf(normalMass, size);
            normalImpulse = Arrays.copyOf(normalImpulse, size);
            totalNormalImpulse = Arrays.copyOf(totalNormalImpulse, size);
            relativeVelocity = Arrays.copyOf(relativeVelocity, size);
            leverArm = Arrays.copyOf(leverArm, size);
            restitutionImpulse = Arrays.copyOf(restitutionImpulse, size);
        }

        void set(int index, B3WorldPort.ConstraintPoint point) {
            refs[index] = point;
            restitutionImpulse[index] = 0;
            if (point == null) {
                rA.clear(index);
                rB.clear(index);
                baseSeparation[index] = normalMass[index] = normalImpulse[index] = 0.0f;
                totalNormalImpulse[index] = relativeVelocity[index] = leverArm[index] = 0.0f;
            } else {
                rA.set(index, point.rA);
                rB.set(index, point.rB);
                baseSeparation[index] = point.baseSeparation;
                normalMass[index] = point.normalMass;
                normalImpulse[index] = point.normalImpulse;
                totalNormalImpulse[index] = point.totalNormalImpulse;
                relativeVelocity[index] = point.relativeVelocity;
                leverArm[index] = point.leverArm;
            }
        }
    }

    private static final class Scratch {
        final float[] body = new float[BODY_SCRATCH_SIZE];
        // Per-manifold sums carried between the bounded relaxation kernels.
        final float[] normalImpulses = new float[3 * WIDTH];
        final float[] separation = new float[MAX_POINTS * WIDTH];
    }

}
