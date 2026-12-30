package org.ngengine.box3d4j;

import static jdk.incubator.vector.VectorOperators.GT;

import java.lang.reflect.Field;
import jdk.incubator.vector.FloatVector;
import jdk.incubator.vector.VectorMask;
import jdk.incubator.vector.VectorSpecies;
import sun.misc.Unsafe;

/**
 * Java 26 Vector API backend. Independent graph-color contacts are solved together using the
 * native species selected for the target: four lanes on SSE2/NEON and eight lanes on AVX2.
 * Wide constraint data is transposed once per step into recyclable structure-of-arrays storage
 * and reused by every substep. Body state may come either from the allocation-free persistent
 * store or directly from the ordinary solver states; mixed graphs therefore keep their
 * convex-contact SIMD path just like upstream Box3D.
 */
public final class B3SimdSolver extends B3ScalarSolver {
    // Upstream batches four contacts for SSE2 and NEON. Native AVX2 benefits from eight lanes,
    // while emulated 256-bit vectors are dramatically slower on Apple Silicon. Auto therefore
    // widens only on x86 when the preferred hardware species is at least 256 bits.
    private static final String VECTOR_BITS_SETTING = System.getProperty(
            "box3d4j.simd.vectorBits", "auto").trim().toLowerCase();
    // Keep Vector API loads and constant construction at their arithmetic call sites.
    // Project wrappers and cached vector objects can prevent C2 from eliminating
    // boxing in these large kernels, especially across loop-carried vector values.
    private static final VectorSpecies<Float> SPECIES = selectVectorSpecies();
    private static final int WIDTH = SPECIES.length();
    private static final Unsafe UNSAFE = findUnsafe();
    private static final boolean UNSAFE_BODY_ACCESS = UNSAFE != null && Boolean.parseBoolean(
            System.getProperty("box3d4j.simd.unsafeBodyAccess", "false"));
    private static final long FLOAT_ARRAY_BASE = Unsafe.ARRAY_FLOAT_BASE_OFFSET;
    private static final long FLOAT_ARRAY_SCALE = Unsafe.ARRAY_FLOAT_INDEX_SCALE;
    private static final String VECTOR_WIDE_SETTING = System.getProperty(
            "box3d4j.simd.vectorWide", System.getProperty("box3d4j.simd.vectorNormal", "auto"))
            .trim().toLowerCase();
    private static final boolean VECTOR_WIDE_ENABLED = vectorWideEnabled();

    @Override
    public String id() {
        return "simd";
    }

    @Override
    public String implementationMode() {
        String mode = VECTOR_WIDE_ENABLED ? "persistent-soa+vector-wide"
                : "persistent-soa+scalar-normal";
        if (VECTOR_WIDE_ENABLED) {
            mode += "+vector-bodies";
            if (SPECIES.vectorBitSize() != 128) {
                mode += "+vector-" + SPECIES.vectorBitSize();
            }
        }
        return UNSAFE_BODY_ACCESS ? mode + "+unsafe-body" : mode;
    }

    @Override
    public void beginStep() {
        B3CurrentSimdContacts.beginStep();
    }

    @Override
    public boolean supportsPersistentBodyStore() {
        return true;
    }

    @Override
    public boolean supportsDirectWidePreparation() {
        return VECTOR_WIDE_ENABLED;
    }

    @Override
    public int wideWidth() {
        return WIDTH;
    }

    static VectorSpecies<Float> contactSpecies() {
        return SPECIES;
    }

    static boolean contactVectorEnabled() {
        return VECTOR_WIDE_ENABLED;
    }

    @Override
    public boolean integrateVelocities(B3WorldPort.WorldSlot world,
            B3WorldPort.SolverState[] states,
            B3WorldPort.SolverBodyStore store,
            float h,
            int start,
            int end) {
        if (!VECTOR_WIDE_ENABLED) {
            return false;
        }
        int index = start;
        while (index + WIDTH <= end) {
            boolean vectorBlock = true;
            for (int lane = 0; lane < WIDTH; ++lane) {
                if ((store.bodyFlags[index + lane + 1] & 1) == 0) {
                    vectorBlock = false;
                    break;
                }
            }
            if (vectorBlock) {
                integrateVelocityBlock(world, store, h, index);
            } else {
                B3WorldPort.integrateVelocitiesSoaRange(world, states, store, h, index, index + WIDTH);
            }
            index += WIDTH;
        }
        if (index < end) {
            B3WorldPort.integrateVelocitiesSoaRange(world, states, store, h, index, end);
        }
        return true;
    }

    private static void integrateVelocityBlock(B3WorldPort.WorldSlot world,
            B3WorldPort.SolverBodyStore store,
            float h,
            int stateIndex) {
        int slot = stateIndex + 1;
        FloatVector invMass = FloatVector.fromArray(SPECIES, store.inverseMass, slot);
        FloatVector linearDamping = FloatVector.broadcast(SPECIES, 1f).div(FloatVector.broadcast(SPECIES, 1f)
                .add(FloatVector.fromArray(SPECIES, store.linearDamping, slot).mul(h)));
        FloatVector angularDamping = FloatVector.broadcast(SPECIES, 1f).div(FloatVector.broadcast(SPECIES, 1f)
                .add(FloatVector.fromArray(SPECIES, store.angularDamping, slot).mul(h)));
        FloatVector gravityScale = FloatVector.zero(SPECIES).blend(
                FloatVector.fromArray(SPECIES, store.gravityScale, slot),
                invMass.compare(GT, FloatVector.zero(SPECIES)));
        FloatVector forceScale = invMass.mul(h);
        FloatVector gravityStep = gravityScale.mul(h);
        FloatVector vx = forceScale.mul(FloatVector.fromArray(SPECIES, store.forceX, slot))
                .add(gravityStep.mul(world.gravity.x))
                .add(linearDamping.mul(FloatVector.fromArray(SPECIES, store.linearVelocityX, slot)));
        FloatVector vy = forceScale.mul(FloatVector.fromArray(SPECIES, store.forceY, slot))
                .add(gravityStep.mul(world.gravity.y))
                .add(linearDamping.mul(FloatVector.fromArray(SPECIES, store.linearVelocityY, slot)));
        FloatVector vz = forceScale.mul(FloatVector.fromArray(SPECIES, store.forceZ, slot))
                .add(gravityStep.mul(world.gravity.z))
                .add(linearDamping.mul(FloatVector.fromArray(SPECIES, store.linearVelocityZ, slot)));

        FloatVector iW10 = FloatVector.fromArray(SPECIES, store.worldInertia10, slot);
        FloatVector iW20 = FloatVector.fromArray(SPECIES, store.worldInertia20, slot);
        FloatVector iW21 = FloatVector.fromArray(SPECIES, store.worldInertia21, slot);
        FloatVector iW00 = FloatVector.fromArray(SPECIES, store.worldInertia00, slot);
        FloatVector iW01 = FloatVector.fromArray(SPECIES, store.worldInertia01, slot);
        FloatVector iW02 = FloatVector.fromArray(SPECIES, store.worldInertia02, slot);
        FloatVector iW11 = FloatVector.fromArray(SPECIES, store.worldInertia11, slot);
        FloatVector iW12 = FloatVector.fromArray(SPECIES, store.worldInertia12, slot);
        FloatVector iW22 = FloatVector.fromArray(SPECIES, store.worldInertia22, slot);
        FloatVector tx = FloatVector.fromArray(SPECIES, store.torqueX, slot);
        FloatVector ty = FloatVector.fromArray(SPECIES, store.torqueY, slot);
        FloatVector tz = FloatVector.fromArray(SPECIES, store.torqueZ, slot);
        FloatVector wx = iW00.mul(tx).add(iW01.mul(ty)).add(iW02.mul(tz)).mul(h)
                .add(angularDamping.mul(FloatVector.fromArray(SPECIES, store.angularVelocityX, slot)));
        FloatVector wy = iW10.mul(tx).add(iW11.mul(ty)).add(iW12.mul(tz)).mul(h)
                .add(angularDamping.mul(FloatVector.fromArray(SPECIES, store.angularVelocityY, slot)));
        FloatVector wz = iW20.mul(tx).add(iW21.mul(ty)).add(iW22.mul(tz)).mul(h)
                .add(angularDamping.mul(FloatVector.fromArray(SPECIES, store.angularVelocityZ, slot)));

        long gyroBits = 0;
        for (int lane = 0; lane < WIDTH; lane++) {
            if ((store.bodyFlags[slot + lane] & B3WorldPort.B3_BODY_SKIP_GYRO) == 0) {
                gyroBits |= 1L << lane;
            }
        }
        if (gyroBits == 0) {
            vx.intoArray(store.linearVelocityX, slot);
            vy.intoArray(store.linearVelocityY, slot);
            vz.intoArray(store.linearVelocityZ, slot);
            wx.intoArray(store.angularVelocityX, slot);
            wy.intoArray(store.angularVelocityY, slot);
            wz.intoArray(store.angularVelocityZ, slot);
            return;
        }
        FloatVector originalWX = wx;
        FloatVector originalWY = wy;
        FloatVector originalWZ = wz;

        // q = deltaRotation * baseRotation, matching the scalar b3MulQuat grouping.
        FloatVector dx = FloatVector.fromArray(SPECIES, store.deltaRotationX, slot);
        FloatVector dy = FloatVector.fromArray(SPECIES, store.deltaRotationY, slot);
        FloatVector dz = FloatVector.fromArray(SPECIES, store.deltaRotationZ, slot);
        FloatVector ds = FloatVector.fromArray(SPECIES, store.deltaRotationS, slot);
        FloatVector bx = FloatVector.fromArray(SPECIES, store.baseRotationX, slot);
        FloatVector by = FloatVector.fromArray(SPECIES, store.baseRotationY, slot);
        FloatVector bz = FloatVector.fromArray(SPECIES, store.baseRotationZ, slot);
        FloatVector bs = FloatVector.fromArray(SPECIES, store.baseRotationS, slot);
        FloatVector qx = dy.mul(bz).sub(dz.mul(by)).add(ds.mul(bx)).add(bs.mul(dx));
        FloatVector qy = dz.mul(bx).sub(dx.mul(bz)).add(ds.mul(by)).add(bs.mul(dy));
        FloatVector qz = dx.mul(by).sub(dy.mul(bx)).add(ds.mul(bz)).add(bs.mul(dz));
        FloatVector qs = ds.mul(bs).sub(dx.mul(bx).add(dy.mul(by)).add(dz.mul(bz)));

        // omega1 = inverseRotate(q, angularVelocity).
        FloatVector c1x = qy.mul(wz).sub(qz.mul(wy));
        FloatVector c1y = qz.mul(wx).sub(qx.mul(wz));
        FloatVector c1z = qx.mul(wy).sub(qy.mul(wx));
        FloatVector t2x = c1x.sub(qs.mul(wx));
        FloatVector t2y = c1y.sub(qs.mul(wy));
        FloatVector t2z = c1z.sub(qs.mul(wz));
        FloatVector c2x = qy.mul(t2z).sub(qz.mul(t2y));
        FloatVector c2y = qz.mul(t2x).sub(qx.mul(t2z));
        FloatVector c2z = qx.mul(t2y).sub(qy.mul(t2x));
        FloatVector omegaX = wx.add(c2x.mul(2.0f));
        FloatVector omegaY = wy.add(c2y.mul(2.0f));
        FloatVector omegaZ = wz.add(c2z.mul(2.0f));

        FloatVector i00 = FloatVector.fromArray(SPECIES, store.localInertia00, slot);
        FloatVector i01 = FloatVector.fromArray(SPECIES, store.localInertia01, slot);
        FloatVector i02 = FloatVector.fromArray(SPECIES, store.localInertia02, slot);
        FloatVector i11 = FloatVector.fromArray(SPECIES, store.localInertia11, slot);
        FloatVector i12 = FloatVector.fromArray(SPECIES, store.localInertia12, slot);
        FloatVector i22 = FloatVector.fromArray(SPECIES, store.localInertia22, slot);
        FloatVector iw1 = i00.mul(omegaX).add(i01.mul(omegaY)).add(i02.mul(omegaZ));
        FloatVector iw2 = i01.mul(omegaX).add(i11.mul(omegaY)).add(i12.mul(omegaZ));
        FloatVector iw3 = i02.mul(omegaX).add(i12.mul(omegaY)).add(i22.mul(omegaZ));
        FloatVector dwX = omegaX.sub(omegaX);
        FloatVector dwY = omegaY.sub(omegaY);
        FloatVector dwZ = omegaZ.sub(omegaZ);
        FloatVector residualX = i00.mul(dwX).add(i01.mul(dwY)).add(i02.mul(dwZ))
                .add(omegaY.mul(iw3).sub(omegaZ.mul(iw2)).mul(h));
        FloatVector residualY = i01.mul(dwX).add(i11.mul(dwY)).add(i12.mul(dwZ))
                .add(omegaZ.mul(iw1).sub(omegaX.mul(iw3)).mul(h));
        FloatVector residualZ = i02.mul(dwX).add(i12.mul(dwY)).add(i22.mul(dwZ))
                .add(omegaX.mul(iw2).sub(omegaY.mul(iw1)).mul(h));

        // One Newton-Raphson iteration. Columns jx/jy/jz retain the scalar solve3 order.
        FloatVector jx0 = i00.add(omegaY.mul(i02).sub(omegaZ.mul(i01)).mul(h));
        FloatVector jx1 = i01.add(omegaZ.mul(i00).sub(omegaX.mul(i02)).sub(iw3).mul(h));
        FloatVector jx2 = i02.add(omegaX.mul(i01).sub(omegaY.mul(i00)).add(iw2).mul(h));
        FloatVector jy0 = i01.add(omegaY.mul(i12).sub(omegaZ.mul(i11)).add(iw3).mul(h));
        FloatVector jy1 = i11.add(omegaZ.mul(i01).sub(omegaX.mul(i12)).mul(h));
        FloatVector jy2 = i12.add(omegaX.mul(i11).sub(omegaY.mul(i01)).sub(iw1).mul(h));
        FloatVector jz0 = i02.add(omegaY.mul(i22).sub(omegaZ.mul(i12)).sub(iw2).mul(h));
        FloatVector jz1 = i12.add(omegaZ.mul(i02).sub(omegaX.mul(i22)).add(iw1).mul(h));
        FloatVector jz2 = i22.add(omegaX.mul(i12).sub(omegaY.mul(i02)).mul(h));

        FloatVector caX = jy1.mul(jz2).sub(jy2.mul(jz1));
        FloatVector caY = jy2.mul(jz0).sub(jy0.mul(jz2));
        FloatVector caZ = jy0.mul(jz1).sub(jy1.mul(jz0));
        FloatVector det = jx0.mul(caX).add(jx1.mul(caY)).add(jx2.mul(caZ));
        VectorMask<Float> invertible = det.lanewise(jdk.incubator.vector.VectorOperators.ABS).compare(GT,
                FloatVector.broadcast(SPECIES, 1000.0f * Float.MIN_NORMAL));
        FloatVector invDet = FloatVector.broadcast(SPECIES, 1f).div(det);
        FloatVector solutionX = invDet.mul(caX.mul(residualX).add(caY.mul(residualY))
                .add(caZ.mul(residualZ)));
        FloatVector cbX = jz1.mul(jx2).sub(jz2.mul(jx1));
        FloatVector cbY = jz2.mul(jx0).sub(jz0.mul(jx2));
        FloatVector cbZ = jz0.mul(jx1).sub(jz1.mul(jx0));
        FloatVector solutionY = invDet.mul(cbX.mul(residualX).add(cbY.mul(residualY))
                .add(cbZ.mul(residualZ)));
        FloatVector ccX = jx1.mul(jy2).sub(jx2.mul(jy1));
        FloatVector ccY = jx2.mul(jy0).sub(jx0.mul(jy2));
        FloatVector ccZ = jx0.mul(jy1).sub(jx1.mul(jy0));
        FloatVector solutionZ = invDet.mul(ccX.mul(residualX).add(ccY.mul(residualY))
                .add(ccZ.mul(residualZ)));
        solutionX = FloatVector.zero(SPECIES).blend(solutionX, invertible);
        solutionY = FloatVector.zero(SPECIES).blend(solutionY, invertible);
        solutionZ = FloatVector.zero(SPECIES).blend(solutionZ, invertible);
        omegaX = omegaX.sub(solutionX);
        omegaY = omegaY.sub(solutionY);
        omegaZ = omegaZ.sub(solutionZ);

        // Rotate the corrected local angular velocity back into world coordinates.
        c1x = qy.mul(omegaZ).sub(qz.mul(omegaY));
        c1y = qz.mul(omegaX).sub(qx.mul(omegaZ));
        c1z = qx.mul(omegaY).sub(qy.mul(omegaX));
        t2x = c1x.add(qs.mul(omegaX));
        t2y = c1y.add(qs.mul(omegaY));
        t2z = c1z.add(qs.mul(omegaZ));
        c2x = qy.mul(t2z).sub(qz.mul(t2y));
        c2y = qz.mul(t2x).sub(qx.mul(t2z));
        c2z = qx.mul(t2y).sub(qy.mul(t2x));
        wx = omegaX.add(c2x.mul(2.0f));
        wy = omegaY.add(c2y.mul(2.0f));
        wz = omegaZ.add(c2z.mul(2.0f));

        if (gyroBits != (1L << WIDTH) - 1) {
            VectorMask<Float> gyroMask = VectorMask.fromLong(SPECIES, gyroBits);
            wx = originalWX.blend(wx, gyroMask);
            wy = originalWY.blend(wy, gyroMask);
            wz = originalWZ.blend(wz, gyroMask);
        }

        vx.intoArray(store.linearVelocityX, slot);
        vy.intoArray(store.linearVelocityY, slot);
        vz.intoArray(store.linearVelocityZ, slot);
        wx.intoArray(store.angularVelocityX, slot);
        wy.intoArray(store.angularVelocityY, slot);
        wz.intoArray(store.angularVelocityZ, slot);
    }

    @Override
    public boolean integratePositions(B3WorldPort.WorldSlot world,
            B3WorldPort.SolverState[] states,
            B3WorldPort.SolverBodyStore store,
            float h,
            float dt,
            int start,
            int end) {
        if (!VECTOR_WIDE_ENABLED) {
            return false;
        }
        int index = start;
        while (index + WIDTH <= end) {
            boolean vectorBlock = true;
            for (int lane = 0; lane < WIDTH; ++lane) {
                // The vector kernel handles the overwhelmingly common dynamic-body case. Motion
                // locks and allow-fast-rotation retain the exact scalar implementation instead of
                // paying for six masks in every ordinary block.
                if ((store.bodyFlags[index + lane + 1] & 0xff) != 1) {
                    vectorBlock = false;
                    break;
                }
            }
            if (vectorBlock) {
                integratePositionBlock(world, states, store, h, index);
            } else {
                B3WorldPort.integratePositionsSoaRange(world, states, store, h, dt, index, index + WIDTH);
            }
            index += WIDTH;
        }
        if (index < end) {
            B3WorldPort.integratePositionsSoaRange(world, states, store, h, dt, index, end);
        }
        return true;
    }

    private static void integratePositionBlock(B3WorldPort.WorldSlot world,
            B3WorldPort.SolverState[] states,
            B3WorldPort.SolverBodyStore store,
            float h,
            int stateIndex) {
        int slot = stateIndex + 1;
        FloatVector vx = FloatVector.fromArray(SPECIES, store.linearVelocityX, slot);
        FloatVector vy = FloatVector.fromArray(SPECIES, store.linearVelocityY, slot);
        FloatVector vz = FloatVector.fromArray(SPECIES, store.linearVelocityZ, slot);
        FloatVector wx = FloatVector.fromArray(SPECIES, store.angularVelocityX, slot);
        FloatVector wy = FloatVector.fromArray(SPECIES, store.angularVelocityY, slot);
        FloatVector wz = FloatVector.fromArray(SPECIES, store.angularVelocityZ, slot);

        FloatVector maxLinear = FloatVector.broadcast(SPECIES, world.maximumLinearSpeed);
        FloatVector maxLinearSquared = maxLinear.mul(maxLinear);
        FloatVector linearSquared = vx.mul(vx).add(vy.mul(vy)).add(vz.mul(vz));
        VectorMask<Float> linearCap = linearSquared.compare(GT, maxLinearSquared);
        if (linearCap.anyTrue()) {
            FloatVector scale = maxLinear.div(linearSquared.lanewise(
                    jdk.incubator.vector.VectorOperators.SQRT));
            vx = vx.blend(vx.mul(scale), linearCap);
            vy = vy.blend(vy.mul(scale), linearCap);
            vz = vz.blend(vz.mul(scale), linearCap);
            markSpeedCapped(states, stateIndex, linearCap);
        }

        FloatVector maxAngular = FloatVector.broadcast(SPECIES,
                (0.25f * B3.B3_PI) * world.lastInvDt);
        FloatVector maxAngularSquared = maxAngular.mul(maxAngular);
        FloatVector angularSquared = wx.mul(wx).add(wy.mul(wy)).add(wz.mul(wz));
        VectorMask<Float> angularCap = angularSquared.compare(GT, maxAngularSquared);
        if (angularCap.anyTrue()) {
            FloatVector scale = maxAngular.div(angularSquared.lanewise(
                    jdk.incubator.vector.VectorOperators.SQRT));
            wx = wx.blend(wx.mul(scale), angularCap);
            wy = wy.blend(wy.mul(scale), angularCap);
            wz = wz.blend(wz.mul(scale), angularCap);
            markSpeedCapped(states, stateIndex, angularCap);
        }

        vx.intoArray(store.linearVelocityX, slot);
        vy.intoArray(store.linearVelocityY, slot);
        vz.intoArray(store.linearVelocityZ, slot);
        wx.intoArray(store.angularVelocityX, slot);
        wy.intoArray(store.angularVelocityY, slot);
        wz.intoArray(store.angularVelocityZ, slot);
        FloatVector.fromArray(SPECIES, store.deltaPositionX, slot).add(vx.mul(h))
                .intoArray(store.deltaPositionX, slot);
        FloatVector.fromArray(SPECIES, store.deltaPositionY, slot).add(vy.mul(h))
                .intoArray(store.deltaPositionY, slot);
        FloatVector.fromArray(SPECIES, store.deltaPositionZ, slot).add(vz.mul(h))
                .intoArray(store.deltaPositionZ, slot);

        FloatVector qx = FloatVector.fromArray(SPECIES, store.deltaRotationX, slot);
        FloatVector qy = FloatVector.fromArray(SPECIES, store.deltaRotationY, slot);
        FloatVector qz = FloatVector.fromArray(SPECIES, store.deltaRotationZ, slot);
        FloatVector qs = FloatVector.fromArray(SPECIES, store.deltaRotationS, slot);
        FloatVector ix = wx.mul(h).mul(0.5f);
        FloatVector iy = wy.mul(h).mul(0.5f);
        FloatVector iz = wz.mul(h).mul(0.5f);
        FloatVector crossX = iy.mul(qz).sub(iz.mul(qy));
        FloatVector crossY = iz.mul(qx).sub(ix.mul(qz));
        FloatVector crossZ = ix.mul(qy).sub(iy.mul(qx));
        FloatVector derivativeX = crossX.add(FloatVector.zero(SPECIES).mul(qx)).add(qs.mul(ix));
        FloatVector derivativeY = crossY.add(FloatVector.zero(SPECIES).mul(qy)).add(qs.mul(iy));
        FloatVector derivativeZ = crossZ.add(FloatVector.zero(SPECIES).mul(qz)).add(qs.mul(iz));
        FloatVector derivativeS = FloatVector.zero(SPECIES).mul(qs)
                .sub(ix.mul(qx).add(iy.mul(qy)).add(iz.mul(qz)));
        qx = qx.add(derivativeX);
        qy = qy.add(derivativeY);
        qz = qz.add(derivativeZ);
        qs = qs.add(derivativeS);
        FloatVector lengthSquared = qx.mul(qx).add(qy.mul(qy)).add(qz.mul(qz)).add(qs.mul(qs));
        VectorMask<Float> valid = lengthSquared.compare(GT,
                FloatVector.broadcast(SPECIES, 1000.0f * Float.MIN_NORMAL));
        FloatVector inverseLength = FloatVector.broadcast(SPECIES, 1f).div(lengthSquared.lanewise(
                jdk.incubator.vector.VectorOperators.SQRT));
        FloatVector.zero(SPECIES).blend(qx.mul(inverseLength), valid).intoArray(store.deltaRotationX, slot);
        FloatVector.zero(SPECIES).blend(qy.mul(inverseLength), valid).intoArray(store.deltaRotationY, slot);
        FloatVector.zero(SPECIES).blend(qz.mul(inverseLength), valid).intoArray(store.deltaRotationZ, slot);
        FloatVector.broadcast(SPECIES, 1f).blend(qs.mul(inverseLength), valid).intoArray(store.deltaRotationS,
                slot);
    }

    private static void markSpeedCapped(B3WorldPort.SolverState[] states, int start,
            jdk.incubator.vector.VectorMask<Float> mask) {
        for (int lane = 0; lane < WIDTH; ++lane) {
            if (mask.laneIsSet(lane)) {
                states[start + lane].speedCapped = true;
            }
        }
    }

    @Override
    public Object prepareContacts(B3WorldPort.SolverBodyStore bodyStore,
            boolean useBodyStore,
            B3WorldPort.ContactConstraint[] constraints) {
        return B3CurrentSimdContacts.prepare(bodyStore, useBodyStore, constraints);
    }

    @Override
    public void prepareContactRange(Object prepared, int start, int end) {
        B3CurrentSimdContacts.prepareRange(prepared, start, end);
    }

    @Override
    public void warmStartContacts(Object prepared, int start, int end) {
        B3CurrentSimdContacts.warmStart(prepared, start, end);
    }

    @Override
    public void solveContacts(B3WorldPort.WorldSlot world,
            Object prepared,
            int start,
            int end,
            float inverseStep,
            boolean useBias) {
        B3CurrentSimdContacts.solve(world, prepared, start, end, inverseStep, useBias);
    }

    @Override
    public void applyRestitution(B3WorldPort.WorldSlot world,
            Object prepared,
            int start,
            int end) {
        B3CurrentSimdContacts.restitution(world, prepared, start, end);
    }

    @Override
    public void storeImpulses(Object prepared, int start, int end) {
        B3CurrentSimdContacts.store(prepared, start, end);
    }

    private static Unsafe findUnsafe() {
        try {
            Field field = Unsafe.class.getDeclaredField("theUnsafe");
            field.setAccessible(true);
            return (Unsafe) field.get(null);
        } catch (ReflectiveOperationException | RuntimeException exception) {
            return null;
        }
    }

    static float bodyGet(float[] values, int index) {
        if (!UNSAFE_BODY_ACCESS) {
            return values[index];
        }
        return UNSAFE.getFloat(values, FLOAT_ARRAY_BASE + FLOAT_ARRAY_SCALE * index);
    }

    static void bodyPut(float[] values, int index, float value) {
        if (!UNSAFE_BODY_ACCESS) {
            values[index] = value;
        } else {
            UNSAFE.putFloat(values, FLOAT_ARRAY_BASE + FLOAT_ARRAY_SCALE * index, value);
        }
    }

    private static boolean vectorWideEnabled() {
        if ("true".equals(VECTOR_WIDE_SETTING) || "on".equals(VECTOR_WIDE_SETTING)
                || "force".equals(VECTOR_WIDE_SETTING)) {
            return true;
        }
        if ("false".equals(VECTOR_WIDE_SETTING) || "off".equals(VECTOR_WIDE_SETTING)) {
            return false;
        }
        if (!"auto".equals(VECTOR_WIDE_SETTING)) {
            throw new IllegalArgumentException("box3d4j.simd.vectorWide must be auto, true, or false");
        }
        return true;
    }

    private static VectorSpecies<Float> selectVectorSpecies() {
        if ("128".equals(VECTOR_BITS_SETTING)) {
            return FloatVector.SPECIES_128;
        }
        if ("256".equals(VECTOR_BITS_SETTING)) {
            return FloatVector.SPECIES_256;
        }
        if (!"auto".equals(VECTOR_BITS_SETTING)) {
            throw new IllegalArgumentException(
                    "box3d4j.simd.vectorBits must be auto, 128, or 256");
        }
        String arch = System.getProperty("os.arch", "").toLowerCase();
        boolean x86 = arch.equals("amd64") || arch.equals("x86_64");
        if (x86 && FloatVector.SPECIES_PREFERRED.vectorBitSize() >= 256) {
            return FloatVector.SPECIES_256;
        }
        return FloatVector.SPECIES_128;
    }
}
