package org.box3d4j;

import static jdk.incubator.vector.VectorOperators.EQ;
import static jdk.incubator.vector.VectorOperators.GT;
import static org.box3d4j.B3.b3_dynamicBody;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.Arrays;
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
    // Dispatchers delimit each consecutive wide range at its first partial batch. Hot kernels may
    // therefore advance by the fixed SIMD width; a partial tail safely overshoots its range end,
    // while the dispatcher retains the exact next scalar/non-wide index.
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
    private static final Unsafe UNSAFE = findUnsafe();
    private static final boolean UNSAFE_BODY_ACCESS = UNSAFE != null && Boolean.parseBoolean(
            System.getProperty("box3d4j.simd.unsafeBodyAccess", "false"));
    private static final long FLOAT_ARRAY_BASE = Unsafe.ARRAY_FLOAT_BASE_OFFSET;
    private static final long FLOAT_ARRAY_SCALE = Unsafe.ARRAY_FLOAT_INDEX_SCALE;
    private static final String VECTOR_WIDE_SETTING = System.getProperty(
            "box3d4j.simd.vectorWide", System.getProperty("box3d4j.simd.vectorNormal", "auto"))
            .trim().toLowerCase();
    private static final boolean VECTOR_WIDE_ENABLED = vectorWideEnabled();
    private static final ThreadLocal<Scratch> SCRATCH = ThreadLocal.withInitial(Scratch::new);
    private static final ThreadLocal<PreparedPool> PREPARED = ThreadLocal.withInitial(PreparedPool::new);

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
        PREPARED.get().reset();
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
        if (constraints.length > 0 && constraints[0].current) {
            return B3CurrentSimdContacts.prepare(bodyStore, useBodyStore, constraints);
        }
        boolean prepareVectorSoa = !useBodyStore || VECTOR_WIDE_ENABLED;
        PreparedColor prepared = PREPARED.get().obtain(constraints.length, prepareVectorSoa);
        prepared.begin(bodyStore, useBodyStore, constraints);
        return prepared;
    }

    @Override
    public void prepareContactRange(Object prepared, int start, int end) {
        if (B3CurrentSimdContacts.owns(prepared)) {
            B3CurrentSimdContacts.prepareRange(prepared, start, end);
            return;
        }
        ((PreparedColor) prepared).prepareRange(start, end);
    }

    @Override
    public void warmStartContacts(Object prepared, int start, int end) {
        if (B3CurrentSimdContacts.owns(prepared)) {
            B3CurrentSimdContacts.warmStart(prepared, start, end);
            return;
        }
        PreparedColor color = (PreparedColor) prepared;
        if (color.current && !VECTOR_WIDE_ENABLED) {
            for (int i = start; i < end; ++i) {
                B3WorldPort.ContactConstraint c = color.constraints[i];
                if (c.wide) {
                    B3CurrentContactSolver.warmStart(c, color.useBodyStore ? color.bodyStore : null);
                } else {
                    super.warmStartContacts(color.constraints, i, i + 1);
                }
            }
            return;
        }
        if (!VECTOR_WIDE_ENABLED) {
            if (color.useBodyStore) {
                warmStartSoa(color, start, end);
            } else {
                super.warmStartContacts(color.constraints, start, end);
            }
            return;
        }
        Scratch scratch = SCRATCH.get();
        int index = start;
        while (index < end) {
            if (color.isWideBatch(index)) {
                int wideEnd = Math.min(end, color.wideRangeEnd(index));
                warmStartWideRange(color, index, wideEnd, scratch);
                index = wideEnd;
            } else {
                if (color.useBodyStore) {
                    warmStartSoa(color, index, index + 1);
                } else {
                    super.warmStartContacts(color.constraints, index, index + 1);
                }
                ++index;
            }
        }
    }

    private static void warmStartSoa(PreparedColor color, int start, int end) {
        for (int index = start; index < end; ++index) {
            B3WorldPort.ContactConstraint c = color.constraints[index];
            B3WorldPort.ManifoldConstraint mc = c.manifolds[0];
            for (B3WorldPort.ConstraintPoint cp : mc.points) {
                applyLinearImpulseSoa(color, index, c, cp.rA, cp.rB,
                        cp.normalImpulse * mc.normal.x, cp.normalImpulse * mc.normal.y,
                        cp.normalImpulse * mc.normal.z);
            }
            float frictionX = mc.frictionImpulse.x * mc.tangent1.x
                    + mc.frictionImpulse.y * mc.tangent2.x;
            float frictionY = mc.frictionImpulse.x * mc.tangent1.y
                    + mc.frictionImpulse.y * mc.tangent2.y;
            float frictionZ = mc.frictionImpulse.x * mc.tangent1.z
                    + mc.frictionImpulse.y * mc.tangent2.z;
            applyLinearImpulseSoa(color, index, c, mc.originA, mc.originB,
                    frictionX, frictionY, frictionZ);
            applyAngularImpulseSoa(color, index, c, mc.twistImpulse * mc.normal.x,
                    mc.twistImpulse * mc.normal.y, mc.twistImpulse * mc.normal.z);
            applyAngularImpulseSoa(color, index, c, mc.rollingImpulse.x,
                    mc.rollingImpulse.y, mc.rollingImpulse.z);
        }
    }

    @Override
    public void solveContacts(B3WorldPort.WorldSlot world,
            Object prepared,
            int start,
            int end,
            float inverseStep,
            boolean useBias) {
        if (B3CurrentSimdContacts.owns(prepared)) {
            B3CurrentSimdContacts.solve(world, prepared, start, end, inverseStep, useBias);
            return;
        }
        PreparedColor color = (PreparedColor) prepared;
        if (color.current && !VECTOR_WIDE_ENABLED) {
            for (int i = start; i < end; ++i) {
                B3WorldPort.ContactConstraint c = color.constraints[i];
                if (c.wide) {
                    B3CurrentContactSolver.solve(world, c, inverseStep, useBias,
                            color.useBodyStore ? color.bodyStore : null);
                } else {
                    super.solveContacts(world, color.constraints, i, i + 1, inverseStep, useBias);
                }
            }
            return;
        }
        if (!VECTOR_WIDE_ENABLED) {
            if (color.useBodyStore) {
                solveNormalSoa(world, color, start, end, inverseStep, useBias);
                if (!useBias) {
                    solveFrictionOnlySoa(color, start, end);
                }
            } else {
                super.solveContacts(world, color.constraints, start, end, inverseStep, useBias);
            }
            return;
        }
        Scratch scratch = SCRATCH.get();
        int index = start;
        while (index < end) {
            if (color.isWideBatch(index)) {
                int wideEnd = Math.min(end, color.wideRangeEnd(index));
                solveWideRange(world, color, index, wideEnd, inverseStep, useBias, scratch);
                index = wideEnd;
            } else {
                if (color.useBodyStore) {
                    solveNormalSoa(world, color, index, index + 1, inverseStep, useBias);
                    if (!useBias) {
                        solveFrictionOnlySoa(color, index, index + 1);
                    }
                } else {
                    super.solveContacts(world, color.constraints, index, index + 1, inverseStep, useBias);
                }
                index += 1;
            }
        }
    }

    @Override
    public void applyRestitution(B3WorldPort.WorldSlot world,
            Object prepared,
            int start,
            int end) {
        if (B3CurrentSimdContacts.owns(prepared)) {
            B3CurrentSimdContacts.restitution(world, prepared, start, end);
            return;
        }
        PreparedColor color = (PreparedColor) prepared;
        if (color.current && !VECTOR_WIDE_ENABLED) {
            for (int i = start; i < end; ++i) {
                B3WorldPort.ContactConstraint c = color.constraints[i];
                B3CurrentContactSolver.restitution(world, c, color.useBodyStore ? color.bodyStore : null);
            }
            return;
        }
        if (!VECTOR_WIDE_ENABLED) {
            if (color.useBodyStore) {
                applyRestitutionSoa(world, color, start, end);
            } else {
                super.applyRestitution(world, color.constraints, start, end);
            }
            return;
        }
        Scratch scratch = SCRATCH.get();
        int index = start;
        while (index < end) {
            if (color.isWideBatch(index)) {
                int wideEnd = Math.min(end, color.wideRangeEnd(index));
                applyRestitutionWideRange(world, color, index, wideEnd, scratch);
                index = wideEnd;
            } else {
                if (color.useBodyStore) {
                    applyRestitutionSoa(world, color, index, index + 1);
                } else {
                    super.applyRestitution(world, color.constraints, index, index + 1);
                }
                ++index;
            }
        }
    }

    @Override
    public void storeImpulses(Object prepared, int start, int end) {
        if (B3CurrentSimdContacts.owns(prepared)) {
            B3CurrentSimdContacts.store(prepared, start, end);
            return;
        }
        PreparedColor color = (PreparedColor) prepared;
        int index = start;
        while (index < end) {
            if (color.isWideBatch(index)) {
                int wideEnd = Math.min(end, color.wideRangeEnd(index));
                color.storeWideImpulses(index, wideEnd);
                index = wideEnd;
            } else {
                super.storeImpulses(color.constraints, index, index + 1);
                ++index;
            }
        }
    }

    private static void computeWideSeparations(PreparedColor p, int start, Scratch s) {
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
        FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, start);
        FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, start);
        FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, start);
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
            int count = p.maxPointCount[start] & 0xff;
            for (int i = 0; i < count; ++i) {
                PointSoa point = p.points[i];
                FloatVector a = naX.mul(FloatVector.fromArray(SPECIES, point.rA.x, start))
                        .add(naY.mul(FloatVector.fromArray(SPECIES, point.rA.y, start)))
                        .add(naZ.mul(FloatVector.fromArray(SPECIES, point.rA.z, start)));
                FloatVector b = nbX.mul(FloatVector.fromArray(SPECIES, point.rB.x, start))
                        .add(nbY.mul(FloatVector.fromArray(SPECIES, point.rB.y, start)))
                        .add(nbZ.mul(FloatVector.fromArray(SPECIES, point.rB.z, start)));
                normalSeparation.add(b.sub(a))
                        .add(FloatVector.fromArray(SPECIES, point.baseSeparation, start))
                        .intoArray(s.separation, i * WIDTH);
            }
            return;
        }
        int maxPointCount = p.maxPointCount[start] & 0xff;
        for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
            PointSoa point = p.points[pointIndex];
            FloatVector rAx = FloatVector.fromArray(SPECIES, point.rA.x, start);
            FloatVector rAy = FloatVector.fromArray(SPECIES, point.rA.y, start);
            FloatVector rAz = FloatVector.fromArray(SPECIES, point.rA.z, start);
            FloatVector rBx = FloatVector.fromArray(SPECIES, point.rB.x, start);
            FloatVector rBy = FloatVector.fromArray(SPECIES, point.rB.y, start);
            FloatVector rBz = FloatVector.fromArray(SPECIES, point.rB.z, start);
            FloatVector t1Ax = dqAy.mul(rAz).sub(dqAz.mul(rAy));
            FloatVector t1Ay = dqAz.mul(rAx).sub(dqAx.mul(rAz));
            FloatVector t1Az = dqAx.mul(rAy).sub(dqAy.mul(rAx));
            FloatVector t2Ax = t1Ax.add(dqAs.mul(rAx));
            FloatVector t2Ay = t1Ay.add(dqAs.mul(rAy));
            FloatVector t2Az = t1Az.add(dqAs.mul(rAz));
            FloatVector rotatedAx = rAx
                    .add(FloatVector.broadcast(SPECIES, 2f).mul(dqAy.mul(t2Az).sub(dqAz.mul(t2Ay))));
            FloatVector rotatedAy = rAy
                    .add(FloatVector.broadcast(SPECIES, 2f).mul(dqAz.mul(t2Ax).sub(dqAx.mul(t2Az))));
            FloatVector rotatedAz = rAz
                    .add(FloatVector.broadcast(SPECIES, 2f).mul(dqAx.mul(t2Ay).sub(dqAy.mul(t2Ax))));
            FloatVector t1Bx = dqBy.mul(rBz).sub(dqBz.mul(rBy));
            FloatVector t1By = dqBz.mul(rBx).sub(dqBx.mul(rBz));
            FloatVector t1Bz = dqBx.mul(rBy).sub(dqBy.mul(rBx));
            FloatVector t2Bx = t1Bx.add(dqBs.mul(rBx));
            FloatVector t2By = t1By.add(dqBs.mul(rBy));
            FloatVector t2Bz = t1Bz.add(dqBs.mul(rBz));
            FloatVector rotatedBx = rBx
                    .add(FloatVector.broadcast(SPECIES, 2f).mul(dqBy.mul(t2Bz).sub(dqBz.mul(t2By))));
            FloatVector rotatedBy = rBy
                    .add(FloatVector.broadcast(SPECIES, 2f).mul(dqBz.mul(t2Bx).sub(dqBx.mul(t2Bz))));
            FloatVector rotatedBz = rBz
                    .add(FloatVector.broadcast(SPECIES, 2f).mul(dqBx.mul(t2By).sub(dqBy.mul(t2Bx))));
            FloatVector dsX = dpX.add(rotatedBx.sub(rotatedAx));
            FloatVector dsY = dpY.add(rotatedBy.sub(rotatedAy));
            FloatVector dsZ = dpZ.add(rotatedBz.sub(rotatedAz));
            dsX.mul(nx).add(dsY.mul(ny)).add(dsZ.mul(nz))
                    .add(FloatVector.fromArray(SPECIES, point.baseSeparation, start))
                    .intoArray(s.separation, pointIndex * WIDTH);
        }
    }

    private static void solveBiasedWideRange(B3WorldPort.WorldSlot world,
            PreparedColor p,
            int start,
            int end,
            float inverseStep,
            Scratch s) {
        while (start < end) {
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
            if (p.useBodyStore) {
                gatherBodyStore(p, start, s);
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
            } else {
                gatherBodyStates(p, start, s);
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
            }
            computeWideSeparations(p, start, s);

            FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, start);
            FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, start);
            FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, start);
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

            int maxPointCount = p.maxPointCount[start] & 0xff;
            for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
                PointSoa pointData = p.points[pointIndex];
                FloatVector rAx = FloatVector.fromArray(SPECIES, pointData.rA.x, start);
                FloatVector rAy = FloatVector.fromArray(SPECIES, pointData.rA.y, start);
                FloatVector rAz = FloatVector.fromArray(SPECIES, pointData.rA.z, start);
                FloatVector rBx = FloatVector.fromArray(SPECIES, pointData.rB.x, start);
                FloatVector rBy = FloatVector.fromArray(SPECIES, pointData.rB.y, start);
                FloatVector rBz = FloatVector.fromArray(SPECIES, pointData.rB.z, start);
                FloatVector separation = FloatVector.fromArray(SPECIES, s.separation, pointIndex * WIDTH);
                VectorMask<Float> positive = separation.compare(GT, FloatVector.zero(SPECIES));
                FloatVector velocityBias = biasRate.mul(separation).max(-world.contactSpeed);
                velocityBias = velocityBias.blend(separation.mul(inverseStep), positive);
                FloatVector pointMassScale = softMass.blend(FloatVector.broadcast(SPECIES, 1f), positive);
                FloatVector pointImpulseScale = impulseScale.blend(FloatVector.zero(SPECIES), positive);
                FloatVector vrAx = vAx.add(wAy.mul(rAz).sub(wAz.mul(rAy)));
                FloatVector vrAy = vAy.add(wAz.mul(rAx).sub(wAx.mul(rAz)));
                FloatVector vrAz = vAz.add(wAx.mul(rAy).sub(wAy.mul(rAx)));
                FloatVector vrBx = vBx.add(wBy.mul(rBz).sub(wBz.mul(rBy)));
                FloatVector vrBy = vBy.add(wBz.mul(rBx).sub(wBx.mul(rBz)));
                FloatVector vrBz = vBz.add(wBx.mul(rBy).sub(wBy.mul(rBx)));
                FloatVector vn = vrBx.sub(vrAx).mul(nx)
                        .add(vrBy.sub(vrAy).mul(ny)).add(vrBz.sub(vrAz).mul(nz));
                FloatVector oldImpulse = FloatVector.fromArray(SPECIES, pointData.normalImpulse, start);
                FloatVector negImpulse = FloatVector.fromArray(SPECIES, pointData.normalMass, start)
                        .mul(pointMassScale.mul(vn).add(velocityBias))
                        .add(pointImpulseScale.mul(oldImpulse));
                FloatVector newImpulse = oldImpulse.sub(negImpulse).max(FloatVector.zero(SPECIES));
                FloatVector deltaImpulse = newImpulse.sub(oldImpulse);
                newImpulse.intoArray(pointData.normalImpulse, start);
                FloatVector.fromArray(SPECIES, pointData.totalNormalImpulse, start).add(newImpulse)
                        .intoArray(pointData.totalNormalImpulse, start);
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
            scatterBodyArrays(p, start, s);
            start += WIDTH;
        }
    }

    private static void solveCurrentWideRange(B3WorldPort.WorldSlot world,
            PreparedColor p,
            int start,
            int end,
            float inverseStep,
            boolean useBias,
            Scratch s) {
        while (start < end) {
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
            if (p.useBodyStore) {
                gatherBodyStore(p, start, s);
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
            } else {
                gatherBodyStates(p, start, s);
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
            }
            computeWideSeparations(p, start, s);

            FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, start);
            FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, start);
            FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, start);
            FloatVector invMassA = FloatVector.fromArray(SPECIES, p.invMassA, start);
            FloatVector invMassB = FloatVector.fromArray(SPECIES, p.invMassB, start);
            FloatVector softMass = useBias ? FloatVector.fromArray(SPECIES, p.softMass, start)
                    : FloatVector.broadcast(SPECIES, 1f);
            FloatVector impulseScale = useBias ? FloatVector.fromArray(SPECIES, p.impulseScale, start)
                    : FloatVector.zero(SPECIES);
            FloatVector biasRate = useBias ? FloatVector.fromArray(SPECIES, p.biasRate, start).mul(softMass)
                    : FloatVector.zero(SPECIES);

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
            FloatVector linearTangentVelocity1 = FloatVector.fromArray(SPECIES, p.tangent1.x, start).mul(dvX)
                    .add(FloatVector.fromArray(SPECIES, p.tangent1.y, start).mul(dvY))
                    .add(FloatVector.fromArray(SPECIES, p.tangent1.z, start).mul(dvZ))
                    .sub(FloatVector.fromArray(SPECIES, p.tangentVelocity1, start));
            FloatVector linearTangentVelocity2 = FloatVector.fromArray(SPECIES, p.tangent2.x, start).mul(dvX)
                    .add(FloatVector.fromArray(SPECIES, p.tangent2.y, start).mul(dvY))
                    .add(FloatVector.fromArray(SPECIES, p.tangent2.z, start).mul(dvZ))
                    .sub(FloatVector.fromArray(SPECIES, p.tangentVelocity2, start));
            FloatVector manifoldImpulse = FloatVector.zero(SPECIES);
            FloatVector totalNormalImpulse = FloatVector.zero(SPECIES);
            FloatVector totalTwistLimit = FloatVector.zero(SPECIES);
            int maxPointCount = p.maxPointCount[start] & 0xff;
            for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
                PointSoa pointData = p.points[pointIndex];

                FloatVector rAx = FloatVector.fromArray(SPECIES, pointData.rA.x, start);
                FloatVector rAy = FloatVector.fromArray(SPECIES, pointData.rA.y, start);
                FloatVector rAz = FloatVector.fromArray(SPECIES, pointData.rA.z, start);
                FloatVector rBx = FloatVector.fromArray(SPECIES, pointData.rB.x, start);
                FloatVector rBy = FloatVector.fromArray(SPECIES, pointData.rB.y, start);
                FloatVector rBz = FloatVector.fromArray(SPECIES, pointData.rB.z, start);

                FloatVector separation = FloatVector.fromArray(SPECIES, s.separation, pointIndex * WIDTH);
                VectorMask<Float> positive = separation.compare(GT, FloatVector.zero(SPECIES));
                FloatVector velocityBias = biasRate.mul(separation).max(-world.contactSpeed);
                velocityBias = useBias ? velocityBias.blend(separation.mul(inverseStep), positive)
                        : FloatVector.zero(SPECIES).max(separation.mul(inverseStep));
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

                FloatVector oldImpulse = FloatVector.fromArray(SPECIES, pointData.normalImpulse, start);
                FloatVector negImpulse = FloatVector.fromArray(SPECIES, pointData.normalMass, start)
                        .mul(pointMassScale.mul(vn).add(velocityBias))
                        .add(pointImpulseScale.mul(oldImpulse));
                FloatVector deltaImpulse = negImpulse.neg().max(oldImpulse.neg());
                FloatVector newImpulse = oldImpulse.add(deltaImpulse);
                newImpulse.intoArray(pointData.normalImpulse, start);
                if (!useBias) {
                    FloatVector.fromArray(SPECIES, pointData.totalNormalImpulse, start).add(newImpulse)
                            .intoArray(pointData.totalNormalImpulse, start);
                    totalNormalImpulse = totalNormalImpulse.add(newImpulse);
                    totalTwistLimit = totalTwistLimit
                            .add(FloatVector.fromArray(SPECIES, pointData.leverArm, start).mul(newImpulse));
                }
                linearNormalVelocity = linearNormalVelocity.add(invMassA.add(invMassB).mul(deltaImpulse));
                manifoldImpulse = manifoldImpulse.add(deltaImpulse);
                wAx = wAx.sub(deltaImpulse.mul(gAx));
                wAy = wAy.sub(deltaImpulse.mul(gAy));
                wAz = wAz.sub(deltaImpulse.mul(gAz));
                wBx = wBx.add(deltaImpulse.mul(gBx));
                wBy = wBy.add(deltaImpulse.mul(gBy));
                wBz = wBz.add(deltaImpulse.mul(gBz));
            }

            if (!useBias) {
                FloatVector rollingResistance = FloatVector.fromArray(SPECIES, p.rollingResistance, start);
                VectorMask<Float> rollingMask = rollingResistance.compare(GT, FloatVector.zero(SPECIES));
                if (rollingMask.anyTrue()) {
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
                    FloatVector oldX = FloatVector.fromArray(SPECIES, p.rollingImpulse.x, start);
                    FloatVector oldY = FloatVector.fromArray(SPECIES, p.rollingImpulse.y, start);
                    FloatVector oldZ = FloatVector.fromArray(SPECIES, p.rollingImpulse.z, start);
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
                    nextX.intoArray(p.rollingImpulse.x, start);
                    nextY.intoArray(p.rollingImpulse.y, start);
                    nextZ.intoArray(p.rollingImpulse.z, start);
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
                FloatVector oldTwist = FloatVector.fromArray(SPECIES, p.twistImpulse, start);
                FloatVector twistDelta = FloatVector.fromArray(SPECIES, p.twistMass, start).mul(twistSpeed)
                        .neg();
                twistDelta = maxTwist.neg().sub(oldTwist).max(twistDelta.min(maxTwist.sub(oldTwist)));
                oldTwist.add(twistDelta).intoArray(p.twistImpulse, start);
                wAx = wAx.sub(twistDelta.mul(ia00.mul(nx).add(ia01.mul(ny).add(ia02.mul(nz)))));
                wAy = wAy.sub(twistDelta.mul(ia01.mul(nx).add(ia11.mul(ny).add(ia12.mul(nz)))));
                wAz = wAz.sub(twistDelta.mul(ia02.mul(nx).add(ia12.mul(ny).add(ia22.mul(nz)))));
                wBx = wBx.add(twistDelta.mul(ib00.mul(nx).add(ib01.mul(ny).add(ib02.mul(nz)))));
                wBy = wBy.add(twistDelta.mul(ib01.mul(nx).add(ib11.mul(ny).add(ib12.mul(nz)))));
                wBz = wBz.add(twistDelta.mul(ib02.mul(nx).add(ib12.mul(ny).add(ib22.mul(nz)))));

                FloatVector t1x = FloatVector.fromArray(SPECIES, p.tangent1.x, start);
                FloatVector t1y = FloatVector.fromArray(SPECIES, p.tangent1.y, start);
                FloatVector t1z = FloatVector.fromArray(SPECIES, p.tangent1.z, start);
                FloatVector t2x = FloatVector.fromArray(SPECIES, p.tangent2.x, start);
                FloatVector t2y = FloatVector.fromArray(SPECIES, p.tangent2.y, start);
                FloatVector t2z = FloatVector.fromArray(SPECIES, p.tangent2.z, start);
                FloatVector rAx = FloatVector.fromArray(SPECIES, p.centerA.x, start);
                FloatVector rAy = FloatVector.fromArray(SPECIES, p.centerA.y, start);
                FloatVector rAz = FloatVector.fromArray(SPECIES, p.centerA.z, start);
                FloatVector rBx = FloatVector.fromArray(SPECIES, p.centerB.x, start);
                FloatVector rBy = FloatVector.fromArray(SPECIES, p.centerB.y, start);
                FloatVector rBz = FloatVector.fromArray(SPECIES, p.centerB.z, start);
                FloatVector angularX = wBy.mul(rBz).sub(wBz.mul(rBy)).sub(wAy.mul(rAz).sub(wAz.mul(rAy)));
                FloatVector angularY = wBz.mul(rBx).sub(wBx.mul(rBz)).sub(wAz.mul(rAx).sub(wAx.mul(rAz)));
                FloatVector angularZ = wBx.mul(rBy).sub(wBy.mul(rBx)).sub(wAx.mul(rAy).sub(wAy.mul(rAx)));
                FloatVector vt1 = linearTangentVelocity1
                        .add(angularX.mul(t1x).add(angularY.mul(t1y)).add(angularZ.mul(t1z)));
                FloatVector vt2 = linearTangentVelocity2
                        .add(angularX.mul(t2x).add(angularY.mul(t2y)).add(angularZ.mul(t2z)));
                FloatVector tm00 = FloatVector.fromArray(SPECIES, p.tangentMass.m00, start);
                FloatVector tm01 = FloatVector.fromArray(SPECIES, p.tangentMass.m01, start);
                FloatVector tm11 = FloatVector.fromArray(SPECIES, p.tangentMass.m11, start);
                FloatVector delta1 = tm00.mul(vt1).add(tm01.mul(vt2)).neg();
                FloatVector delta2 = tm01.mul(vt1).add(tm11.mul(vt2)).neg();
                FloatVector old1 = FloatVector.fromArray(SPECIES, p.frictionImpulse1, start);
                FloatVector old2 = FloatVector.fromArray(SPECIES, p.frictionImpulse2, start);
                FloatVector next1 = old1.add(delta1);
                FloatVector next2 = old2.add(delta2);
                FloatVector maxFriction = FloatVector.fromArray(SPECIES, p.friction, start)
                        .mul(totalNormalImpulse);
                FloatVector lengthSquared = next1.mul(next1).add(next2.mul(next2));
                VectorMask<Float> clampMask = lengthSquared.compare(GT, maxFriction.mul(maxFriction));
                FloatVector normalize = maxFriction.div(lengthSquared.lanewise(
                        jdk.incubator.vector.VectorOperators.SQRT)
                        .add(FloatVector.broadcast(SPECIES, Math.ulp(1f))));
                FloatVector scale = FloatVector.broadcast(SPECIES, 1f).blend(normalize, clampMask);
                next1 = next1.mul(scale);
                next2 = next2.mul(scale);
                next1.intoArray(p.frictionImpulse1, start);
                next2.intoArray(p.frictionImpulse2, start);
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
            } else {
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
            scatterBodyArrays(p, start, s);
            start += WIDTH;
        }
    }

    private static void solveWideRange(B3WorldPort.WorldSlot world,
            PreparedColor p,
            int start,
            int end,
            float inverseStep,
            boolean useBias,
            Scratch s) {
        if (p.current) {
            solveCurrentWideRange(world, p, start, end, inverseStep, useBias, s);
            return;
        }
        if (useBias) {
            solveBiasedWideRange(world, p, start, end, inverseStep, s);
            return;
        }
        while (start < end) {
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
            if (p.useBodyStore) {
                gatherBodyStore(p, start, s);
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
            } else {
                gatherBodyStates(p, start, s);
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
            }
            computeWideSeparations(p, start, s);

            FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, start);
            FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, start);
            FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, start);
            FloatVector invMassA = FloatVector.fromArray(SPECIES, p.invMassA, start);
            FloatVector invMassB = FloatVector.fromArray(SPECIES, p.invMassB, start);
            FloatVector softMass = useBias ? FloatVector.fromArray(SPECIES, p.softMass, start)
                    : FloatVector.broadcast(SPECIES, 1f);
            FloatVector impulseScale = useBias ? FloatVector.fromArray(SPECIES, p.impulseScale, start)
                    : FloatVector.zero(SPECIES);
            FloatVector biasRate = useBias ? FloatVector.fromArray(SPECIES, p.biasRate, start).mul(softMass)
                    : FloatVector.zero(SPECIES);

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

            FloatVector totalNormalImpulse = FloatVector.zero(SPECIES);
            FloatVector totalTwistLimit = FloatVector.zero(SPECIES);
            int maxPointCount = p.maxPointCount[start] & 0xff;
            for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
                PointSoa pointData = p.points[pointIndex];

                FloatVector rAx = FloatVector.fromArray(SPECIES, pointData.rA.x, start);
                FloatVector rAy = FloatVector.fromArray(SPECIES, pointData.rA.y, start);
                FloatVector rAz = FloatVector.fromArray(SPECIES, pointData.rA.z, start);
                FloatVector rBx = FloatVector.fromArray(SPECIES, pointData.rB.x, start);
                FloatVector rBy = FloatVector.fromArray(SPECIES, pointData.rB.y, start);
                FloatVector rBz = FloatVector.fromArray(SPECIES, pointData.rB.z, start);

                FloatVector separation = FloatVector.fromArray(SPECIES, s.separation, pointIndex * WIDTH);
                VectorMask<Float> positive = separation.compare(GT, FloatVector.zero(SPECIES));
                FloatVector velocityBias = biasRate.mul(separation).max(-world.contactSpeed);
                velocityBias = velocityBias.blend(separation.mul(inverseStep), positive);
                FloatVector pointMassScale = softMass.blend(FloatVector.broadcast(SPECIES, 1f), positive);
                FloatVector pointImpulseScale = impulseScale.blend(FloatVector.zero(SPECIES), positive);

                FloatVector vrAx = vAx.add(wAy.mul(rAz).sub(wAz.mul(rAy)));
                FloatVector vrAy = vAy.add(wAz.mul(rAx).sub(wAx.mul(rAz)));
                FloatVector vrAz = vAz.add(wAx.mul(rAy).sub(wAy.mul(rAx)));
                FloatVector vrBx = vBx.add(wBy.mul(rBz).sub(wBz.mul(rBy)));
                FloatVector vrBy = vBy.add(wBz.mul(rBx).sub(wBx.mul(rBz)));
                FloatVector vrBz = vBz.add(wBx.mul(rBy).sub(wBy.mul(rBx)));
                FloatVector vn = vrBx.sub(vrAx).mul(nx)
                        .add(vrBy.sub(vrAy).mul(ny)).add(vrBz.sub(vrAz).mul(nz));

                FloatVector oldImpulse = FloatVector.fromArray(SPECIES, pointData.normalImpulse, start);
                FloatVector negImpulse = FloatVector.fromArray(SPECIES, pointData.normalMass, start)
                        .mul(pointMassScale.mul(vn).add(velocityBias))
                        .add(pointImpulseScale.mul(oldImpulse));
                FloatVector newImpulse = oldImpulse.sub(negImpulse).max(FloatVector.zero(SPECIES));
                FloatVector deltaImpulse = newImpulse.sub(oldImpulse);
                newImpulse.intoArray(pointData.normalImpulse, start);
                FloatVector.fromArray(SPECIES, pointData.totalNormalImpulse, start).add(newImpulse)
                        .intoArray(pointData.totalNormalImpulse, start);
                totalNormalImpulse = totalNormalImpulse.add(newImpulse);
                totalTwistLimit = totalTwistLimit.add(
                        FloatVector.fromArray(SPECIES, pointData.leverArm, start).mul(newImpulse));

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

            if (!useBias) {
                FloatVector rollingResistance = FloatVector.fromArray(SPECIES, p.rollingResistance, start);
                VectorMask<Float> rollingMask = rollingResistance.compare(GT, FloatVector.zero(SPECIES));
                if (rollingMask.anyTrue()) {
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
                    FloatVector oldX = FloatVector.fromArray(SPECIES, p.rollingImpulse.x, start);
                    FloatVector oldY = FloatVector.fromArray(SPECIES, p.rollingImpulse.y, start);
                    FloatVector oldZ = FloatVector.fromArray(SPECIES, p.rollingImpulse.z, start);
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
                    scale = FloatVector.zero(SPECIES).blend(scale, rollingMask);
                    nextX = nextX.mul(scale);
                    nextY = nextY.mul(scale);
                    nextZ = nextZ.mul(scale);
                    nextX.intoArray(p.rollingImpulse.x, start);
                    nextY.intoArray(p.rollingImpulse.y, start);
                    nextZ.intoArray(p.rollingImpulse.z, start);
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
                FloatVector oldTwist = FloatVector.fromArray(SPECIES, p.twistImpulse, start);
                FloatVector nextTwist = oldTwist
                        .sub(FloatVector.fromArray(SPECIES, p.twistMass, start).mul(twistSpeed));
                nextTwist = nextTwist.max(maxTwist.neg()).min(maxTwist);
                nextTwist.intoArray(p.twistImpulse, start);
                FloatVector twistDelta = nextTwist.sub(oldTwist);
                FloatVector lx = twistDelta.mul(nx);
                FloatVector ly = twistDelta.mul(ny);
                FloatVector lz = twistDelta.mul(nz);
                wAx = wAx.sub(ia00.mul(lx).add(ia01.mul(ly).add(ia02.mul(lz))));
                wAy = wAy.sub(ia01.mul(lx).add(ia11.mul(ly).add(ia12.mul(lz))));
                wAz = wAz.sub(ia02.mul(lx).add(ia12.mul(ly).add(ia22.mul(lz))));
                wBx = wBx.add(ib00.mul(lx).add(ib01.mul(ly).add(ib02.mul(lz))));
                wBy = wBy.add(ib01.mul(lx).add(ib11.mul(ly).add(ib12.mul(lz))));
                wBz = wBz.add(ib02.mul(lx).add(ib12.mul(ly).add(ib22.mul(lz))));

                FloatVector t1x = FloatVector.fromArray(SPECIES, p.tangent1.x, start);
                FloatVector t1y = FloatVector.fromArray(SPECIES, p.tangent1.y, start);
                FloatVector t1z = FloatVector.fromArray(SPECIES, p.tangent1.z, start);
                FloatVector t2x = FloatVector.fromArray(SPECIES, p.tangent2.x, start);
                FloatVector t2y = FloatVector.fromArray(SPECIES, p.tangent2.y, start);
                FloatVector t2z = FloatVector.fromArray(SPECIES, p.tangent2.z, start);
                FloatVector rAx = FloatVector.fromArray(SPECIES, p.centerA.x, start);
                FloatVector rAy = FloatVector.fromArray(SPECIES, p.centerA.y, start);
                FloatVector rAz = FloatVector.fromArray(SPECIES, p.centerA.z, start);
                FloatVector rBx = FloatVector.fromArray(SPECIES, p.centerB.x, start);
                FloatVector rBy = FloatVector.fromArray(SPECIES, p.centerB.y, start);
                FloatVector rBz = FloatVector.fromArray(SPECIES, p.centerB.z, start);
                FloatVector vrAx = vAx.add(wAy.mul(rAz).sub(wAz.mul(rAy)));
                FloatVector vrAy = vAy.add(wAz.mul(rAx).sub(wAx.mul(rAz)));
                FloatVector vrAz = vAz.add(wAx.mul(rAy).sub(wAy.mul(rAx)));
                FloatVector vrBx = vBx.add(wBy.mul(rBz).sub(wBz.mul(rBy)));
                FloatVector vrBy = vBy.add(wBz.mul(rBx).sub(wBx.mul(rBz)));
                FloatVector vrBz = vBz.add(wBx.mul(rBy).sub(wBy.mul(rBx)));
                FloatVector relX = vrBx.sub(vrAx);
                FloatVector relY = vrBy.sub(vrAy);
                FloatVector relZ = vrBz.sub(vrAz);
                FloatVector vt1 = relX.mul(t1x).add(relY.mul(t1y)).add(relZ.mul(t1z))
                        .sub(FloatVector.fromArray(SPECIES, p.tangentVelocity1, start));
                FloatVector vt2 = relX.mul(t2x).add(relY.mul(t2y)).add(relZ.mul(t2z))
                        .sub(FloatVector.fromArray(SPECIES, p.tangentVelocity2, start));
                FloatVector tm00 = FloatVector.fromArray(SPECIES, p.tangentMass.m00, start);
                FloatVector tm01 = FloatVector.fromArray(SPECIES, p.tangentMass.m01, start);
                FloatVector tm11 = FloatVector.fromArray(SPECIES, p.tangentMass.m11, start);
                FloatVector delta1 = tm00.mul(vt1).add(tm01.mul(vt2)).neg();
                FloatVector delta2 = tm01.mul(vt1).add(tm11.mul(vt2)).neg();
                FloatVector old1 = FloatVector.fromArray(SPECIES, p.frictionImpulse1, start);
                FloatVector old2 = FloatVector.fromArray(SPECIES, p.frictionImpulse2, start);
                FloatVector next1 = old1.add(delta1);
                FloatVector next2 = old2.add(delta2);
                FloatVector maxFriction = FloatVector.fromArray(SPECIES, p.friction, start)
                        .mul(totalNormalImpulse);
                FloatVector lengthSquared = next1.mul(next1).add(next2.mul(next2));
                VectorMask<Float> clampMask = lengthSquared.compare(GT, maxFriction.mul(maxFriction));
                FloatVector normalize = maxFriction.div(lengthSquared.lanewise(
                        jdk.incubator.vector.VectorOperators.SQRT)
                        .add(FloatVector.broadcast(SPECIES, Math.ulp(1f))));
                FloatVector scale = FloatVector.broadcast(SPECIES, 1f).blend(normalize, clampMask);
                next1 = next1.mul(scale);
                next2 = next2.mul(scale);
                next1.intoArray(p.frictionImpulse1, start);
                next2.intoArray(p.frictionImpulse2, start);
                delta1 = next1.sub(old1);
                delta2 = next2.sub(old2);
                FloatVector px = delta1.mul(t1x).add(delta2.mul(t2x));
                FloatVector py = delta1.mul(t1y).add(delta2.mul(t2y));
                FloatVector pz = delta1.mul(t1z).add(delta2.mul(t2z));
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
            scatterBodyArrays(p, start, s);
            start += WIDTH;
        }
    }

    private static void solveFrictionOnlySoa(PreparedColor p, int start, int end) {
        for (int index = start; index < end; ++index) {
            B3WorldPort.ContactConstraint constraint = p.constraints[index];
            B3WorldPort.ManifoldConstraint manifold = constraint.manifolds[0];
            float totalNormalImpulse = 0.0f;
            float totalTwistLimit = 0.0f;
            for (B3WorldPort.ConstraintPoint point : manifold.points) {
                totalNormalImpulse += point.normalImpulse;
                totalTwistLimit += point.leverArm * point.normalImpulse;
            }
            solveFrictionSoa(p, index, constraint, manifold, totalNormalImpulse, totalTwistLimit);
        }
    }

    private static void solveNormalSoa(B3WorldPort.WorldSlot world, PreparedColor p, int start,
            int end, float inverseStep, boolean useBias) {
        B3WorldPort.SolverBodyStore store = p.bodyStore;
        for (int index = start; index < end; ++index) {
            B3WorldPort.ContactConstraint c = p.constraints[index];
            B3WorldPort.ManifoldConstraint mc = c.manifolds[0];
            int slotA = p.indexA[index];
            int slotB = p.indexB[index];
            float dpX = store.deltaPositionX[slotB] - store.deltaPositionX[slotA];
            float dpY = store.deltaPositionY[slotB] - store.deltaPositionY[slotA];
            float dpZ = store.deltaPositionZ[slotB] - store.deltaPositionZ[slotA];
            float qaX = store.deltaRotationX[slotA];
            float qaY = store.deltaRotationY[slotA];
            float qaZ = store.deltaRotationZ[slotA];
            float qaS = store.deltaRotationS[slotA];
            float qbX = store.deltaRotationX[slotB];
            float qbY = store.deltaRotationY[slotB];
            float qbZ = store.deltaRotationZ[slotB];
            float qbS = store.deltaRotationS[slotB];
            for (B3WorldPort.ConstraintPoint cp : mc.points) {
                float t1Ax = qaY * cp.rA.z - qaZ * cp.rA.y;
                float t1Ay = qaZ * cp.rA.x - qaX * cp.rA.z;
                float t1Az = qaX * cp.rA.y - qaY * cp.rA.x;
                float t2Ax = t1Ax + qaS * cp.rA.x;
                float t2Ay = t1Ay + qaS * cp.rA.y;
                float t2Az = t1Az + qaS * cp.rA.z;
                float rotatedAx = cp.rA.x + 2.0f * (qaY * t2Az - qaZ * t2Ay);
                float rotatedAy = cp.rA.y + 2.0f * (qaZ * t2Ax - qaX * t2Az);
                float rotatedAz = cp.rA.z + 2.0f * (qaX * t2Ay - qaY * t2Ax);
                float t1Bx = qbY * cp.rB.z - qbZ * cp.rB.y;
                float t1By = qbZ * cp.rB.x - qbX * cp.rB.z;
                float t1Bz = qbX * cp.rB.y - qbY * cp.rB.x;
                float t2Bx = t1Bx + qbS * cp.rB.x;
                float t2By = t1By + qbS * cp.rB.y;
                float t2Bz = t1Bz + qbS * cp.rB.z;
                float rotatedBx = cp.rB.x + 2.0f * (qbY * t2Bz - qbZ * t2By);
                float rotatedBy = cp.rB.y + 2.0f * (qbZ * t2Bx - qbX * t2Bz);
                float rotatedBz = cp.rB.z + 2.0f * (qbX * t2By - qbY * t2Bx);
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
                    velocityBias = softBias >= -world.contactSpeed ? softBias : -world.contactSpeed;
                    massScale = c.softness.massScale;
                    impulseScale = c.softness.impulseScale;
                }
                float vn = relativeVelocityAlongSoa(p, index, cp.rA, cp.rB, mc.normal);
                float negImpulse = cp.normalMass * (massScale * vn + velocityBias)
                        + impulseScale * cp.normalImpulse;
                float candidate = cp.normalImpulse - negImpulse;
                float newImpulse = candidate >= 0.0f ? candidate : 0.0f;
                float deltaImpulse = newImpulse - cp.normalImpulse;
                cp.normalImpulse = newImpulse;
                cp.totalNormalImpulse += newImpulse;
                applyLinearImpulseSoa(p, index, c, cp.rA, cp.rB,
                        deltaImpulse * mc.normal.x, deltaImpulse * mc.normal.y,
                        deltaImpulse * mc.normal.z);
            }
        }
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

    private static void solveFrictionSoa(PreparedColor p, int index,
            B3WorldPort.ContactConstraint c,
            B3WorldPort.ManifoldConstraint mc,
            float totalNormalImpulse, float totalTwistLimit) {
        B3WorldPort.SolverBodyStore store = p.bodyStore;
        int slotA = p.indexA[index];
        int slotB = p.indexB[index];
        float wAx = store.angularVelocityX[slotA];
        float wAy = store.angularVelocityY[slotA];
        float wAz = store.angularVelocityZ[slotA];
        float wBx = store.angularVelocityX[slotB];
        float wBy = store.angularVelocityY[slotB];
        float wBz = store.angularVelocityZ[slotB];

        if (c.rollingResistance > 0.0f) {
            float dx = c.rollingMass.cx.x * (wAx - wBx)
                    + (c.rollingMass.cx.y * (wAy - wBy) + c.rollingMass.cx.z * (wAz - wBz));
            float dy = c.rollingMass.cx.y * (wAx - wBx)
                    + (c.rollingMass.cy.y * (wAy - wBy) + c.rollingMass.cy.z * (wAz - wBz));
            float dz = c.rollingMass.cx.z * (wAx - wBx)
                    + (c.rollingMass.cy.z * (wAy - wBy) + c.rollingMass.cz.z * (wAz - wBz));
            float oldX = mc.rollingImpulse.x;
            float oldY = mc.rollingImpulse.y;
            float oldZ = mc.rollingImpulse.z;
            float nextX = oldX + dx;
            float nextY = oldY + dy;
            float nextZ = oldZ + dz;
            float maxImpulse = c.rollingResistance * totalNormalImpulse;
            float lengthSquared = nextX * nextX + nextY * nextY + nextZ * nextZ;
            if (lengthSquared > Math.ulp(1.0f) + maxImpulse * maxImpulse) {
                float scale = maxImpulse / ((float) Math.sqrt(lengthSquared) + Math.ulp(1.0f));
                nextX *= scale;
                nextY *= scale;
                nextZ *= scale;
            }
            mc.rollingImpulse.set(nextX, nextY, nextZ);
            applyAngularImpulseSoa(p, index, c, nextX - oldX, nextY - oldY, nextZ - oldZ);
            wAx = store.angularVelocityX[slotA];
            wAy = store.angularVelocityY[slotA];
            wAz = store.angularVelocityZ[slotA];
            wBx = store.angularVelocityX[slotB];
            wBy = store.angularVelocityY[slotB];
            wBz = store.angularVelocityZ[slotB];
        }

        float twistSpeed = mc.normal.x * (wBx - wAx) + mc.normal.y * (wBy - wAy)
                + mc.normal.z * (wBz - wAz);
        float maxTwist = c.friction * totalTwistLimit;
        float oldTwist = mc.twistImpulse;
        float candidate = oldTwist - mc.twistMass * twistSpeed;
        float clamped = candidate <= maxTwist ? candidate : maxTwist;
        mc.twistImpulse = clamped <= -maxTwist ? -maxTwist : clamped;
        float appliedTwist = mc.twistImpulse - oldTwist;
        applyAngularImpulseSoa(p, index, c, appliedTwist * mc.normal.x,
                appliedTwist * mc.normal.y, appliedTwist * mc.normal.z);

        float vAx = store.linearVelocityX[slotA];
        float vAy = store.linearVelocityY[slotA];
        float vAz = store.linearVelocityZ[slotA];
        wAx = store.angularVelocityX[slotA];
        wAy = store.angularVelocityY[slotA];
        wAz = store.angularVelocityZ[slotA];
        float vBx = store.linearVelocityX[slotB];
        float vBy = store.linearVelocityY[slotB];
        float vBz = store.linearVelocityZ[slotB];
        wBx = store.angularVelocityX[slotB];
        wBy = store.angularVelocityY[slotB];
        wBz = store.angularVelocityZ[slotB];
        float vrAx = vAx + (wAy * mc.originA.z - wAz * mc.originA.y);
        float vrAy = vAy + (wAz * mc.originA.x - wAx * mc.originA.z);
        float vrAz = vAz + (wAx * mc.originA.y - wAy * mc.originA.x);
        float vrBx = vBx + (wBy * mc.originB.z - wBz * mc.originB.y);
        float vrBy = vBy + (wBz * mc.originB.x - wBx * mc.originB.z);
        float vrBz = vBz + (wBx * mc.originB.y - wBy * mc.originB.x);
        float relativeX = vrBx - vrAx;
        float relativeY = vrBy - vrAy;
        float relativeZ = vrBz - vrAz;
        float tangentSpeedX = relativeX * mc.tangent1.x + relativeY * mc.tangent1.y
                + relativeZ * mc.tangent1.z - mc.tangentVelocity1;
        float tangentSpeedY = relativeX * mc.tangent2.x + relativeY * mc.tangent2.y
                + relativeZ * mc.tangent2.z - mc.tangentVelocity2;
        float tmX = mc.tangentMass.cx.x * tangentSpeedX + mc.tangentMass.cy.x * tangentSpeedY;
        float tmY = mc.tangentMass.cx.y * tangentSpeedX + mc.tangentMass.cy.y * tangentSpeedY;
        float nextX = mc.frictionImpulse.x - tmX;
        float nextY = mc.frictionImpulse.y - tmY;
        float maxFriction = c.friction * totalNormalImpulse;
        float lengthSquared = nextX * nextX + nextY * nextY;
        if (lengthSquared > maxFriction * maxFriction) {
            float scale = maxFriction / ((float) Math.sqrt(lengthSquared) + Math.ulp(1.0f));
            nextX *= scale;
            nextY *= scale;
        }
        float deltaX = nextX - mc.frictionImpulse.x;
        float deltaY = nextY - mc.frictionImpulse.y;
        mc.frictionImpulse.x = nextX;
        mc.frictionImpulse.y = nextY;
        applyLinearImpulseSoa(p, index, c, mc.originA, mc.originB,
                deltaX * mc.tangent1.x + deltaY * mc.tangent2.x,
                deltaX * mc.tangent1.y + deltaY * mc.tangent2.y,
                deltaX * mc.tangent1.z + deltaY * mc.tangent2.z);
    }

    private static void applyRestitutionSoa(B3WorldPort.WorldSlot world, PreparedColor p,
            int start, int end) {
        for (int index = start; index < end; ++index) {
            B3WorldPort.ContactConstraint c = p.constraints[index];
            if (c.restitution == 0.0f) {
                continue;
            }
            B3WorldPort.ManifoldConstraint mc = c.manifolds[0];
            for (B3WorldPort.ConstraintPoint cp : mc.points) {
                if (cp.relativeVelocity > -world.restitutionThreshold
                        || cp.totalNormalImpulse == 0.0f) {
                    continue;
                }
                float vn = relativeVelocityAlongSoa(p, index, cp.rA, cp.rB, mc.normal);
                float negImpulse = cp.normalMass * (vn + c.restitution * cp.relativeVelocity);
                float next = Math.max(cp.normalImpulse - negImpulse, 0.0f);
                float impulse = next - cp.normalImpulse;
                cp.normalImpulse = next;
                cp.totalNormalImpulse += impulse;
                applyLinearImpulseSoa(p, index, c, cp.rA, cp.rB, impulse * mc.normal.x,
                        impulse * mc.normal.y, impulse * mc.normal.z);
            }
        }
    }

    private static void applyCurrentRestitutionWideRange(B3WorldPort.WorldSlot world, PreparedColor p,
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
            computeWideSeparations(p, start, s);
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
            FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, start);
            FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, start);
            FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, start);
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
            int maxPointCount = p.maxPointCount[start] & 0xff;
            for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
                PointSoa point = p.points[pointIndex];
                FloatVector relativeVelocity = FloatVector.fromArray(SPECIES, point.relativeVelocity, start);
                FloatVector totalImpulse = FloatVector.fromArray(SPECIES, point.totalNormalImpulse, start);
                FloatVector restitutionImpulse = FloatVector.fromArray(SPECIES, point.restitutionImpulse,
                        start);
                FloatVector compression = totalImpulse.sub(restitutionImpulse);
                VectorMask<Float> armed = restitution.compare(GT, FloatVector.zero(SPECIES))
                        .and(relativeVelocity.compare(jdk.incubator.vector.VectorOperators.LT,
                                -world.restitutionThreshold))
                        .and(compression.compare(GT, FloatVector.zero(SPECIES)));
                FloatVector mass = FloatVector.fromArray(SPECIES, point.normalMass, start);
                if (!world.enableRestitutionPropagation) {
                    mass = mass.blend(FloatVector.zero(SPECIES), noRestitution);
                }
                FloatVector velocityBias = FloatVector.zero(SPECIES)
                        .max(FloatVector.fromArray(SPECIES, s.separation, pointIndex * WIDTH)
                                .mul(world.lastInvH))
                        .blend(restitution.mul(relativeVelocity), armed);
                FloatVector rAx = FloatVector.fromArray(SPECIES, point.rA.x, start);
                FloatVector rAy = FloatVector.fromArray(SPECIES, point.rA.y, start);
                FloatVector rAz = FloatVector.fromArray(SPECIES, point.rA.z, start);
                FloatVector rBx = FloatVector.fromArray(SPECIES, point.rB.x, start);
                FloatVector rBy = FloatVector.fromArray(SPECIES, point.rB.y, start);
                FloatVector rBz = FloatVector.fromArray(SPECIES, point.rB.z, start);
                FloatVector vrAx = vAx.add(wAy.mul(rAz).sub(wAz.mul(rAy)));
                FloatVector vrAy = vAy.add(wAz.mul(rAx).sub(wAx.mul(rAz)));
                FloatVector vrAz = vAz.add(wAx.mul(rAy).sub(wAy.mul(rAx)));
                FloatVector vrBx = vBx.add(wBy.mul(rBz).sub(wBz.mul(rBy)));
                FloatVector vrBy = vBy.add(wBz.mul(rBx).sub(wBx.mul(rBz)));
                FloatVector vrBz = vBz.add(wBx.mul(rBy).sub(wBy.mul(rBx)));
                FloatVector vn = vrBx.sub(vrAx).mul(nx)
                        .add(vrBy.sub(vrAy).mul(ny)).add(vrBz.sub(vrAz).mul(nz));
                FloatVector negImpulse = mass.mul(vn.add(velocityBias));
                FloatVector oldImpulse = FloatVector.fromArray(SPECIES, point.normalImpulse, start);
                FloatVector nextImpulse = oldImpulse.sub(negImpulse).max(FloatVector.zero(SPECIES));
                FloatVector deltaImpulse = nextImpulse.sub(oldImpulse);
                FloatVector approach = mass.mul(vn).neg().max(FloatVector.zero(SPECIES))
                        .min(deltaImpulse.max(FloatVector.zero(SPECIES)));
                FloatVector allowance = restitution.mul(compression.add(approach)).sub(restitutionImpulse);
                deltaImpulse = deltaImpulse.blend(
                        deltaImpulse.min(approach.add(allowance.max(FloatVector.zero(SPECIES)))), armed);
                oldImpulse.add(deltaImpulse).intoArray(point.normalImpulse, start);
                restitutionImpulse.add(deltaImpulse.sub(approach)).intoArray(point.restitutionImpulse, start);
                totalImpulse.add(deltaImpulse).intoArray(point.totalNormalImpulse, start);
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

    private static void applyRestitutionWideRange(B3WorldPort.WorldSlot world, PreparedColor p,
            int start, int end, Scratch s) {
        if (p.current) {
            applyCurrentRestitutionWideRange(world, p, start, end, s);
            return;
        }
        while (start < end) {
            FloatVector restitution = FloatVector.fromArray(SPECIES, p.restitution, start);
            if (restitution.compare(EQ, FloatVector.zero(SPECIES)).allTrue()) {
                start += WIDTH;
                continue;
            }
            if (p.useBodyStore) {
                gatherBodyVelocitiesStore(p, start, s);
            } else {
                gatherBodyVelocitiesStates(p, start, s);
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
            FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, start);
            FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, start);
            FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, start);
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
            int maxPointCount = p.maxPointCount[start] & 0xff;
            for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
                PointSoa point = p.points[pointIndex];
                FloatVector relativeVelocity = FloatVector.fromArray(SPECIES, point.relativeVelocity, start);
                FloatVector totalImpulse = FloatVector.fromArray(SPECIES, point.totalNormalImpulse, start);
                VectorMask<Float> disabled = relativeVelocity.add(world.restitutionThreshold)
                        .compare(GT, FloatVector.zero(SPECIES))
                        .or(totalImpulse.compare(EQ, FloatVector.zero(SPECIES))).or(noRestitution);
                FloatVector mass = FloatVector.fromArray(SPECIES, point.normalMass, start)
                        .blend(FloatVector.zero(SPECIES), disabled);
                FloatVector rAx = FloatVector.fromArray(SPECIES, point.rA.x, start);
                FloatVector rAy = FloatVector.fromArray(SPECIES, point.rA.y, start);
                FloatVector rAz = FloatVector.fromArray(SPECIES, point.rA.z, start);
                FloatVector rBx = FloatVector.fromArray(SPECIES, point.rB.x, start);
                FloatVector rBy = FloatVector.fromArray(SPECIES, point.rB.y, start);
                FloatVector rBz = FloatVector.fromArray(SPECIES, point.rB.z, start);
                FloatVector vrAx = vAx.add(wAy.mul(rAz).sub(wAz.mul(rAy)));
                FloatVector vrAy = vAy.add(wAz.mul(rAx).sub(wAx.mul(rAz)));
                FloatVector vrAz = vAz.add(wAx.mul(rAy).sub(wAy.mul(rAx)));
                FloatVector vrBx = vBx.add(wBy.mul(rBz).sub(wBz.mul(rBy)));
                FloatVector vrBy = vBy.add(wBz.mul(rBx).sub(wBx.mul(rBz)));
                FloatVector vrBz = vBz.add(wBx.mul(rBy).sub(wBy.mul(rBx)));
                FloatVector vn = vrBx.sub(vrAx).mul(nx)
                        .add(vrBy.sub(vrAy).mul(ny)).add(vrBz.sub(vrAz).mul(nz));
                FloatVector negImpulse = mass.mul(vn.add(restitution.mul(relativeVelocity)));
                FloatVector oldImpulse = FloatVector.fromArray(SPECIES, point.normalImpulse, start);
                FloatVector nextImpulse = oldImpulse.sub(negImpulse).max(FloatVector.zero(SPECIES));
                FloatVector deltaImpulse = nextImpulse.sub(oldImpulse);
                nextImpulse.intoArray(point.normalImpulse, start);
                totalImpulse.add(deltaImpulse).intoArray(point.totalNormalImpulse, start);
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

    private static float relativeVelocityAlongSoa(PreparedColor p, int index, b3Vec3 rA,
            b3Vec3 rB, b3Vec3 axis) {
        B3WorldPort.SolverBodyStore store = p.bodyStore;
        int slotA = p.indexA[index];
        int slotB = p.indexB[index];
        float vAx = store.linearVelocityX[slotA];
        float vAy = store.linearVelocityY[slotA];
        float vAz = store.linearVelocityZ[slotA];
        float wAx = store.angularVelocityX[slotA];
        float wAy = store.angularVelocityY[slotA];
        float wAz = store.angularVelocityZ[slotA];
        float vBx = store.linearVelocityX[slotB];
        float vBy = store.linearVelocityY[slotB];
        float vBz = store.linearVelocityZ[slotB];
        float wBx = store.angularVelocityX[slotB];
        float wBy = store.angularVelocityY[slotB];
        float wBz = store.angularVelocityZ[slotB];
        float ax = vAx + (wAy * rA.z - wAz * rA.y);
        float ay = vAy + (wAz * rA.x - wAx * rA.z);
        float az = vAz + (wAx * rA.y - wAy * rA.x);
        float bx = vBx + (wBy * rB.z - wBz * rB.y);
        float by = vBy + (wBz * rB.x - wBx * rB.z);
        float bz = vBz + (wBx * rB.y - wBy * rB.x);
        return (bx - ax) * axis.x + (by - ay) * axis.y + (bz - az) * axis.z;
    }

    private static void applyLinearImpulseSoa(PreparedColor p, int index,
            B3WorldPort.ContactConstraint c, b3Vec3 rA,
            b3Vec3 rB, float px, float py, float pz) {
        B3WorldPort.SolverBodyStore store = p.bodyStore;
        int slotA = p.indexA[index];
        if (slotA != 0 && c.bodyA.type == b3_dynamicBody) {
            store.linearVelocityX[slotA] -= c.invMassA * px;
            store.linearVelocityY[slotA] -= c.invMassA * py;
            store.linearVelocityZ[slotA] -= c.invMassA * pz;
            float cx = rA.y * pz - rA.z * py;
            float cy = rA.z * px - rA.x * pz;
            float cz = rA.x * py - rA.y * px;
            b3Matrix3 m = c.invIA;
            store.angularVelocityX[slotA] -= m.cx.x * cx + (m.cx.y * cy + m.cx.z * cz);
            store.angularVelocityY[slotA] -= m.cx.y * cx + (m.cy.y * cy + m.cy.z * cz);
            store.angularVelocityZ[slotA] -= m.cx.z * cx + (m.cy.z * cy + m.cz.z * cz);
        }
        int slotB = p.indexB[index];
        if (slotB != 0 && c.bodyB.type == b3_dynamicBody) {
            store.linearVelocityX[slotB] += c.invMassB * px;
            store.linearVelocityY[slotB] += c.invMassB * py;
            store.linearVelocityZ[slotB] += c.invMassB * pz;
            float cx = rB.y * pz - rB.z * py;
            float cy = rB.z * px - rB.x * pz;
            float cz = rB.x * py - rB.y * px;
            b3Matrix3 m = c.invIB;
            store.angularVelocityX[slotB] += m.cx.x * cx + (m.cx.y * cy + m.cx.z * cz);
            store.angularVelocityY[slotB] += m.cx.y * cx + (m.cy.y * cy + m.cy.z * cz);
            store.angularVelocityZ[slotB] += m.cx.z * cx + (m.cy.z * cy + m.cz.z * cz);
        }
    }

    private static void applyAngularImpulseSoa(PreparedColor p, int index,
            B3WorldPort.ContactConstraint c,
            float px, float py, float pz) {
        B3WorldPort.SolverBodyStore store = p.bodyStore;
        int slotA = p.indexA[index];
        if (slotA != 0 && c.bodyA.type == b3_dynamicBody) {
            b3Matrix3 m = c.invIA;
            store.angularVelocityX[slotA] -= m.cx.x * px + (m.cx.y * py + m.cx.z * pz);
            store.angularVelocityY[slotA] -= m.cx.y * px + (m.cy.y * py + m.cy.z * pz);
            store.angularVelocityZ[slotA] -= m.cx.z * px + (m.cy.z * py + m.cz.z * pz);
        }
        int slotB = p.indexB[index];
        if (slotB != 0 && c.bodyB.type == b3_dynamicBody) {
            b3Matrix3 m = c.invIB;
            store.angularVelocityX[slotB] += m.cx.x * px + (m.cx.y * py + m.cx.z * pz);
            store.angularVelocityY[slotB] += m.cx.y * px + (m.cy.y * py + m.cy.z * pz);
            store.angularVelocityZ[slotB] += m.cx.z * px + (m.cy.z * py + m.cz.z * pz);
        }
    }

    private static void warmStartCurrentWideRange(PreparedColor p, int start, int end, Scratch s) {
        while (start < end) {
            if (p.useBodyStore) {
                gatherBodyVelocitiesStore(p, start, s);
            } else {
                gatherBodyVelocitiesStates(p, start, s);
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
            FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, start);
            FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, start);
            FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, start);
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

            FloatVector total = FloatVector.zero(SPECIES);
            FloatVector mAx = FloatVector.zero(SPECIES);
            FloatVector mAy = FloatVector.zero(SPECIES);
            FloatVector mAz = FloatVector.zero(SPECIES);
            FloatVector mBx = FloatVector.zero(SPECIES);
            FloatVector mBy = FloatVector.zero(SPECIES);
            FloatVector mBz = FloatVector.zero(SPECIES);
            int maxPointCount = p.maxPointCount[start] & 0xff;
            for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
                PointSoa point = p.points[pointIndex];
                FloatVector impulse = FloatVector.fromArray(SPECIES, point.normalImpulse, start);
                total = total.add(impulse);
                mAx = mAx.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rA.x, start)));
                mAy = mAy.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rA.y, start)));
                mAz = mAz.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rA.z, start)));
                mBx = mBx.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rB.x, start)));
                mBy = mBy.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rB.y, start)));
                mBz = mBz.add(impulse.mul(FloatVector.fromArray(SPECIES, point.rB.z, start)));
            }
            FloatVector f1 = FloatVector.fromArray(SPECIES, p.frictionImpulse1, start);
            FloatVector f2 = FloatVector.fromArray(SPECIES, p.frictionImpulse2, start);
            FloatVector fx = f1.mul(FloatVector.fromArray(SPECIES, p.tangent1.x, start))
                    .add(f2.mul(FloatVector.fromArray(SPECIES, p.tangent2.x, start)));
            FloatVector fy = f1.mul(FloatVector.fromArray(SPECIES, p.tangent1.y, start))
                    .add(f2.mul(FloatVector.fromArray(SPECIES, p.tangent2.y, start)));
            FloatVector fz = f1.mul(FloatVector.fromArray(SPECIES, p.tangent1.z, start))
                    .add(f2.mul(FloatVector.fromArray(SPECIES, p.tangent2.z, start)));
            FloatVector twist = FloatVector.fromArray(SPECIES, p.twistImpulse, start);
            FloatVector rAx = FloatVector.fromArray(SPECIES, p.centerA.x, start);
            FloatVector rAy = FloatVector.fromArray(SPECIES, p.centerA.y, start);
            FloatVector rAz = FloatVector.fromArray(SPECIES, p.centerA.z, start);
            FloatVector rBx = FloatVector.fromArray(SPECIES, p.centerB.x, start);
            FloatVector rBy = FloatVector.fromArray(SPECIES, p.centerB.y, start);
            FloatVector rBz = FloatVector.fromArray(SPECIES, p.centerB.z, start);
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
                FloatVector rx = FloatVector.fromArray(SPECIES, p.rollingImpulse.x, start);
                FloatVector ry = FloatVector.fromArray(SPECIES, p.rollingImpulse.y, start);
                FloatVector rz = FloatVector.fromArray(SPECIES, p.rollingImpulse.z, start);
                aX = aX.add(rx);
                aY = aY.add(ry);
                aZ = aZ.add(rz);
                bX = bX.add(rx);
                bY = bY.add(ry);
                bZ = bZ.add(rz);
            }
            aX = FloatVector.zero(SPECIES).add(aX);
            aY = FloatVector.zero(SPECIES).add(aY);
            aZ = FloatVector.zero(SPECIES).add(aZ);
            bX = FloatVector.zero(SPECIES).add(bX);
            bY = FloatVector.zero(SPECIES).add(bY);
            bZ = FloatVector.zero(SPECIES).add(bZ);
            FloatVector px = FloatVector.zero(SPECIES).add(fx.add(total.mul(nx)));
            FloatVector py = FloatVector.zero(SPECIES).add(fy.add(total.mul(ny)));
            FloatVector pz = FloatVector.zero(SPECIES).add(fz.add(total.mul(nz)));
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
            scatterBodyArrays(p, start, s);
            start += WIDTH;
        }
    }

    private static void warmStartWideRange(PreparedColor p, int start, int end, Scratch s) {
        if (p.current) {
            warmStartCurrentWideRange(p, start, end, s);
            return;
        }
        while (start < end) {
            if (p.useBodyStore) {
                gatherBodyVelocitiesStore(p, start, s);
            } else {
                gatherBodyVelocitiesStates(p, start, s);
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
            FloatVector nx = FloatVector.fromArray(SPECIES, p.normal.x, start);
            FloatVector ny = FloatVector.fromArray(SPECIES, p.normal.y, start);
            FloatVector nz = FloatVector.fromArray(SPECIES, p.normal.z, start);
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

            int maxPointCount = p.maxPointCount[start] & 0xff;
            for (int pointIndex = 0; pointIndex < maxPointCount; ++pointIndex) {
                PointSoa pointData = p.points[pointIndex];
                FloatVector rAx = FloatVector.fromArray(SPECIES, pointData.rA.x, start);
                FloatVector rAy = FloatVector.fromArray(SPECIES, pointData.rA.y, start);
                FloatVector rAz = FloatVector.fromArray(SPECIES, pointData.rA.z, start);
                FloatVector rBx = FloatVector.fromArray(SPECIES, pointData.rB.x, start);
                FloatVector rBy = FloatVector.fromArray(SPECIES, pointData.rB.y, start);
                FloatVector rBz = FloatVector.fromArray(SPECIES, pointData.rB.z, start);
                FloatVector impulse = FloatVector.fromArray(SPECIES, pointData.normalImpulse, start);
                FloatVector px = impulse.mul(nx);
                FloatVector py = impulse.mul(ny);
                FloatVector pz = impulse.mul(nz);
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

            // Keep the gathered states live for the central friction, twist, and rolling impulses.
            // This is the same one-gather/one-scatter lifetime as b3WarmStartContacts_Convex.
            FloatVector t1x = FloatVector.fromArray(SPECIES, p.tangent1.x, start);
            FloatVector t1y = FloatVector.fromArray(SPECIES, p.tangent1.y, start);
            FloatVector t1z = FloatVector.fromArray(SPECIES, p.tangent1.z, start);
            FloatVector t2x = FloatVector.fromArray(SPECIES, p.tangent2.x, start);
            FloatVector t2y = FloatVector.fromArray(SPECIES, p.tangent2.y, start);
            FloatVector t2z = FloatVector.fromArray(SPECIES, p.tangent2.z, start);
            FloatVector f1 = FloatVector.fromArray(SPECIES, p.frictionImpulse1, start);
            FloatVector f2 = FloatVector.fromArray(SPECIES, p.frictionImpulse2, start);
            FloatVector px = f1.mul(t1x).add(f2.mul(t2x));
            FloatVector py = f1.mul(t1y).add(f2.mul(t2y));
            FloatVector pz = f1.mul(t1z).add(f2.mul(t2z));
            FloatVector rAx = FloatVector.fromArray(SPECIES, p.centerA.x, start);
            FloatVector rAy = FloatVector.fromArray(SPECIES, p.centerA.y, start);
            FloatVector rAz = FloatVector.fromArray(SPECIES, p.centerA.z, start);
            FloatVector rBx = FloatVector.fromArray(SPECIES, p.centerB.x, start);
            FloatVector rBy = FloatVector.fromArray(SPECIES, p.centerB.y, start);
            FloatVector rBz = FloatVector.fromArray(SPECIES, p.centerB.z, start);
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

            FloatVector twist = FloatVector.fromArray(SPECIES, p.twistImpulse, start);
            px = twist.mul(nx);
            py = twist.mul(ny);
            pz = twist.mul(nz);
            wAx = wAx.sub(ia00.mul(px).add(ia01.mul(py).add(ia02.mul(pz))));
            wAy = wAy.sub(ia01.mul(px).add(ia11.mul(py).add(ia12.mul(pz))));
            wAz = wAz.sub(ia02.mul(px).add(ia12.mul(py).add(ia22.mul(pz))));
            wBx = wBx.add(ib00.mul(px).add(ib01.mul(py).add(ib02.mul(pz))));
            wBy = wBy.add(ib01.mul(px).add(ib11.mul(py).add(ib12.mul(pz))));
            wBz = wBz.add(ib02.mul(px).add(ib12.mul(py).add(ib22.mul(pz))));

            px = FloatVector.fromArray(SPECIES, p.rollingImpulse.x, start);
            py = FloatVector.fromArray(SPECIES, p.rollingImpulse.y, start);
            pz = FloatVector.fromArray(SPECIES, p.rollingImpulse.z, start);
            wAx = wAx.sub(ia00.mul(px).add(ia01.mul(py).add(ia02.mul(pz))));
            wAy = wAy.sub(ia01.mul(px).add(ia11.mul(py).add(ia12.mul(pz))));
            wAz = wAz.sub(ia02.mul(px).add(ia12.mul(py).add(ia22.mul(pz))));
            wBx = wBx.add(ib00.mul(px).add(ib01.mul(py).add(ib02.mul(pz))));
            wBy = wBy.add(ib01.mul(px).add(ib11.mul(py).add(ib12.mul(pz))));
            wBz = wBz.add(ib02.mul(px).add(ib12.mul(py).add(ib22.mul(pz))));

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
            scatterBodyArrays(p, start, s);
            start += WIDTH;
        }
    }

    private static void gatherBodyStates(PreparedColor prepared, int start, Scratch s) {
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

    private static void gatherBodyVelocitiesStates(PreparedColor prepared, int start, Scratch s) {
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

    private static void gatherBodyStore(PreparedColor p, int start, Scratch s) {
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

    private static void gatherBodyVelocitiesStore(PreparedColor p, int start, Scratch s) {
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

    private static void scatterBodyStates(PreparedColor prepared, int start, Scratch s,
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
            if (constraint.stateA != null) {
                constraint.stateA.linearVelocity.set(s.body[VAX + lane], s.body[VAY + lane],
                        s.body[VAZ + lane]);
                constraint.stateA.angularVelocity.set(s.body[WAX + lane], s.body[WAY + lane],
                        s.body[WAZ + lane]);
            }
            if (constraint.stateB != null) {
                constraint.stateB.linearVelocity.set(s.body[VBX + lane], s.body[VBY + lane],
                        s.body[VBZ + lane]);
                constraint.stateB.angularVelocity.set(s.body[WBX + lane], s.body[WBY + lane],
                        s.body[WBZ + lane]);
            }
        }
    }

    private static void scatterBodyArrays(PreparedColor p, int start, Scratch s) {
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
            if (constraint.stateA != null) {
                constraint.stateA.linearVelocity.set(s.body[VAX + lane], s.body[VAY + lane],
                        s.body[VAZ + lane]);
                constraint.stateA.angularVelocity.set(s.body[WAX + lane], s.body[WAY + lane],
                        s.body[WAZ + lane]);
            }
            if (constraint.stateB != null) {
                constraint.stateB.linearVelocity.set(s.body[VBX + lane], s.body[VBY + lane],
                        s.body[VBZ + lane]);
                constraint.stateB.angularVelocity.set(s.body[WBX + lane], s.body[WBY + lane],
                        s.body[WBZ + lane]);
            }
        }
    }

    private static void scatterBodyStore(PreparedColor p, int start, Scratch s,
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

    private static void scatterBodyStoreArrays(PreparedColor p, int start, Scratch s) {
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
            if (slotA != 0) {
                bodyPut(linearX, slotA, body[VAX + lane]);
                bodyPut(linearY, slotA, body[VAY + lane]);
                bodyPut(linearZ, slotA, body[VAZ + lane]);
                bodyPut(angularX, slotA, body[WAX + lane]);
                bodyPut(angularY, slotA, body[WAY + lane]);
                bodyPut(angularZ, slotA, body[WAZ + lane]);
            }
            int slotB = indexB[start + lane];
            if (slotB != 0) {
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

    private static final class PreparedPool {
        final ArrayList<PreparedColor> colors = new ArrayList<>();
        int cursor;

        void reset() {
            cursor = 0;
        }

        PreparedColor obtain(int size, boolean prepareVectorSoa) {
            PreparedColor result;
            if (cursor == colors.size()) {
                result = new PreparedColor();
                colors.add(result);
            } else {
                result = colors.get(cursor);
            }
            cursor++;
            result.ensureCapacity(size, prepareVectorSoa);
            return result;
        }
    }

    private static final class PreparedColor {
        B3WorldPort.ContactConstraint[] constraints;
        B3WorldPort.SolverBodyStore bodyStore;
        boolean useBodyStore;
        boolean current;
        int[] indexA = new int[0];
        int[] indexB = new int[0];
        int[] wideEnds = new int[0];
        boolean[] wideBatch = new boolean[0];
        byte[] batchLanes = new byte[0];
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

        void ensureCapacity(int size, boolean prepareVectorSoa) {
            int capacity = (size + WIDTH - 1) & -WIDTH;
            if (indexA.length < capacity) {
                indexA = Arrays.copyOf(indexA, capacity);
                indexB = Arrays.copyOf(indexB, capacity);
            }
            if (prepareVectorSoa && invMassA.length < capacity) {
                invMassA = Arrays.copyOf(invMassA, capacity);
                invMassB = Arrays.copyOf(invMassB, capacity);
                biasRate = Arrays.copyOf(biasRate, capacity);
                softMass = Arrays.copyOf(softMass, capacity);
                impulseScale = Arrays.copyOf(impulseScale, capacity);
                normal.ensureCapacity(capacity);
                invIA.ensureCapacity(capacity);
                invIB.ensureCapacity(capacity);
                tangent1.ensureCapacity(capacity);
                tangent2.ensureCapacity(capacity);
                centerA.ensureCapacity(capacity);
                centerB.ensureCapacity(capacity);
                for (PointSoa point : points) {
                    point.ensureCapacity(capacity);
                }
            }
            if (prepareVectorSoa && friction.length < capacity) {
                friction = Arrays.copyOf(friction, capacity);
                rollingResistance = Arrays.copyOf(rollingResistance, capacity);
                restitution = Arrays.copyOf(restitution, capacity);
                tangentVelocity1 = Arrays.copyOf(tangentVelocity1, capacity);
                tangentVelocity2 = Arrays.copyOf(tangentVelocity2, capacity);
                twistMass = Arrays.copyOf(twistMass, capacity);
                twistImpulse = Arrays.copyOf(twistImpulse, capacity);
                frictionImpulse1 = Arrays.copyOf(frictionImpulse1, capacity);
                frictionImpulse2 = Arrays.copyOf(frictionImpulse2, capacity);
                rollingImpulse.ensureCapacity(capacity);
                rollingMass.ensureCapacity(capacity);
                tangentMass.ensureCapacity(capacity);
            }
            if (wideBatch.length < capacity) {
                wideBatch = Arrays.copyOf(wideBatch, capacity);
                wideEnds = Arrays.copyOf(wideEnds, capacity);
                batchLanes = Arrays.copyOf(batchLanes, capacity);
                maxPointCount = Arrays.copyOf(maxPointCount, capacity);
            }
        }

        void begin(B3WorldPort.SolverBodyStore store, boolean useStore,
                B3WorldPort.ContactConstraint[] source) {
            constraints = source;
            current = source.length > 0 && source[0].current;
            bodyStore = store;
            useBodyStore = useStore;
            Arrays.fill(wideBatch, 0, source.length, false);
            Arrays.fill(batchLanes, 0, source.length, (byte) 0);
            Arrays.fill(maxPointCount, 0, source.length, (byte) 0);
            if (useStore && !VECTOR_WIDE_ENABLED) {
                for (int index = 0; index < source.length; ++index) {
                    B3WorldPort.ContactConstraint constraint = source[index];
                    indexA[index] = constraint.stateA == null ? 0 : constraint.bodyA.index + 1;
                    indexB[index] = constraint.stateB == null ? 0 : constraint.bodyB.index + 1;
                }
                return;
            }
            int start = 0;
            while (start < source.length) {
                if (!source[start].wide) {
                    ++start;
                    continue;
                }
                int laneCount = 1;
                while (laneCount < WIDTH && start + laneCount < source.length
                        && source[start + laneCount].wide) {
                    ++laneCount;
                }
                int maxPoints = 0;
                for (int lane = 0; lane < laneCount; ++lane) {
                    B3WorldPort.ContactConstraint constraint = source[start + lane];
                    int pointCount = constraint.directWide ? constraint.sourceManifold.pointCount
                            : constraint.manifolds[0].points.length;
                    maxPoints = Math.max(maxPoints, pointCount);
                }
                wideBatch[start] = true;
                batchLanes[start] = (byte) laneCount;
                maxPointCount[start] = (byte) maxPoints;
                start += laneCount;
            }
            start = 0;
            while (start < source.length) {
                if (!isWideBatch(start)) {
                    ++start;
                    continue;
                }
                int runStart = start;
                do {
                    start += batchLaneCount(start);
                } while (start < source.length && isWideBatch(start));
                int runEnd = start;
                int batch = runStart;
                do {
                    wideEnds[batch] = runEnd;
                    batch += batchLaneCount(batch);
                } while (batch < runEnd);
            }
        }

        void prepareRange(int rangeStart, int rangeEnd) {
            int start = rangeStart;
            while (start < rangeEnd) {
                if (!isWideBatch(start)) {
                    ++start;
                    continue;
                }
                int laneCount = batchLaneCount(start);
                int batchPointCount = maxPointCount[start] & 0xff;
                for (int lane = 0; lane < WIDTH; ++lane) {
                    int index = start + lane;
                    if (lane < laneCount) {
                        B3WorldPort.ContactConstraint constraint = constraints[index];
                        prepareDirectLane(index, constraint, batchPointCount);
                    } else {
                        clearLane(index);
                    }
                }
                start += laneCount;
            }
        }

        private void prepareLane(int index, B3WorldPort.ContactConstraint constraint) {
            B3WorldPort.ManifoldConstraint manifold = constraint.manifolds[0];
            indexA[index] = constraint.stateA == null ? 0 : constraint.bodyA.index + 1;
            indexB[index] = constraint.stateB == null ? 0 : constraint.bodyB.index + 1;
            normal.set(index, manifold.normal);
            tangent1.set(index, manifold.tangent1);
            tangent2.set(index, manifold.tangent2);
            centerA.set(index, manifold.originA);
            centerB.set(index, manifold.originB);
            invMassA[index] = constraint.invMassA;
            invMassB[index] = constraint.invMassB;
            biasRate[index] = constraint.softness.biasRate;
            softMass[index] = constraint.softness.massScale;
            impulseScale[index] = constraint.softness.impulseScale;
            friction[index] = constraint.friction;
            rollingResistance[index] = constraint.rollingResistance;
            restitution[index] = constraint.restitution;
            tangentVelocity1[index] = manifold.tangentVelocity1;
            tangentVelocity2[index] = manifold.tangentVelocity2;
            twistMass[index] = manifold.twistMass;
            twistImpulse[index] = manifold.twistImpulse;
            frictionImpulse1[index] = manifold.frictionImpulse.x;
            frictionImpulse2[index] = manifold.frictionImpulse.y;
            rollingImpulse.set(index, manifold.rollingImpulse);
            tangentMass.set(index, manifold.tangentMass);
            rollingMass.set(index, constraint.rollingMass);
            invIA.set(index, constraint.invIA);
            invIB.set(index, constraint.invIB);
            for (int pointIndex = 0; pointIndex < MAX_POINTS; ++pointIndex) {
                B3WorldPort.ConstraintPoint point = pointIndex < manifold.points.length
                        ? manifold.points[pointIndex]
                        : null;
                points[pointIndex].set(index, point);
            }
        }

        /**
         * Direct Java equivalent of one lane in upstream b3PrepareContacts_Convex.
         */
        private void prepareDirectLane(int index, B3WorldPort.ContactConstraint constraint,
                int batchPointCount) {
            b3Manifold manifold = constraint.sourceManifold;
            B3WorldPort.SolverState stateA = constraint.stateA;
            B3WorldPort.SolverState stateB = constraint.stateB;
            b3Matrix3 matrixA = constraint.invIA;
            b3Matrix3 matrixB = constraint.invIB;
            float mA = constraint.invMassA;
            float mB = constraint.invMassB;
            float warmStartScale = constraint.warmStartScale;

            indexA[index] = stateA == null ? 0 : constraint.bodyA.index + 1;
            indexB[index] = stateB == null ? 0 : constraint.bodyB.index + 1;
            invMassA[index] = mA;
            invMassB[index] = mB;
            invIA.set(index, matrixA);
            invIB.set(index, matrixB);
            biasRate[index] = constraint.softness.biasRate;
            softMass[index] = constraint.softness.massScale;
            impulseScale[index] = constraint.softness.impulseScale;
            friction[index] = constraint.friction;
            rollingResistance[index] = constraint.rollingResistance;
            restitution[index] = constraint.restitution;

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
                float vrAx = vAx + (wAy * rAz - wAz * rAy);
                float vrAy = vAy + (wAz * rAx - wAx * rAz);
                float vrAz = vAz + (wAx * rAy - wAy * rAx);
                float vrBx = vBx + (wBy * rBz - wBz * rBy);
                float vrBy = vBy + (wBz * rBx - wBx * rBz);
                float vrBz = vBz + (wBx * rBy - wBy * rBx);
                point.relativeVelocity[index] = current && constraint.restitution == 0
                        && !constraint.enableHitEvents ? 0
                                : nx * (vrBx - vrAx) + ny * (vrBy - vrAy) + nz * (vrBz - vrAz);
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
            rollingImpulse.x[index] = warmStartScale * manifold.rollingImpulse.x;
            rollingImpulse.y[index] = warmStartScale * manifold.rollingImpulse.y;
            rollingImpulse.z[index] = warmStartScale * manifold.rollingImpulse.z;
            invertMatrixSum(rollingMass, index, matrixA, matrixB);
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

        private void clearLane(int index) {
            indexA[index] = indexB[index] = 0;
            invMassA[index] = invMassB[index] = 0.0f;
            biasRate[index] = softMass[index] = impulseScale[index] = 0.0f;
            friction[index] = rollingResistance[index] = restitution[index] = 0.0f;
            tangentVelocity1[index] = tangentVelocity2[index] = 0.0f;
            twistMass[index] = twistImpulse[index] = 0.0f;
            frictionImpulse1[index] = frictionImpulse2[index] = 0.0f;
            normal.clear(index);
            tangent1.clear(index);
            tangent2.clear(index);
            centerA.clear(index);
            centerB.clear(index);
            rollingImpulse.clear(index);
            rollingMass.clear(index);
            tangentMass.clear(index);
            invIA.clear(index);
            invIB.clear(index);
            for (PointSoa point : points) {
                point.set(index, null);
            }
        }

        boolean isWideBatch(int index) {
            return index < wideBatch.length && wideBatch[index];
        }

        int batchLaneCount(int index) {
            return batchLanes[index] & 0xff;
        }

        int wideRangeEnd(int index) {
            return wideEnds[index];
        }

        void storeWideImpulses(int start, int end) {
            while (start < end) {
                int laneCount = batchLaneCount(start);
                for (int lane = 0; lane < laneCount; ++lane) {
                    int index = start + lane;
                    B3WorldPort.ContactConstraint constraint = constraints[index];
                    b3Manifold manifold = constraint.sourceManifold;
                    manifold.twistImpulse = twistImpulse[index];
                    manifold.frictionImpulse.set(
                            frictionImpulse1[index] * tangent1.x[index]
                                    + frictionImpulse2[index] * tangent2.x[index],
                            frictionImpulse1[index] * tangent1.y[index]
                                    + frictionImpulse2[index] * tangent2.y[index],
                            frictionImpulse1[index] * tangent1.z[index]
                                    + frictionImpulse2[index] * tangent2.z[index]);
                    manifold.rollingImpulse.set(rollingImpulse.x[index], rollingImpulse.y[index],
                            rollingImpulse.z[index]);
                    for (int pointIndex = 0; pointIndex < manifold.pointCount; ++pointIndex) {
                        b3ManifoldPoint point = manifold.points[pointIndex];
                        PointSoa widePoint = points[pointIndex];
                        point.normalImpulse = widePoint.normalImpulse[index];
                        point.totalNormalImpulse = widePoint.totalNormalImpulse[index];
                        point.normalVelocity = current && !constraint.enableHitEvents ? 0
                                : widePoint.relativeVelocity[index];
                    }
                }
                start += laneCount;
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
        final float[] separation = new float[MAX_POINTS * WIDTH];
    }
}
