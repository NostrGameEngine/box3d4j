package org.box3d4j;

import static org.box3d4j.B3.B3_GRAPH_COLOR_COUNT;
import static org.box3d4j.B3.B3_MAX_MANIFOLD_POINTS;
import static org.box3d4j.B3.B3_MAX_SHAPE_CAST_POINTS;
import static org.box3d4j.B3.B3_MAX_WORKERS;
import static org.box3d4j.B3.B3_NULL_INDEX;
import static org.box3d4j.B3.B3_SECRET_COOKIE;
import static org.box3d4j.B3.b3AABB_Union;
import static org.box3d4j.B3.b3Alloc;
import static org.box3d4j.B3.b3Body_AllowFastRotation;
import static org.box3d4j.B3.b3Body_ApplyAngularImpulse;
import static org.box3d4j.B3.b3Body_ApplyForce;
import static org.box3d4j.B3.b3Body_ApplyForceToCenter;
import static org.box3d4j.B3.b3Body_ApplyLinearImpulse;
import static org.box3d4j.B3.b3Body_ApplyLinearImpulseToCenter;
import static org.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.box3d4j.B3.b3Body_ApplyTorque;
import static org.box3d4j.B3.b3Body_Disable;
import static org.box3d4j.B3.b3Body_Enable;
import static org.box3d4j.B3.b3Body_EnableContactRecycling;
import static org.box3d4j.B3.b3Body_EnableHitEvents;
import static org.box3d4j.B3.b3Body_EnableSleep;
import static org.box3d4j.B3.b3Body_SetAngularDamping;
import static org.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.box3d4j.B3.b3Body_SetAwake;
import static org.box3d4j.B3.b3Body_SetBullet;
import static org.box3d4j.B3.b3Body_SetGravityScale;
import static org.box3d4j.B3.b3Body_SetLinearDamping;
import static org.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.box3d4j.B3.b3Body_SetMassData;
import static org.box3d4j.B3.b3Body_SetMotionLocks;
import static org.box3d4j.B3.b3Body_SetName;
import static org.box3d4j.B3.b3Body_SetSafetyFactor;
import static org.box3d4j.B3.b3Body_SetSleepThreshold;
import static org.box3d4j.B3.b3Body_SetTargetTransform;
import static org.box3d4j.B3.b3Body_SetTransform;
import static org.box3d4j.B3.b3Body_SetType;
import static org.box3d4j.B3.b3ClampInt;
import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCapsuleShape;
import static org.box3d4j.B3.b3CreateCompoundShape;
import static org.box3d4j.B3.b3CreateDistanceJoint;
import static org.box3d4j.B3.b3CreateFilterJoint;
import static org.box3d4j.B3.b3CreateHeightFieldShape;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateMeshShape;
import static org.box3d4j.B3.b3CreateMotorJoint;
import static org.box3d4j.B3.b3CreateParallelJoint;
import static org.box3d4j.B3.b3CreatePrismaticJoint;
import static org.box3d4j.B3.b3CreateRecording;
import static org.box3d4j.B3.b3CreateRevoluteJoint;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateSphericalJoint;
import static org.box3d4j.B3.b3CreateWeldJoint;
import static org.box3d4j.B3.b3CreateWheelJoint;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.box3d4j.B3.b3DefaultExplosionDef;
import static org.box3d4j.B3.b3DefaultFilterJointDef;
import static org.box3d4j.B3.b3DefaultMotorJointDef;
import static org.box3d4j.B3.b3DefaultParallelJointDef;
import static org.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.box3d4j.B3.b3DefaultQueryFilter;
import static org.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.box3d4j.B3.b3DefaultWeldJointDef;
import static org.box3d4j.B3.b3DefaultWheelJointDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyBody;
import static org.box3d4j.B3.b3DestroyJoint;
import static org.box3d4j.B3.b3DestroyRecording;
import static org.box3d4j.B3.b3DestroyShape;
import static org.box3d4j.B3.b3DestroyWorld;
import static org.box3d4j.B3.b3DistanceJoint_EnableLimit;
import static org.box3d4j.B3.b3DistanceJoint_EnableMotor;
import static org.box3d4j.B3.b3DistanceJoint_EnableSpring;
import static org.box3d4j.B3.b3DistanceJoint_SetLength;
import static org.box3d4j.B3.b3DistanceJoint_SetLengthRange;
import static org.box3d4j.B3.b3DistanceJoint_SetMaxMotorForce;
import static org.box3d4j.B3.b3DistanceJoint_SetMotorSpeed;
import static org.box3d4j.B3.b3DistanceJoint_SetSpringDampingRatio;
import static org.box3d4j.B3.b3DistanceJoint_SetSpringForceRange;
import static org.box3d4j.B3.b3DistanceJoint_SetSpringHertz;
import static org.box3d4j.B3.b3Free;
import static org.box3d4j.B3.b3GetCompoundChild;
import static org.box3d4j.B3.b3GetLengthUnitsPerMeter;
import static org.box3d4j.B3.b3Hash64NonZero;
import static org.box3d4j.B3.b3Joint_IsValid;
import static org.box3d4j.B3.b3Joint_SetCollideConnected;
import static org.box3d4j.B3.b3Joint_SetConstraintTuning;
import static org.box3d4j.B3.b3Joint_SetForceThreshold;
import static org.box3d4j.B3.b3Joint_SetLocalFrameA;
import static org.box3d4j.B3.b3Joint_SetLocalFrameB;
import static org.box3d4j.B3.b3Joint_SetTorqueThreshold;
import static org.box3d4j.B3.b3Joint_WakeBodies;
import static org.box3d4j.B3.b3MinInt;
import static org.box3d4j.B3.b3MotorJoint_SetAngularDampingRatio;
import static org.box3d4j.B3.b3MotorJoint_SetAngularHertz;
import static org.box3d4j.B3.b3MotorJoint_SetAngularVelocity;
import static org.box3d4j.B3.b3MotorJoint_SetLinearDampingRatio;
import static org.box3d4j.B3.b3MotorJoint_SetLinearHertz;
import static org.box3d4j.B3.b3MotorJoint_SetLinearVelocity;
import static org.box3d4j.B3.b3MotorJoint_SetMaxSpringForce;
import static org.box3d4j.B3.b3MotorJoint_SetMaxSpringTorque;
import static org.box3d4j.B3.b3MotorJoint_SetMaxVelocityForce;
import static org.box3d4j.B3.b3MotorJoint_SetMaxVelocityTorque;
import static org.box3d4j.B3.b3ParallelJoint_SetMaxTorque;
import static org.box3d4j.B3.b3ParallelJoint_SetSpringDampingRatio;
import static org.box3d4j.B3.b3ParallelJoint_SetSpringHertz;
import static org.box3d4j.B3.b3PrismaticJoint_EnableLimit;
import static org.box3d4j.B3.b3PrismaticJoint_EnableMotor;
import static org.box3d4j.B3.b3PrismaticJoint_EnableSpring;
import static org.box3d4j.B3.b3PrismaticJoint_SetLimits;
import static org.box3d4j.B3.b3PrismaticJoint_SetMaxMotorForce;
import static org.box3d4j.B3.b3PrismaticJoint_SetMotorSpeed;
import static org.box3d4j.B3.b3PrismaticJoint_SetSpringDampingRatio;
import static org.box3d4j.B3.b3PrismaticJoint_SetSpringHertz;
import static org.box3d4j.B3.b3PrismaticJoint_SetTargetTranslation;
import static org.box3d4j.B3.b3RevoluteJoint_EnableLimit;
import static org.box3d4j.B3.b3RevoluteJoint_EnableMotor;
import static org.box3d4j.B3.b3RevoluteJoint_EnableSpring;
import static org.box3d4j.B3.b3RevoluteJoint_SetLimits;
import static org.box3d4j.B3.b3RevoluteJoint_SetMaxMotorTorque;
import static org.box3d4j.B3.b3RevoluteJoint_SetMotorSpeed;
import static org.box3d4j.B3.b3RevoluteJoint_SetSpringDampingRatio;
import static org.box3d4j.B3.b3RevoluteJoint_SetSpringHertz;
import static org.box3d4j.B3.b3RevoluteJoint_SetTargetAngle;
import static org.box3d4j.B3.b3SetLengthUnitsPerMeter;
import static org.box3d4j.B3.b3Shape_ApplyWind;
import static org.box3d4j.B3.b3Shape_EnableContactEvents;
import static org.box3d4j.B3.b3Shape_EnableHitEvents;
import static org.box3d4j.B3.b3Shape_EnablePreSolveEvents;
import static org.box3d4j.B3.b3Shape_EnableSensorEvents;
import static org.box3d4j.B3.b3Shape_GetCompound;
import static org.box3d4j.B3.b3Shape_SetCapsule;
import static org.box3d4j.B3.b3Shape_SetDensity;
import static org.box3d4j.B3.b3Shape_SetFilter;
import static org.box3d4j.B3.b3Shape_SetFriction;
import static org.box3d4j.B3.b3Shape_SetHull;
import static org.box3d4j.B3.b3Shape_SetMesh;
import static org.box3d4j.B3.b3Shape_SetMeshMaterial;
import static org.box3d4j.B3.b3Shape_SetName;
import static org.box3d4j.B3.b3Shape_SetRestitution;
import static org.box3d4j.B3.b3Shape_SetSphere;
import static org.box3d4j.B3.b3Shape_SetSurfaceMaterial;
import static org.box3d4j.B3.b3SphericalJoint_EnableConeLimit;
import static org.box3d4j.B3.b3SphericalJoint_EnableMotor;
import static org.box3d4j.B3.b3SphericalJoint_EnableSpring;
import static org.box3d4j.B3.b3SphericalJoint_EnableTwistLimit;
import static org.box3d4j.B3.b3SphericalJoint_SetConeLimit;
import static org.box3d4j.B3.b3SphericalJoint_SetMaxMotorTorque;
import static org.box3d4j.B3.b3SphericalJoint_SetMotorVelocity;
import static org.box3d4j.B3.b3SphericalJoint_SetSpringDampingRatio;
import static org.box3d4j.B3.b3SphericalJoint_SetSpringHertz;
import static org.box3d4j.B3.b3SphericalJoint_SetTargetRotation;
import static org.box3d4j.B3.b3SphericalJoint_SetTwistLimits;
import static org.box3d4j.B3.b3StoreBodyId;
import static org.box3d4j.B3.b3StoreJointId;
import static org.box3d4j.B3.b3StoreShapeId;
import static org.box3d4j.B3.b3StoreWorldId;
import static org.box3d4j.B3.b3ValidateCompound;
import static org.box3d4j.B3.b3WeldJoint_SetAngularDampingRatio;
import static org.box3d4j.B3.b3WeldJoint_SetAngularHertz;
import static org.box3d4j.B3.b3WeldJoint_SetLinearDampingRatio;
import static org.box3d4j.B3.b3WeldJoint_SetLinearHertz;
import static org.box3d4j.B3.b3WheelJoint_EnableSpinMotor;
import static org.box3d4j.B3.b3WheelJoint_EnableSteering;
import static org.box3d4j.B3.b3WheelJoint_EnableSteeringLimit;
import static org.box3d4j.B3.b3WheelJoint_EnableSuspension;
import static org.box3d4j.B3.b3WheelJoint_EnableSuspensionLimit;
import static org.box3d4j.B3.b3WheelJoint_SetMaxSpinTorque;
import static org.box3d4j.B3.b3WheelJoint_SetMaxSteeringTorque;
import static org.box3d4j.B3.b3WheelJoint_SetSpinMotorSpeed;
import static org.box3d4j.B3.b3WheelJoint_SetSteeringDampingRatio;
import static org.box3d4j.B3.b3WheelJoint_SetSteeringHertz;
import static org.box3d4j.B3.b3WheelJoint_SetSteeringLimits;
import static org.box3d4j.B3.b3WheelJoint_SetSuspensionDampingRatio;
import static org.box3d4j.B3.b3WheelJoint_SetSuspensionHertz;
import static org.box3d4j.B3.b3WheelJoint_SetSuspensionLimits;
import static org.box3d4j.B3.b3WheelJoint_SetTargetSteeringAngle;
import static org.box3d4j.B3.b3World_CastMover;
import static org.box3d4j.B3.b3World_CastRay;
import static org.box3d4j.B3.b3World_CastRayClosest;
import static org.box3d4j.B3.b3World_CastShape;
import static org.box3d4j.B3.b3World_CollideMover;
import static org.box3d4j.B3.b3World_EnableContinuous;
import static org.box3d4j.B3.b3World_EnableRestitutionPropagation;
import static org.box3d4j.B3.b3World_EnableSleeping;
import static org.box3d4j.B3.b3World_EnableSpeculative;
import static org.box3d4j.B3.b3World_EnableWarmStarting;
import static org.box3d4j.B3.b3World_Explode;
import static org.box3d4j.B3.b3World_IsValid;
import static org.box3d4j.B3.b3World_OverlapAABB;
import static org.box3d4j.B3.b3World_OverlapShape;
import static org.box3d4j.B3.b3World_RebuildStaticTree;
import static org.box3d4j.B3.b3World_SetContactRecycleDistance;
import static org.box3d4j.B3.b3World_SetContactTuning;
import static org.box3d4j.B3.b3World_SetGravity;
import static org.box3d4j.B3.b3World_SetHitEventThreshold;
import static org.box3d4j.B3.b3World_SetIsotropicInertiaTolerance;
import static org.box3d4j.B3.b3World_SetMaximumLinearSpeed;
import static org.box3d4j.B3.b3World_SetRestitutionIterations;
import static org.box3d4j.B3.b3World_SetRestitutionThreshold;
import static org.box3d4j.B3.b3World_Step;
import static org.box3d4j.B3.b3_capsuleShape;
import static org.box3d4j.B3.b3_compoundShape;
import static org.box3d4j.B3.b3_distanceJoint;
import static org.box3d4j.B3.b3_filterJoint;
import static org.box3d4j.B3.b3_heightShape;
import static org.box3d4j.B3.b3_hullShape;
import static org.box3d4j.B3.b3_meshShape;
import static org.box3d4j.B3.b3_motorJoint;
import static org.box3d4j.B3.b3_parallelJoint;
import static org.box3d4j.B3.b3_prismaticJoint;
import static org.box3d4j.B3.b3_revoluteJoint;
import static org.box3d4j.B3.b3_sphereShape;
import static org.box3d4j.B3.b3_sphericalJoint;
import static org.box3d4j.B3.b3_staticBody;
import static org.box3d4j.B3.b3_weldJoint;
import static org.box3d4j.B3.b3_wheelJoint;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.TreeMap;

/**
 * Binary recording ownership and file I/O shared by capture and replay.
 */
final class B3RecordingPort {
    static final int B3_REC_MAGIC = 0x43523342;
    static final int B3_REC_HEADER_SIZE = 48;
    static final int B3_REC_VERSION_MAJOR = 6;
    static final int B3_REC_VERSION_MINOR = 9;
    static final int SNAPSHOT_12_LAYOUT = 0xe5101bc8;
    private static final int CURRENT_MAJOR = 9;
    private static final int CURRENT_MINOR = 11;

    private B3RecordingPort() {
    }

    static b3Recording create(int byteCapacity) {
        return new b3Recording(byteCapacity);
    }

    static void destroy(b3Recording recording) {
        if (recording == null || recording.destroyed) {
            return;
        }
        clearRegistry(recording);
        recording.destroyed = true;
        b3Free(recording.allocation, recording.data.length);
        recording.allocation = null;
        recording.data = null;
        recording.size = 0;
    }

    static byte[] getData(b3Recording recording) {
        requireLive(recording);
        return Arrays.copyOf(recording.data, recording.size);
    }

    static int getSize(b3Recording recording) {
        requireLive(recording);
        return recording.size;
    }

    static boolean save(b3Recording recording, String path) {
        if (recording == null || recording.destroyed || path == null) {
            return false;
        }
        try {
            Files.write(Paths.get(path), Arrays.copyOf(recording.data, recording.size));
            return true;
        } catch (IOException | RuntimeException failure) {
            return false;
        }
    }

    static b3Recording load(String path) {
        if (path == null) {
            return null;
        }
        final byte[] bytes;
        try {
            Path file = Paths.get(path);
            long length = Files.size(file);
            if (length < B3_REC_HEADER_SIZE || length > Integer.MAX_VALUE) {
                return null;
            }
            bytes = Files.readAllBytes(file);
        } catch (IOException | RuntimeException failure) {
            return null;
        }
        if (bytes.length < B3_REC_HEADER_SIZE || readU32(bytes, 0) != B3_REC_MAGIC) {
            return null;
        }
        requireRecordingVersion(u16At(bytes, 4), u16At(bytes, 6));
        long snapshot = longAt(bytes, 24);
        if (snapshot >= 8 && snapshot <= bytes.length - B3_REC_HEADER_SIZE) {
            requireSnapshotVersion(bytes, B3_REC_HEADER_SIZE, B3_REC_HEADER_SIZE + (int) snapshot);
        }
        b3Recording recording = new b3Recording(bytes.length);
        System.arraycopy(bytes, 0, recording.data, 0, bytes.length);
        recording.size = bytes.length;
        return recording;
    }

    static void replaceData(b3Recording recording, byte[] bytes) {
        requireLive(recording);
        clearRegistry(recording);
        b3Free(recording.allocation, recording.data.length);
        recording.data = Arrays.copyOf(bytes, bytes.length);
        recording.allocation = b3Alloc(bytes.length);
        recording.size = bytes.length;
    }

    static void recordStepForTest(b3Recording recording, b3WorldId world, float dt, int subStepCount) {
        record(recording, 0x80, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.f32(dt);
            w.u32(subStepCount);
        });
    }

    static void recordStateHashForTest(b3Recording recording, b3WorldId world, long hash) {
        record(recording, 0xF1, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.u64(hash);
        });
    }

    static void recordDestroyWorldForTest(b3Recording recording, b3WorldId world) {
        record(recording, 0x01, (B3RecordingPort.WireWriter w) -> w.u32(b3StoreWorldId(world)));
    }

    static void recordBoundsForTest(b3Recording recording, b3AABB bounds) {
        record(recording, 0xF2, (B3RecordingPort.WireWriter w) -> {
            w.vec3(bounds.lowerBound);
            w.vec3(bounds.upperBound);
        });
    }

    static void recordWorldEnableSleeping(b3Recording recording, b3WorldId world, boolean flag) {
        record(recording, 0x02, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.bool(flag);
        });
    }

    static void recordWorldEnableContinuous(b3Recording recording, b3WorldId world, boolean flag) {
        record(recording, 0x03, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.bool(flag);
        });
    }

    static void recordWorldSetRestitutionThreshold(b3Recording recording, b3WorldId world, float value) {
        record(recording, 0x04, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.f32(value);
        });
    }

    static void recordWorldSetHitEventThreshold(b3Recording recording, b3WorldId world, float value) {
        record(recording, 0x05, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.f32(value);
        });
    }

    static void recordWorldSetGravity(b3Recording recording, b3WorldId world, b3Vec3 gravity) {
        record(recording, 0x06, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.vec3(gravity);
        });
    }

    static void recordWorldExplode(b3Recording recording, b3WorldId world, b3ExplosionDef def) {
        record(recording, 0x07, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.explosionDef(def);
        });
    }

    static void recordWorldSetContactTuning(b3Recording recording, b3WorldId world, float hertz,
            float dampingRatio, float contactSpeed) {
        record(recording, 0x08, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.f32(hertz);
            w.f32(dampingRatio);
            w.f32(contactSpeed);
        });
    }

    static void recordWorldSetContactRecycleDistance(b3Recording recording, b3WorldId world, float value) {
        record(recording, 0x09, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.f32(value);
        });
    }

    static void recordWorldSetMaximumLinearSpeed(b3Recording recording, b3WorldId world, float value) {
        record(recording, 0x0A, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.f32(value);
        });
    }

    static void recordWorldEnableWarmStarting(b3Recording recording, b3WorldId world, boolean flag) {
        record(recording, 0x0B, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.bool(flag);
        });
    }

    static void recordWorldRebuildStaticTree(b3Recording recording, b3WorldId world) {
        record(recording, 0x0C, (B3RecordingPort.WireWriter w) -> w.u32(b3StoreWorldId(world)));
    }

    static void recordWorldEnableSpeculative(b3Recording recording, b3WorldId world, boolean flag) {
        record(recording, 0x0D, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.bool(flag);
        });
    }

    static void recordWorldSetRestitutionIterations(b3Recording recording, b3WorldId world, int iterations) {
        record(recording, 0x0E, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.u32(iterations);
        });
    }

    static void recordWorldEnableRestitutionPropagation(b3Recording recording, b3WorldId world,
            boolean enabled) {
        record(recording, 0x0F, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.bool(enabled);
        });
    }

    static void recordWorldSetIsotropicInertiaTolerance(b3Recording recording, b3WorldId world,
            float tolerance) {
        record(recording, 0x70, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.f32(tolerance);
        });
    }

    static void recordBodyAllowFastRotation(b3Recording recording, b3BodyId body, boolean enabled) {
        record(recording, 0x3A, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.bool(enabled);
        });
    }

    static void recordBodySetSafetyFactor(b3Recording recording, b3BodyId body, float factor) {
        record(recording, 0x3B, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.f32(factor);
        });
    }

    static QueryCapture beginQueryOverlapAabb(b3Recording recording, b3WorldId world, b3AABB aabb,
            b3QueryFilter filter) {
        QueryCapture q = new QueryCapture(recording, filter);
        q.writer.u32(b3StoreWorldId(world));
        q.writer.vec3(aabb.lowerBound);
        q.writer.vec3(aabb.upperBound);
        q.writer.queryFilter(filter);
        q.reserveCount();
        return q;
    }

    static QueryCapture beginQueryOverlapShape(b3Recording recording, b3WorldId world, b3Pos origin,
            b3ShapeProxy proxy, b3QueryFilter filter) {
        QueryCapture q = new QueryCapture(recording, filter);
        q.writer.u32(b3StoreWorldId(world));
        q.writer.vec3(origin);
        q.writer.shapeProxy(proxy);
        q.writer.queryFilter(filter);
        q.reserveCount();
        return q;
    }

    static QueryCapture beginQueryCastRay(b3Recording recording, b3WorldId world, b3Pos origin,
            b3Vec3 translation, b3QueryFilter filter) {
        QueryCapture q = new QueryCapture(recording, filter);
        q.writer.u32(b3StoreWorldId(world));
        q.writer.vec3(origin);
        q.writer.vec3(translation);
        q.writer.queryFilter(filter);
        q.reserveCount();
        return q;
    }

    static QueryCapture beginQueryCastShape(b3Recording recording, b3WorldId world, b3Pos origin,
            b3ShapeProxy proxy, b3Vec3 translation, b3QueryFilter filter) {
        QueryCapture q = new QueryCapture(recording, filter);
        q.writer.u32(b3StoreWorldId(world));
        q.writer.vec3(origin);
        q.writer.shapeProxy(proxy);
        q.writer.vec3(translation);
        q.writer.queryFilter(filter);
        q.reserveCount();
        return q;
    }

    static QueryCapture beginQueryCastRayClosest(b3Recording recording, b3WorldId world, b3Pos origin,
            b3Vec3 translation, b3QueryFilter filter) {
        QueryCapture q = new QueryCapture(recording, filter);
        q.writer.u32(b3StoreWorldId(world));
        q.writer.vec3(origin);
        q.writer.vec3(translation);
        q.writer.queryFilter(filter);
        return q;
    }

    static QueryCapture beginQueryCastMover(b3Recording recording, b3WorldId world, b3Pos origin,
            b3Capsule mover, b3Vec3 translation, b3QueryFilter filter) {
        QueryCapture q = new QueryCapture(recording, filter);
        q.writer.u32(b3StoreWorldId(world));
        q.writer.vec3(origin);
        q.writer.vec3(mover.center1);
        q.writer.vec3(mover.center2);
        q.writer.f32(mover.radius);
        q.writer.vec3(translation);
        q.writer.queryFilter(filter);
        q.reserveCount();
        return q;
    }

    static QueryCapture beginQueryCollideMover(b3Recording recording, b3WorldId world, b3Pos origin,
            b3Capsule mover, b3QueryFilter filter) {
        QueryCapture q = new QueryCapture(recording, filter);
        q.writer.u32(b3StoreWorldId(world));
        q.writer.vec3(origin);
        q.writer.vec3(mover.center1);
        q.writer.vec3(mover.center2);
        q.writer.f32(mover.radius);
        q.writer.queryFilter(filter);
        q.reserveCount();
        return q;
    }

    static void captureOverlap(QueryCapture q, b3ShapeId id, boolean result) {
        q.writer.u64(b3StoreShapeId(id));
        q.writer.bool(result);
        q.hitCount++;
    }

    static void captureCast(QueryCapture q, b3ShapeId id, b3Pos point, b3Vec3 normal, float fraction,
            long material, int triangle, int child, float result) {
        q.writer.u64(b3StoreShapeId(id));
        q.writer.vec3(point);
        q.writer.vec3(normal);
        q.writer.f32(fraction);
        q.writer.u64(material);
        q.writer.u32(triangle);
        q.writer.u32(child);
        q.writer.f32(result);
        q.hitCount++;
    }

    static void capturePlanes(QueryCapture q, b3ShapeId id, b3PlaneResult[] planes, int count,
            boolean result) {
        q.writer.u64(b3StoreShapeId(id));
        q.writer.u32(count);
        for (int i = 0; i < count; ++i) {
            q.writer.vec3(planes[i].plane.normal);
            q.writer.f32(planes[i].plane.offset);
            q.writer.vec3(planes[i].point);
            if (isCurrentRecording(q.owner.data)) {
                q.writer.u32(planes[i].triangleIndex);
                q.writer.u32(planes[i].childIndex);
                q.writer.u32(planes[i].materialIndex);
            }
        }
        q.writer.bool(result);
        q.hitCount++;
    }

    static void finishQueryStats(QueryCapture q, int opcode, b3TreeStats stats) {
        q.patchCount();
        q.writer.u32(stats.nodeVisits);
        q.writer.u32(stats.leafVisits);
        commitQuery(q, opcode);
    }

    static void finishQueryRayClosest(QueryCapture q, b3RayResult result) {
        q.writer.u64(b3StoreShapeId(result.shapeId));
        q.writer.vec3(result.point);
        q.writer.vec3(result.normal);
        q.writer.u64(result.userMaterialId);
        q.writer.f32(result.fraction);
        q.writer.u32(result.triangleIndex);
        q.writer.u32(result.childIndex);
        q.writer.bool(result.hit);
        commitQuery(q, 0xEC);
    }

    static void finishQueryMover(QueryCapture q, float fraction) {
        q.patchCount();
        q.writer.f32(fraction);
        commitQuery(q, 0xED);
    }

    static void finishQueryCollideMover(QueryCapture q) {
        q.patchCount();
        commitQuery(q, 0xEE);
    }

    static void prepareCapture(b3Recording recording) {
        requireLive(recording);
        synchronized (recording) {
            recording.size = 0;
            recording.haveBounds = false;
            recording.accumulatedBounds = null;
            clearRegistry(recording);
        }
    }

    static void startEmptyWorld(b3Recording recording, byte[] snapshot, float lengthScale, b3WorldId world,
            long stateHash) {
        requireLive(recording);
        synchronized (recording) {
            recording.size = 0;
            recording.haveBounds = false;
            recording.accumulatedBounds = null;
            WireWriter w = new WireWriter(recording);
            w.u32(B3_REC_MAGIC);
            w.u16(recording.revised ? CURRENT_MAJOR : B3_REC_VERSION_MAJOR);
            w.u16(recording.revised ? CURRENT_MINOR : B3_REC_VERSION_MINOR);
            w.u8(8);
            w.u8(0);
            w.u8(0);
            w.u8(0);
            w.f32(lengthScale);
            w.u32(0);
            w.u32(0);
            w.u64(snapshot.length);
            w.u64(0);
            w.u64(0);
            w.bytes(snapshot);
        }
        recordStateHashForTest(recording, world, stateHash);
    }

    static void stopWorld(b3Recording recording, b3WorldId world) {
        requireLive(recording);
        b3AABB bounds = recording.haveBounds ? recording.accumulatedBounds : new b3AABB();
        recordBoundsForTest(recording, bounds);
        recordDestroyWorldForTest(recording, world);
        synchronized (recording) {
            int registryOffset = recording.size;
            WireWriter w = new WireWriter(recording);
            w.u32(recording.registryBytes.size());
            for (int i = 0; i < recording.registryBytes.size(); ++i) {
                byte[] bytes = recording.registryBytes.get(i);
                w.u8(recording.registryKinds.get(i));
                w.u32(bytes.length);
                w.bytes(bytes);
            }
            w.u32(recording.tagKeys.size());
            for (int i = 0; i < recording.tagKeys.size(); ++i) {
                w.u64(recording.tagKeys.get(i));
                w.u64(recording.tagIds.get(i));
                byte[] name = recording.tagNames.get(i);
                w.u16(name.length);
                w.bytes(name);
            }
            int registrySize = recording.size - registryOffset;
            patchU64(recording.data, 32, registryOffset);
            patchU64(recording.data, 40, registrySize);
        }
    }

    static long hash64Blob(byte[] bytes) {
        return b3Hash64NonZero(bytes, bytes.length);
    }

    static int internGeometry(b3Recording recording, int kind, byte[] source) {
        return internGeometry(recording, kind, hash64Blob(source), source);
    }

    static int internGeometry(b3Recording recording, int kind, long contentHash, byte[] source) {
        requireLive(recording);
        synchronized (recording) {
            Integer head = recording.registryDedupMap.get(contentHash);
            for (int index = head == null ? B3_NULL_INDEX
                    : head; index != B3_NULL_INDEX; index = recording.registryHashNext.get(index)) {
                if (Arrays.equals(recording.registryBytes.get(index), source)) {
                    return index;
                }
            }
            return pushGeometry(recording, kind, contentHash, source, head);
        }
    }

    static int appendGeometry(b3Recording recording, int kind, long contentHash, byte[] source) {
        requireLive(recording);
        synchronized (recording) {
            return pushGeometry(recording, kind, contentHash, source,
                    recording.registryDedupMap.get(contentHash));
        }
    }

    private static int pushGeometry(b3Recording recording, int kind, long contentHash,
            byte[] source, Integer previousHead) {
        int id = recording.registryBytes.size();
        byte[] bytes = source.clone();
        recording.registryKinds.add(kind);
        recording.registryHashes.add(contentHash);
        recording.registryBytes.add(bytes);
        recording.registryAllocations.add(b3Alloc(bytes.length));
        recording.registryHashNext.add(previousHead == null ? B3_NULL_INDEX : previousHead);
        recording.registryDedupMap.put(contentHash, id);
        return id;
    }

    static void accumulateBounds(b3Recording recording, b3AABB bounds) {
        if (recording == null) {
            return;
        }
        recording.accumulatedBounds = recording.haveBounds ? b3AABB_Union(recording.accumulatedBounds, bounds)
                : bounds.copy();
        recording.haveBounds = true;
    }

    static void recordCreateBody(b3Recording recording, b3WorldId world, b3BodyDef def, b3BodyId result) {
        record(recording, 0x10, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.bodyDef(def);
            w.u64(b3StoreBodyId(result));
        });
    }

    static void recordDestroyBody(b3Recording recording, b3BodyId body) {
        record(recording, 0x11, (B3RecordingPort.WireWriter w) -> w.u64(b3StoreBodyId(body)));
    }

    static void recordCreateSphere(b3Recording recording, b3BodyId body, b3ShapeDef def, b3Sphere sphere,
            b3ShapeId result) {
        record(recording, 0x40, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.shapeDef(def);
            w.vec3(sphere.center);
            w.f32(sphere.radius);
            w.u64(b3StoreShapeId(result));
        });
    }

    static void recordCreateCapsule(b3Recording recording, b3BodyId body, b3ShapeDef def, b3Capsule capsule,
            b3ShapeId result) {
        record(recording, 0x41, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.shapeDef(def);
            w.vec3(capsule.center1);
            w.vec3(capsule.center2);
            w.f32(capsule.radius);
            w.u64(b3StoreShapeId(result));
        });
    }

    static void recordCreateHull(b3Recording recording, b3BodyId body, b3ShapeDef def, int geometryId,
            b3ShapeId result) {
        record(recording, 0x42, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.shapeDef(def);
            w.u32(geometryId);
            w.u64(b3StoreShapeId(result));
        });
    }

    static void recordCreateMesh(b3Recording recording, b3BodyId body, b3ShapeDef def, int geometryId,
            b3Vec3 scale, b3ShapeId result) {
        record(recording, 0x43, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.shapeDef(def);
            w.u32(geometryId);
            w.vec3(scale);
            w.u64(b3StoreShapeId(result));
        });
    }

    static void recordCreateHeightField(b3Recording recording, b3BodyId body, b3ShapeDef def, int geometryId,
            b3ShapeId result) {
        record(recording, 0x44, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.shapeDef(def);
            w.u32(geometryId);
            w.u64(b3StoreShapeId(result));
        });
    }

    static void recordCreateCompound(b3Recording recording, b3BodyId body, b3ShapeDef def, int geometryId,
            b3ShapeId result) {
        record(recording, 0x45, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.shapeDef(def);
            w.u32(geometryId);
            w.u64(b3StoreShapeId(result));
        });
    }

    static void recordDestroyShape(b3Recording recording, b3ShapeId shape, boolean updateBodyMass) {
        record(recording, 0x46, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.bool(updateBodyMass);
        });
    }

    static void recordShapeSetDensity(b3Recording recording, b3ShapeId shape, float density,
            boolean updateBodyMass) {
        record(recording, 0x50, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.f32(density);
            w.bool(updateBodyMass);
        });
    }

    static void recordShapeSetFriction(b3Recording recording, b3ShapeId shape, float friction) {
        record(recording, 0x51, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.f32(friction);
        });
    }

    static void recordShapeSetRestitution(b3Recording recording, b3ShapeId shape, float restitution) {
        record(recording, 0x52, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.f32(restitution);
        });
    }

    static void recordShapeSetSurfaceMaterial(b3Recording recording, b3ShapeId shape,
            b3SurfaceMaterial material) {
        record(recording, 0x53, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.material(material);
        });
    }

    static void recordShapeSetFilter(b3Recording recording, b3ShapeId shape, b3Filter filter,
            boolean invokeContacts) {
        record(recording, 0x54, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.filter(filter);
            w.bool(invokeContacts);
        });
    }

    static void recordShapeEnableSensorEvents(b3Recording recording, b3ShapeId shape, boolean flag) {
        record(recording, 0x55, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.bool(flag);
        });
    }

    static void recordShapeEnableContactEvents(b3Recording recording, b3ShapeId shape, boolean flag) {
        record(recording, 0x56, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.bool(flag);
        });
    }

    static void recordShapeEnablePreSolveEvents(b3Recording recording, b3ShapeId shape, boolean flag) {
        record(recording, 0x57, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.bool(flag);
        });
    }

    static void recordShapeEnableHitEvents(b3Recording recording, b3ShapeId shape, boolean flag) {
        record(recording, 0x58, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.bool(flag);
        });
    }

    static void recordShapeSetSphere(b3Recording recording, b3ShapeId shape, b3Sphere sphere) {
        record(recording, 0x59, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.vec3(sphere.center);
            w.f32(sphere.radius);
        });
    }

    static void recordShapeSetCapsule(b3Recording recording, b3ShapeId shape, b3Capsule capsule) {
        record(recording, 0x5A, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.vec3(capsule.center1);
            w.vec3(capsule.center2);
            w.f32(capsule.radius);
        });
    }

    static void recordShapeSetMeshMaterial(b3Recording recording, b3ShapeId shape, b3SurfaceMaterial material,
            int index) {
        record(recording, 0x5D, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.material(material);
            w.u32(index);
        });
    }

    static void recordShapeSetHull(b3Recording recording, b3ShapeId shape, b3HullData hull) {
        int geometryId = internGeometry(recording, 0, B3HullFormat.write(hull, false));
        record(recording, 0x5E, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.u32(geometryId);
        });
    }

    static void recordShapeSetMesh(b3Recording recording, b3ShapeId shape, b3MeshData mesh, b3Vec3 scale) {
        int geometryId = internGeometry(recording, 1, B3MeshFormat.write(mesh, false, recording.revised));
        record(recording, 0x5F, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.u32(geometryId);
            w.vec3(scale);
        });
    }

    static void recordShapeSetName(b3Recording recording, b3ShapeId shape, String name) {
        record(recording, 0x5C, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.string(name);
        });
    }

    static void recordShapeApplyBuoyancy(b3Recording recording, b3ShapeId id, b3Vec3 normal, b3Pos point,
            float density, b3Vec3 velocity, float linearDrag, float angularDrag, boolean wake) {
        record(recording, 0x60, (WireWriter w) -> {
            w.u64(b3StoreShapeId(id));
            w.vec3(normal);
            w.vec3(point);
            w.f32(density);
            w.vec3(velocity);
            w.f32(linearDrag);
            w.f32(angularDrag);
            w.bool(wake);
        });
    }

    static void recordShapeApplyWind(b3Recording recording, b3ShapeId shape, b3Vec3 wind, float drag,
            float lift, float maxSpeed, boolean wake) {
        record(recording, 0x5B, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreShapeId(shape));
            w.vec3(wind);
            w.f32(drag);
            w.f32(lift);
            if (!recording.revised) {
                w.f32(maxSpeed);
            }
            w.bool(wake);
        });
    }

    static void recordCreateMoverJoint(b3Recording recording, b3WorldId world, b3MoverJointDef def,
            b3JointId result) {
        record(recording, 0x81, (WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.jointDef(def.base);
            w.vec3(def.linearVelocity);
            w.f32(def.maxForce);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreatePogoJoint(b3Recording recording, b3WorldId world, b3PogoJointDef def,
            b3JointId result) {
        record(recording, 0x84, (WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.jointDef(def.base);
            w.vec3(def.normal);
            w.f32(def.hertz);
            w.f32(def.dampingRatio);
            w.f32(def.restLength);
            w.f32(def.maxTensionForce);
            w.f32(def.maxCompressionForce);
            w.f32(def.impulse);
            w.f32(def.velocity);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreateMotionLockJoint(b3Recording recording, b3WorldId world, b3MotionLockJointDef def,
            b3JointId result) {
        record(recording, 0x8B, (WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.jointDef(def.base);
            w.bool(def.lockLinearX);
            w.bool(def.lockLinearY);
            w.bool(def.lockLinearZ);
            w.bool(def.lockAngularXY);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreateTireJoint(b3Recording recording, b3WorldId world, b3TireJointDef def,
            b3JointId result) {
        record(recording, 0x8E, (WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.jointDef(def.base);
            w.vec3(def.normal);
            w.f32(def.radius);
            w.f32(def.halfWidth);
            w.f32(def.maxSuspensionLength);
            w.f32(def.restLength);
            w.f32(def.suspensionHertz);
            w.f32(def.suspensionDampingRatio);
            w.f32(def.bumpDampingRatio);
            w.f32(def.maxSuspensionForce);
            w.f32(def.bumpStopHertz);
            w.f32(def.bumpStopDampingRatio);
            w.f32(def.lateralFriction);
            w.f32(def.rollingFriction);
            w.f32(def.rollingResistance);
            w.f32(def.brakeForce);
            w.f32(def.tireForceHeight);
            w.f32(def.suspensionImpulse);
            w.f32(def.stopImpulse);
            w.f32(def.lateralImpulse);
            w.f32(def.rollingImpulse);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreateParallelJoint(b3Recording recording, b3WorldId world, b3ParallelJointDef def,
            b3JointId result) {
        record(recording, 0x90, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.parallelJointDef(def);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreateDistanceJoint(b3Recording recording, b3WorldId world, b3DistanceJointDef def,
            b3JointId result) {
        record(recording, 0x91, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.distanceJointDef(def);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreateFilterJoint(b3Recording recording, b3WorldId world, b3FilterJointDef def,
            b3JointId result) {
        record(recording, 0x92, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.jointDef(def.base);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreateMotorJoint(b3Recording recording, b3WorldId world, b3MotorJointDef def,
            b3JointId result) {
        record(recording, 0x93, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.motorJointDef(def);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreatePrismaticJoint(b3Recording recording, b3WorldId world, b3PrismaticJointDef def,
            b3JointId result) {
        record(recording, 0x94, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.prismaticJointDef(def);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreateRevoluteJoint(b3Recording recording, b3WorldId world, b3RevoluteJointDef def,
            b3JointId result) {
        record(recording, 0x95, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.revoluteJointDef(def);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreateSphericalJoint(b3Recording recording, b3WorldId world, b3SphericalJointDef def,
            b3JointId result) {
        record(recording, 0x96, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.sphericalJointDef(def);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreateWeldJoint(b3Recording recording, b3WorldId world, b3WeldJointDef def,
            b3JointId result) {
        record(recording, 0x97, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.weldJointDef(def);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordCreateWheelJoint(b3Recording recording, b3WorldId world, b3WheelJointDef def,
            b3JointId result) {
        record(recording, 0x98, (B3RecordingPort.WireWriter w) -> {
            w.u32(b3StoreWorldId(world));
            w.wheelJointDef(def);
            w.u64(b3StoreJointId(result));
        });
    }

    static void recordDestroyJoint(b3Recording recording, b3JointId joint, boolean wakeAttached) {
        record(recording, 0x99, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(wakeAttached);
        });
    }

    static void recordMoverJointSetLinearVelocity(b3Recording recording, b3JointId id,
            b3Vec3 value) {
        record(recording, 0x82, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.vec3(value);
        });
    }

    static void recordMoverJointSetMaxVelocityForce(b3Recording recording, b3JointId id,
            float value) {
        record(recording, 0x83, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.f32(value);
        });
    }

    static void recordPogoJointSetRestLength(b3Recording recording, b3JointId id,
            float value) {
        record(recording, 0x85, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.f32(value);
        });
    }

    static void recordPogoJointSetSpringHertz(b3Recording recording, b3JointId id,
            float value) {
        record(recording, 0x86, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.f32(value);
        });
    }

    static void recordPogoJointSetSpringDampingRatio(b3Recording recording, b3JointId id,
            float value) {
        record(recording, 0x87, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.f32(value);
        });
    }

    static void recordPogoJointSetMaxTensionForce(b3Recording recording, b3JointId id,
            float value) {
        record(recording, 0x88, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.f32(value);
        });
    }

    static void recordPogoJointSetMaxCompressionForce(b3Recording recording, b3JointId id,
            float value) {
        record(recording, 0x89, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.f32(value);
        });
    }

    static void recordPogoJointSetNormal(b3Recording recording, b3JointId id,
            b3Vec3 value) {
        record(recording, 0x8A, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.vec3(value);
        });
    }

    static void recordMotionLockJointEnableLinearLock(b3Recording recording, b3JointId id,
            int axis, boolean flag) {
        record(recording, 0x8C, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.u32(axis);
            w.bool(flag);
        });
    }

    static void recordMotionLockJointEnableAngularLock(b3Recording recording, b3JointId id,
            boolean flag) {
        record(recording, 0x8D, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.bool(flag);
        });
    }

    static void recordTireJointSetContact(b3Recording recording, b3JointId id,
            b3Vec3 localPointA, b3Vec3 normal) {
        record(recording, 0x8F, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.vec3(localPointA);
            w.vec3(normal);
        });
    }

    static void recordTireJointSetBrakeForce(b3Recording recording, b3JointId id,
            float force) {
        record(recording, 0x71, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.f32(force);
        });
    }

    static void recordRevoluteJointSetMaxSpringTorque(b3Recording recording, b3JointId id,
            float torque) {
        record(recording, 0x72, (WireWriter w) -> {
            w.u64(b3StoreJointId(id));
            w.f32(torque);
        });
    }

    static void recordJointSetLocalFrameA(b3Recording recording, b3JointId joint, b3Transform frame) {
        record(recording, 0x9A, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.transform(frame);
        });
    }

    static void recordJointSetLocalFrameB(b3Recording recording, b3JointId joint, b3Transform frame) {
        record(recording, 0x9B, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.transform(frame);
        });
    }

    static void recordJointSetCollideConnected(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0x9C, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordJointWakeBodies(b3Recording recording, b3JointId joint) {
        record(recording, 0x9D, (B3RecordingPort.WireWriter w) -> w.u64(b3StoreJointId(joint)));
    }

    static void recordJointSetConstraintTuning(b3Recording recording, b3JointId joint, float hertz,
            float dampingRatio) {
        record(recording, 0x9E, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(hertz);
            w.f32(dampingRatio);
        });
    }

    static void recordJointSetForceThreshold(b3Recording recording, b3JointId joint, float threshold) {
        record(recording, 0x9F, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(threshold);
        });
    }

    static void recordJointSetTorqueThreshold(b3Recording recording, b3JointId joint, float threshold) {
        record(recording, 0xA0, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(threshold);
        });
    }

    static void recordParallelJointSetSpringHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xA1, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordParallelJointSetSpringDampingRatio(b3Recording recording, b3JointId joint,
            float value) {
        record(recording, 0xA2, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordParallelJointSetMaxTorque(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xA3, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordDistanceJointSetLength(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xA4, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordDistanceJointEnableSpring(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xA5, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordDistanceJointSetSpringForceRange(b3Recording recording, b3JointId joint, float lower,
            float upper) {
        record(recording, 0xA6, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(lower);
            w.f32(upper);
        });
    }

    static void recordDistanceJointSetSpringHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xA7, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordDistanceJointSetSpringDampingRatio(b3Recording recording, b3JointId joint,
            float value) {
        record(recording, 0xA8, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordDistanceJointEnableLimit(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xA9, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordDistanceJointSetLengthRange(b3Recording recording, b3JointId joint, float lower,
            float upper) {
        record(recording, 0xAA, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(lower);
            w.f32(upper);
        });
    }

    static void recordDistanceJointEnableMotor(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xAB, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordDistanceJointSetMotorSpeed(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xAC, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordDistanceJointSetMaxMotorForce(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xAD, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordMotorJointSetLinearVelocity(b3Recording recording, b3JointId joint, b3Vec3 value) {
        record(recording, 0xAE, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.vec3(value);
        });
    }

    static void recordMotorJointSetAngularVelocity(b3Recording recording, b3JointId joint, b3Vec3 value) {
        record(recording, 0xAF, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.vec3(value);
        });
    }

    static void recordMotorJointSetMaxVelocityForce(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xB0, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordMotorJointSetMaxVelocityTorque(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xB1, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordMotorJointSetLinearHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xB2, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordMotorJointSetLinearDampingRatio(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xB3, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordMotorJointSetAngularHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xB4, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordMotorJointSetAngularDampingRatio(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xB5, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordMotorJointSetMaxSpringForce(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xB6, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordMotorJointSetMaxSpringTorque(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xB7, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordPrismaticJointEnableSpring(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xB8, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordPrismaticJointSetSpringHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xB9, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordPrismaticJointSetSpringDampingRatio(b3Recording recording, b3JointId joint,
            float value) {
        record(recording, 0xBA, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordPrismaticJointSetTargetTranslation(b3Recording recording, b3JointId joint,
            float value) {
        record(recording, 0xBB, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordPrismaticJointEnableLimit(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xBC, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordPrismaticJointSetLimits(b3Recording recording, b3JointId joint, float lower,
            float upper) {
        record(recording, 0xBD, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(lower);
            w.f32(upper);
        });
    }

    static void recordPrismaticJointEnableMotor(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xBE, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordPrismaticJointSetMotorSpeed(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xBF, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordPrismaticJointSetMaxMotorForce(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xC0, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordRevoluteJointEnableSpring(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xC1, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordRevoluteJointSetSpringHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xC2, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordRevoluteJointSetSpringDampingRatio(b3Recording recording, b3JointId joint,
            float value) {
        record(recording, 0xC3, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordRevoluteJointSetTargetAngle(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xC4, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordRevoluteJointEnableLimit(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xC5, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordRevoluteJointSetLimits(b3Recording recording, b3JointId joint, float lower,
            float upper) {
        record(recording, 0xC6, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(lower);
            w.f32(upper);
        });
    }

    static void recordRevoluteJointEnableMotor(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xC7, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordRevoluteJointSetMotorSpeed(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xC8, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordRevoluteJointSetMaxMotorTorque(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xC9, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordSphericalJointEnableConeLimit(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xCA, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordSphericalJointSetConeLimit(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xCB, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordSphericalJointEnableTwistLimit(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xCC, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordSphericalJointSetTwistLimits(b3Recording recording, b3JointId joint, float lower,
            float upper) {
        record(recording, 0xCD, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(lower);
            w.f32(upper);
        });
    }

    static void recordSphericalJointEnableSpring(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xCE, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordSphericalJointSetSpringHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xCF, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordSphericalJointSetSpringDampingRatio(b3Recording recording, b3JointId joint,
            float value) {
        record(recording, 0xD0, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordSphericalJointSetTargetRotation(b3Recording recording, b3JointId joint, b3Quat value) {
        record(recording, 0xD1, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.quat(value);
        });
    }

    static void recordSphericalJointEnableMotor(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xD2, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordSphericalJointSetMotorVelocity(b3Recording recording, b3JointId joint, b3Vec3 value) {
        record(recording, 0xD3, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.vec3(value);
        });
    }

    static void recordSphericalJointSetMaxMotorTorque(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xD4, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWeldJointSetLinearHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xD5, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWeldJointSetLinearDampingRatio(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xD6, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWeldJointSetAngularHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xD7, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWeldJointSetAngularDampingRatio(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xD8, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWheelJointEnableSuspension(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xD9, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordWheelJointSetSuspensionHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xDA, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWheelJointSetSuspensionDampingRatio(b3Recording recording, b3JointId joint,
            float value) {
        record(recording, 0xDB, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWheelJointEnableSuspensionLimit(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xDC, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordWheelJointSetSuspensionLimits(b3Recording recording, b3JointId joint, float lower,
            float upper) {
        record(recording, 0xDD, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(lower);
            w.f32(upper);
        });
    }

    static void recordWheelJointEnableSpinMotor(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xDE, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordWheelJointSetSpinMotorSpeed(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xDF, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWheelJointSetMaxSpinTorque(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xE0, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWheelJointEnableSteering(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xE1, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordWheelJointSetSteeringHertz(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xE2, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWheelJointSetSteeringDampingRatio(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xE3, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWheelJointSetMaxSteeringTorque(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xE4, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordWheelJointEnableSteeringLimit(b3Recording recording, b3JointId joint, boolean flag) {
        record(recording, 0xE5, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.bool(flag);
        });
    }

    static void recordWheelJointSetSteeringLimits(b3Recording recording, b3JointId joint, float lower,
            float upper) {
        record(recording, 0xE6, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(lower);
            w.f32(upper);
        });
    }

    static void recordWheelJointSetTargetSteeringAngle(b3Recording recording, b3JointId joint, float value) {
        record(recording, 0xE7, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreJointId(joint));
            w.f32(value);
        });
    }

    static void recordBodySetLinearVelocity(b3Recording recording, b3BodyId body, b3Vec3 velocity) {
        record(recording, 0x21, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.vec3(velocity);
        });
    }

    static void recordBodySetTransform(b3Recording recording, b3BodyId body, b3Pos position,
            b3Quat rotation) {
        record(recording, 0x20, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.vec3(position);
            w.quat(rotation);
        });
    }

    static void recordBodySetType(b3Recording recording, b3BodyId body, int type) {
        record(recording, 0x22, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.u32(type);
        });
    }

    static void recordBodySetName(b3Recording recording, b3BodyId body, String name) {
        record(recording, 0x23, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.string(name);
        });
    }

    static void recordBodySetAngularVelocity(b3Recording recording, b3BodyId body, b3Vec3 velocity) {
        record(recording, 0x24, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.vec3(velocity);
        });
    }

    static void recordBodySetTargetTransform(b3Recording recording, b3BodyId body, b3WorldTransform target,
            float timeStep, boolean wake) {
        record(recording, 0x25, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.vec3(target.p);
            w.quat(target.q);
            w.f32(timeStep);
            w.bool(wake);
        });
    }

    static void recordBodyApplyForce(b3Recording recording, b3BodyId body, b3Vec3 force, b3Pos point,
            boolean wake) {
        record(recording, 0x26, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.vec3(force);
            w.vec3(point);
            w.bool(wake);
        });
    }

    static void recordBodyApplyForceToCenter(b3Recording recording, b3BodyId body, b3Vec3 force,
            boolean wake) {
        record(recording, 0x27, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.vec3(force);
            w.bool(wake);
        });
    }

    static void recordBodyApplyTorque(b3Recording recording, b3BodyId body, b3Vec3 torque, boolean wake) {
        record(recording, 0x28, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.vec3(torque);
            w.bool(wake);
        });
    }

    static void recordBodyApplyLinearImpulse(b3Recording recording, b3BodyId body, b3Vec3 impulse,
            b3Pos point, boolean wake) {
        record(recording, 0x29, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.vec3(impulse);
            w.vec3(point);
            w.bool(wake);
        });
    }

    static void recordBodyApplyLinearImpulseToCenter(b3Recording recording, b3BodyId body, b3Vec3 impulse,
            boolean wake) {
        record(recording, 0x2A, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.vec3(impulse);
            w.bool(wake);
        });
    }

    static void recordBodyApplyAngularImpulse(b3Recording recording, b3BodyId body, b3Vec3 impulse,
            boolean wake) {
        record(recording, 0x2B, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.vec3(impulse);
            w.bool(wake);
        });
    }

    static void recordBodySetMassData(b3Recording recording, b3BodyId body, b3MassData massData) {
        record(recording, 0x2C, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.massData(massData);
        });
    }

    static void recordBodyApplyMassFromShapes(b3Recording recording, b3BodyId body) {
        record(recording, 0x2D, (B3RecordingPort.WireWriter w) -> w.u64(b3StoreBodyId(body)));
    }

    static void recordBodySetLinearDamping(b3Recording recording, b3BodyId body, float value) {
        record(recording, 0x2E, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.f32(value);
        });
    }

    static void recordBodySetAngularDamping(b3Recording recording, b3BodyId body, float value) {
        record(recording, 0x2F, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.f32(value);
        });
    }

    static void recordBodySetGravityScale(b3Recording recording, b3BodyId body, float value) {
        record(recording, 0x30, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.f32(value);
        });
    }

    static void recordBodySetAwake(b3Recording recording, b3BodyId body, boolean awake) {
        record(recording, 0x31, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.bool(awake);
        });
    }

    static void recordBodyEnableSleep(b3Recording recording, b3BodyId body, boolean flag) {
        record(recording, 0x32, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.bool(flag);
        });
    }

    static void recordBodySetSleepThreshold(b3Recording recording, b3BodyId body, float value) {
        record(recording, 0x33, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.f32(value);
        });
    }

    static void recordBodyDisable(b3Recording recording, b3BodyId body) {
        record(recording, 0x34, (B3RecordingPort.WireWriter w) -> w.u64(b3StoreBodyId(body)));
    }

    static void recordBodyEnable(b3Recording recording, b3BodyId body) {
        record(recording, 0x35, (B3RecordingPort.WireWriter w) -> w.u64(b3StoreBodyId(body)));
    }

    static void recordBodySetMotionLocks(b3Recording recording, b3BodyId body, b3MotionLocks locks) {
        record(recording, 0x36, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            if (recording.revised) {
                w.bool(locks.angularX);
            } else {
                w.locks(locks);
            }
        });
    }

    static void recordBodySetBullet(b3Recording recording, b3BodyId body, boolean flag) {
        record(recording, 0x37, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.bool(flag);
        });
    }

    static void recordBodyEnableContactRecycling(b3Recording recording, b3BodyId body, boolean flag) {
        record(recording, 0x38, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.bool(flag);
        });
    }

    static void recordBodyEnableHitEvents(b3Recording recording, b3BodyId body, boolean flag) {
        record(recording, 0x39, (B3RecordingPort.WireWriter w) -> {
            w.u64(b3StoreBodyId(body));
            w.bool(flag);
        });
    }

    static boolean validateReplay(byte[] source, int size, int workerCount) {
        ReplaySession session = createReplaySession(source, size, workerCount, null, null, null);
        if (session == null) {
            return false;
        }
        try {
            while (!session.destroyed && session.reader.cursor < session.registryEnd) {
                if (!dispatchReplayOne(session) || session.diverged) {
                    return false;
                }
            }
            return session.destroyed && !session.diverged && session.reader.ok
                    && session.reader.cursor == session.registryEnd;
        } finally {
            destroyReplaySession(session);
        }
    }

    private static int expandBodyFlags(int flags) {
        return ((flags & ~1) << 5) | ((flags & 1) != 0 ? 56 : 0);
    }

    private static boolean restoreSupportedSnapshot(byte[] data, int start, int end, b3WorldId world,
            HashMap<Long, b3BodyId> bodies, HashMap<Long, b3ShapeId> shapes,
            ArrayList<RegistrySeed> registry) {
        WireReader r = new WireReader(data, start, end);
        if (r.u32() != 0x33534E42) {
            return false;
        }
        int version = r.u32();
        boolean revised = version == 12;
        boolean current = version == 11 || revised;
        if (!current || r.u32() != (revised ? SNAPSHOT_12_LAYOUT : 0x2b80ea51) || r.u32() != 0) {
            return false;
        }
        int stepOffset = current ? 64 : 56;
        int capacityOffset = current ? 92 : 80;
        long snapshotStepIndex = longAt(data, start + stepOffset);
        int snapshotSplitIslandId = intAt(data, start + stepOffset + 8);
        float snapshotInvH = floatAt(data, start + stepOffset + 12);
        float snapshotInvDt = floatAt(data, start + stepOffset + 16);
        int snapshotEndEventArrayIndex = intAt(data, start + stepOffset + 20);
        if (snapshotStepIndex < 0 || snapshotSplitIslandId < B3_NULL_INDEX
                || snapshotEndEventArrayIndex != 0 && snapshotEndEventArrayIndex != 1
                || !skip(r, current ? 97 : 85)) {
            return false;
        }
        B3WorldPort.restoreMaxCapacityForReplay(world, intAt(data, start + capacityOffset),
                intAt(data, start + capacityOffset + 4), intAt(data, start + capacityOffset + 8),
                intAt(data, start + capacityOffset + 12), intAt(data, start + capacityOffset + 16));
        int[] snapshotPoolNextIndices = new int[6];
        int[][] snapshotPoolFreeIds = new int[6][];
        for (int i = 0; i < 6; ++i) {
            int nextIndex = r.i32();
            int freeCount = r.i32();
            if (nextIndex < 0 || freeCount < 0 || freeCount > nextIndex) {
                return false;
            }
            int[] freeIds = new int[freeCount];
            for (int j = 0; j < freeCount; ++j) {
                int id = r.i32();
                if (id < 0 || id >= nextIndex) {
                    return false;
                }
                freeIds[j] = id;
            }
            snapshotPoolNextIndices[i] = nextIndex;
            snapshotPoolFreeIds[i] = freeIds;
        }
        int islandPoolNextIndex = snapshotPoolNextIndices[4];
        int islandPoolFreeCount = snapshotPoolFreeIds[4].length;
        int setCount = r.i32();
        if (setCount != snapshotPoolNextIndices[5] || setCount < 3 || setCount > (end - r.cursor) / 24) {
            return false;
        }
        int[] setIndices = new int[setCount];
        int[][] setBodyIds = new int[setCount][];
        int[][] setContactIds = new int[setCount][];
        int[][] setJointIds = new int[setCount][];
        HashMap<Integer, SeedBodySim> sims = new HashMap<>();
        HashMap<Integer, SnapshotDistanceJointSimSeed> solverJointSimSeeds = new HashMap<>();
        for (int set = 0; set < setCount; ++set) {
            int setIndex = r.i32();
            int simCount = r.i32();
            setIndices[set] = setIndex;
            if (simCount < 0 || simCount > (end - r.cursor) / 252) {
                return false;
            }
            SeedBodySim[] ordered = new SeedBodySim[simCount];
            setBodyIds[set] = new int[simCount];
            for (int i = 0; i < simCount; ++i) {
                int offset = take(r, current ? 252 : 220);
                if (offset < 0) {
                    return false;
                }
                SeedBodySim sim = new SeedBodySim();
                sim.setIndex = setIndex;
                sim.position = new b3Pos(vecAt(data, offset));
                sim.rotation = quatAt(data, offset + 12);
                sim.maxAngularVelocity = current ? 0 : floatAt(data, offset + 196);
                sim.linearDamping = floatAt(data, offset + (current ? 236 : 200));
                sim.angularDamping = floatAt(data, offset + (current ? 240 : 204));
                sim.gravityScale = floatAt(data, offset + (current ? 244 : 208));
                sim.bodyId = intAt(data, offset + (current ? 248 : 212));
                sim.flags = intAt(data, offset + (current ? 40 : 216));
                if (revised) {
                    sim.flags = expandBodyFlags(sim.flags);
                }
                if (current) {
                    sim.worldCenter = new b3Pos(vecAt(data, offset + 28));
                    sim.minExtent = floatAt(data, offset + 44);
                    sim.maxExtent = vecAt(data, offset + 48);
                    sim.localCenter = vecAt(data, offset + 88);
                    sim.force = vecAt(data, offset + 100);
                    sim.torque = vecAt(data, offset + 112);
                    sim.inverseMass = floatAt(data, offset + 124);
                    sim.inertia = matrixAt(data, offset + 128);
                    sim.localInverseInertia = matrixAt(data, offset + 164);
                    sim.worldInverseInertia = matrixAt(data, offset + 200);
                }
                ordered[i] = sim;
                setBodyIds[set][i] = sim.bodyId;
                if (sims.put(sim.bodyId, sim) != null) {
                    return false;
                }
            }
            int stateCount = r.i32();
            if (stateCount < 0 || stateCount > (end - r.cursor) / 64
                    || stateCount != 0 && stateCount != simCount) {
                return false;
            }
            for (int i = 0; i < stateCount; ++i) {
                int offset = take(r, current ? 64 : 56);
                if (offset < 0) {
                    return false;
                }
                ordered[i].linearVelocity = vecAt(data, offset);
                ordered[i].angularVelocity = vecAt(data, offset + (current ? 16 : 12));
                ordered[i].stateFlags = intAt(data, offset + (current ? 44 : 52));
                if (revised) {
                    ordered[i].stateFlags = expandBodyFlags(ordered[i].stateFlags);
                }
            }
            int setJointCount = r.i32();
            if (setJointCount < 0 || setJointCount > (end - r.cursor) / (revised ? 460 : 444)) {
                return false;
            }
            setJointIds[set] = new int[setJointCount];
            for (int i = 0; i < setJointCount; ++i) {
                int offset = take(r, revised ? 460 : 444);
                SnapshotDistanceJointSimSeed seed = readSnapshotJointSim(data, offset, revised);
                if (seed == null || solverJointSimSeeds.put(seed.jointId, seed) != null) {
                    return false;
                }
                setJointIds[set][i] = seed.jointId;
            }
            int contactCount = r.i32();
            if (contactCount < 0 || contactCount > (end - r.cursor) / 4) {
                return false;
            }
            setContactIds[set] = new int[contactCount];
            for (int i = 0; i < contactCount; i++) {
                setContactIds[set][i] = r.i32();
            }
            int islandCount = r.i32();
            if (islandCount < 0 || !skip(r, 4L * islandCount)) {
                return false;
            }
        }
        int bodyCount = r.i32();
        if (bodyCount != snapshotPoolNextIndices[0] || bodyCount < 0 || bodyCount > (end - r.cursor) / 96) {
            return false;
        }
        byte[][] bodyImages = new byte[bodyCount][];
        b3BodyId[] actualBodies = new b3BodyId[bodyCount];
        int[] bodyNameIds = new int[bodyCount];
        boolean[] disableAfterJoints = new boolean[bodyCount];
        boolean replayDisabledLifecycle = islandPoolNextIndex > 0 && islandPoolFreeCount > 0;
        for (int i = 0; i < bodyCount; ++i) {
            int offset = take(r, current ? 96 : 128);
            SeedBodySim sim = sims.get(i);
            if (offset < 0) {
                return false;
            }
            bodyImages[i] = Arrays.copyOfRange(data, offset, offset + 96);
            int generation = u16At(data, offset + 92);
            int slotId = intAt(data, offset + 76);
            boolean live = slotId == i;
            if (!live && (slotId != -1 || sim != null) || live && sim == null) {
                return false;
            }
            B3WorldPort.prepareSnapshotSlotForReplay(world, 0, i, generation, live,
                    Arrays.copyOfRange(data, offset, offset + 96));
            if (!live) {
                continue;
            }
            int snapshotBodyFlags = intAt(data, offset + 80);
            if (revised) {
                snapshotBodyFlags = expandBodyFlags(snapshotBodyFlags);
            }
            bodyNameIds[i] = intAt(data, offset + (current ? 84 : 116));
            b3BodyDef def = b3DefaultBodyDef();
            def.type = intAt(data, offset + (current ? 88 : 120));
            if (current) {
                def.safetyFactor = floatAt(data, offset + 64);
                sim.mass = floatAt(data, offset + 68);
            }
            def.position = new b3Pos(sim.position);
            def.rotation = sim.rotation;
            def.linearVelocity = sim.linearVelocity == null ? new b3Vec3() : sim.linearVelocity;
            def.angularVelocity = sim.angularVelocity == null ? new b3Vec3() : sim.angularVelocity;
            def.linearDamping = sim.linearDamping;
            def.angularDamping = sim.angularDamping;
            def.gravityScale = sim.gravityScale;
            def.sleepThreshold = floatAt(data, offset + 52);
            int f = sim.flags;
            def.motionLocks.linearX = (f & 1) != 0;
            def.motionLocks.linearY = (f & 2) != 0;
            def.motionLocks.linearZ = (f & 4) != 0;
            def.motionLocks.angularX = (f & 8) != 0;
            def.motionLocks.angularY = (f & 16) != 0;
            def.motionLocks.angularZ = (f & 32) != 0;
            def.isBullet = (f & 0x80) != 0;
            def.allowFastRotation = (f & 0x400) != 0;
            def.enableSleep = (f & 0x2000) != 0;
            def.enableContactRecycling = (f & 0x4000) != 0;
            boolean recreateDisable = sim.setIndex == 1 && def.type != b3_staticBody
                    && replayDisabledLifecycle;
            def.isAwake = sim.setIndex == 2 || recreateDisable;
            def.isEnabled = sim.setIndex != 1 || recreateDisable;
            disableAfterJoints[i] = recreateDisable;
            b3BodyId actual = b3CreateBody(world, def);
            if (actual.index1 != i + 1 || actual.generation != generation) {
                return false;
            }
            B3WorldPort.restoreBodyMoveIndexForReplay(actual, intAt(data, offset + (current ? 72 : 104)));
            B3WorldPort.restoreBodySleepTimeForReplay(actual, floatAt(data, offset + 56),
                    floatAt(data, offset + 60));
            if (!current) {
                B3WorldPort.restoreBodyMaxAngularVelocityForReplay(actual, sim.maxAngularVelocity);
            }
            B3WorldPort.restoreBodySnapshotFlagsForReplay(actual, snapshotBodyFlags, sim.flags,
                    sim.stateFlags);
            actualBodies[i] = actual;
            bodies.put(handleKey(((long) (i + 1) << 32) | generation), actual);
        }
        int shapeCount = r.i32();
        if (shapeCount != snapshotPoolNextIndices[1] || shapeCount < 0
                || shapeCount > (end - r.cursor) / 216) {
            return false;
        }
        byte[][] shapeImages = new byte[shapeCount][];
        b3ShapeId[] actualShapes = new b3ShapeId[shapeCount];
        int[] shapeTypes = new int[shapeCount];
        int[] shapeNameIds = new int[shapeCount];
        int[] snapshotProxyKeys = new int[shapeCount];
        b3AABB[] snapshotShapeBounds = new b3AABB[shapeCount];
        int expectedSensorIndex = 0;
        for (int i = 0; i < shapeCount; ++i) {
            int offset = take(r, current ? 208 : 232);
            if (offset < 0) {
                return false;
            }
            shapeImages[i] = Arrays.copyOfRange(data, offset, offset + 208);
            int generation = u16At(data, offset + 172);
            int slotId = intAt(data, offset);
            boolean live = slotId == i;
            if (!live && slotId != -1) {
                return false;
            }
            B3WorldPort.prepareSnapshotSlotForReplay(world, 1, i, generation, live,
                    Arrays.copyOfRange(data, offset, offset + 208));
            if (!live) {
                if (r.i32() != 0 || r.i32() != -1) {
                    return false;
                }
                continue;
            }
            int type = intAt(data, offset + 24);
            int bodyId = intAt(data, offset + 4);
            int sensorIndex = intAt(data, offset + 16);
            boolean isSensor = sensorIndex != B3_NULL_INDEX;
            if (isSensor) {
                expectedSensorIndex++;
            }
            shapeNameIds[i] = intAt(data, offset + (current ? 168 : 192));
            snapshotProxyKeys[i] = intAt(data, offset + 20);
            if (type != b3_sphereShape && type != b3_capsuleShape && type != b3_hullShape
                    && type != b3_meshShape && type != b3_heightShape && type != b3_compoundShape
                    || bodyId < 0 || bodyId >= actualBodies.length || actualBodies[bodyId] == null
                    || isSensor && (sensorIndex < 0 || sensorIndex >= shapeCount)) {
                return false;
            }
            int materialCount = r.i32();
            if (materialCount < 0 || materialCount > (end - r.cursor) / 40) {
                return false;
            }
            b3SurfaceMaterial[] ownedMaterials = new b3SurfaceMaterial[materialCount];
            for (int m = 0; m < materialCount; ++m) {
                int materialOffset = take(r, 40);
                if (materialOffset < 0) {
                    return false;
                }
                ownedMaterials[m] = materialAt(data, materialOffset);
            }
            if (r.i32() != type) {
                return false;
            }
            b3Sphere sphere = null;
            b3Capsule capsule = null;
            b3HullData hull = null;
            b3MeshData mesh = null;
            b3HeightFieldData heightField = null;
            b3CompoundData compound = null;
            b3Vec3 meshScale = null;
            if (type == b3_sphereShape) {
                sphere = new b3Sphere(r.vec3(), r.f32());
            } else if (type == b3_capsuleShape) {
                capsule = new b3Capsule(r.vec3(), r.vec3(), r.f32());
            } else {
                int geometryId = r.i32();
                int kind = type == b3_hullShape ? 0
                        : type == b3_meshShape ? 1 : type == b3_heightShape ? 2 : 3;
                if (geometryId < 0 || geometryId >= registry.size()
                        || registry.get(geometryId).kind != kind) {
                    return false;
                }
                if (type == b3_hullShape) {
                    hull = current ? B3HullFormat.read(registry.get(geometryId).bytes)
                            : B3CompoundPort.convertHullFromBytes(registry.get(geometryId).bytes);
                } else if (type == b3_meshShape) {
                    mesh = current ? B3MeshFormat.read(registry.get(geometryId).bytes)
                            : B3CompoundPort.convertMeshFromBytes(registry.get(geometryId).bytes);
                    meshScale = r.vec3();
                } else if (type == b3_heightShape) {
                    heightField = current ? B3HeightFieldFormat.read(registry.get(geometryId).bytes)
                            : B3HeightFieldPort.convertFromBytes(registry.get(geometryId).bytes);
                } else {
                    byte[] compoundBytes = registry.get(geometryId).bytes.clone();
                    compound = current ? B3CompoundFormat.read(compoundBytes)
                            : B3CompoundPort.convertFromBytes(compoundBytes, compoundBytes.length);
                }
                if (type == b3_hullShape && hull == null || type == b3_meshShape && mesh == null
                        || type == b3_heightShape && heightField == null
                        || type == b3_compoundShape && compound == null) {
                    return false;
                }
                Arrays.fill(data, offset + (current ? 176 : 200), offset + (current ? 208 : 232), (byte) 0);
            }
            if (!r.ok) {
                return false;
            }
            b3ShapeDef def = b3DefaultShapeDef();
            int shapeFlags = data[offset + (current ? 174 : 198)] & 0xff;
            def.density = floatAt(data, offset + 28);
            def.explosionScale = floatAt(data, offset + 32);
            def.baseMaterial = materialAt(data, offset + (current ? 80 : 104));
            def.filter.categoryBits = longAt(data, offset + (current ? 128 : 152));
            def.filter.maskBits = longAt(data, offset + (current ? 136 : 160));
            def.filter.groupIndex = intAt(data, offset + (current ? 144 : 168));
            def.enableSensorEvents = (shapeFlags & 1) != 0;
            def.enableContactEvents = (shapeFlags & 2) != 0;
            def.enableCustomFiltering = (shapeFlags & 4) != 0;
            def.enableHitEvents = (shapeFlags & 8) != 0;
            def.enablePreSolveEvents = (shapeFlags & 16) != 0;
            def.enableSpeculativeContact = (shapeFlags & 64) != 0;
            def.isSensor = isSensor;
            if (materialCount > 0) {
                def.materials = ownedMaterials;
                def.materialCount = materialCount;
            }
            b3ShapeId actual = type == b3_sphereShape ? b3CreateSphereShape(actualBodies[bodyId], def, sphere)
                    : type == b3_capsuleShape ? b3CreateCapsuleShape(actualBodies[bodyId], def, capsule)
                            : type == b3_hullShape ? b3CreateHullShape(actualBodies[bodyId], def, hull)
                                    : type == b3_meshShape
                                            ? b3CreateMeshShape(actualBodies[bodyId], def, mesh, meshScale)
                                            : type == b3_heightShape
                                                    ? b3CreateHeightFieldShape(actualBodies[bodyId], def,
                                                            heightField)
                                                    : b3CreateCompoundShape(actualBodies[bodyId], def,
                                                            compound);
            if (actual.index1 != i + 1 || actual.generation != generation) {
                return false;
            }
            B3WorldPort.restoreShapeSnapshotFlagsForReplay(actual, shapeFlags);
            B3WorldPort.restoreSnapshotShapeStorageForReplay(world, i, null, materialAt(data, offset + 80));
            if (!current) {
                B3WorldPort.restoreShapeBoundsForReplay(actual,
                        new b3AABB(vecAt(data, offset + 40), vecAt(data, offset + 52)),
                        new b3AABB(vecAt(data, offset + 64), vecAt(data, offset + 76)));
            } else {
                snapshotShapeBounds[i] = new b3AABB(vecAt(data, offset + 40), vecAt(data, offset + 52));
            }
            actualShapes[i] = actual;
            shapeTypes[i] = type;
            shapes.put(handleKey(((long) (i + 1) << 32) | generation), actual);
        }
        if (current) {
            if (r.i32() != shapeCount) {
                return false;
            }
            for (int i = 0; i < shapeCount; i++) {
                b3AABB fat = new b3AABB(r.vec3(), r.vec3());
                if (!r.ok) {
                    return false;
                }
                if (actualShapes[i] != null) {
                    B3WorldPort.restoreShapeBoundsForReplay(actualShapes[i], snapshotShapeBounds[i], fat);
                } else {
                    B3WorldPort.restoreSnapshotShapeStorageForReplay(world, i, fat, null);
                }
            }
            for (int i = 0; i < bodyCount; i++) {
                SeedBodySim sim = sims.get(i);
                if (sim == null) {
                    continue;
                }
                B3WorldPort.restoreCurrentBodyMassForReplay(actualBodies[i], sim.mass, sim.inverseMass,
                        sim.worldCenter, sim.localCenter, sim.force, sim.torque, sim.inertia,
                        sim.localInverseInertia, sim.worldInverseInertia, sim.minExtent, sim.maxExtent,
                        sim.flags);
            }
        }
        int contactCount = r.i32();
        if (contactCount != snapshotPoolNextIndices[2] || contactCount < 0
                || contactCount > (end - r.cursor) / 220) {
            return false;
        }
        int[] snapshotContactColors = new int[contactCount];
        int[] snapshotContactLocals = new int[contactCount];
        SnapshotContactSeed[] contactSeeds = new SnapshotContactSeed[contactCount];
        byte[][] contactImages = new byte[contactCount][];
        for (int i = 0; i < contactCount; i++) {
            int offset = take(r, 216);
            if (offset < 0) {
                return false;
            }
            contactImages[i] = Arrays.copyOfRange(data, offset, offset + 216);
            int slotId = intAt(data, offset + 56);
            long generation = Integer.toUnsignedLong(intAt(data, offset + 212));
            snapshotContactColors[i] = intAt(data, offset + 4);
            snapshotContactLocals[i] = intAt(data, offset + 8);
            if (slotId == -1) {
                if (r.i32() != 0) {
                    return false;
                }
                B3WorldPort.prepareSnapshotContactForReplay(world, i, generation, -1, -1, 0,
                        Arrays.copyOfRange(data, offset, offset + 216));
                continue;
            }
            if (slotId != i) {
                return false;
            }
            int shapeA = intAt(data, offset + 36);
            int shapeB = intAt(data, offset + 40);
            int child = intAt(data, offset + 44);
            int flags = intAt(data, offset + 68);
            int rawManifoldCount = intAt(data, offset + 80);
            boolean touching = (flags & 1) != 0;
            boolean mesh = (flags & 0x00400000) != 0;
            if (shapeA < 0 || shapeA >= shapeCount || shapeB < 0 || shapeB >= shapeCount
                    || actualShapes[shapeA] == null || actualShapes[shapeB] == null || rawManifoldCount < 0
                    || (revised && rawManifoldCount > B3.B3_MAX_MANIFOLDS)
                    || rawManifoldCount > (r.limit - r.cursor - 4) / 268
                    || touching != ((flags & 0x00010000) != 0)) {
                return false;
            }
            int manifoldCount = r.i32();
            if (manifoldCount != rawManifoldCount) {
                return false;
            }
            b3Manifold[] manifolds = manifoldCount == 0 ? null : new b3Manifold[manifoldCount];
            for (int m = 0; m < manifoldCount; m++) {
                b3Manifold manifold = readSnapshotManifold(data, take(r, 268), true);
                if (manifold == null) {
                    return false;
                }
                manifolds[m] = manifold;
            }
            b3SimplexCache simplexCache = null;
            b3SATCache satCache = null;
            int typeA = shapeTypes[shapeA];
            int typeB = shapeTypes[shapeB];
            if (typeA == b3_compoundShape) {
                b3CompoundData compound = b3Shape_GetCompound(actualShapes[shapeA]);
                if (child < 0 || child >= compound.capsuleCount + compound.hullCount + compound.meshCount
                        + compound.sphereCount) {
                    return false;
                }
                typeA = b3GetCompoundChild(compound, child).type;
            }
            if (!mesh && (typeA == b3_hullShape || typeB == b3_hullShape)) {
                if (typeA == b3_hullShape && typeB == b3_hullShape) {
                    satCache = readSnapshotSatCache(data, offset + 152);
                } else {
                    simplexCache = readSnapshotSimplexCache(data, offset + 152);
                    if (simplexCache == null) {
                        return false;
                    }
                }
            }
            SnapshotContactSeed seed = new SnapshotContactSeed(shapeA, shapeB, manifolds,
                    (flags & 0x00800000) != 0, revised && (flags & 0x04000000) != 0,
                    quatAt(data, offset + 84), quatAt(data, offset + 100),
                    new b3Transform(vecAt(data, offset + 116), quatAt(data, offset + 128)),
                    (flags & 4) != 0, (flags & 0x00100000) != 0, floatAt(data, offset + 144),
                    floatAt(data, offset + 192),
                    floatAt(data, offset + 196), vecAt(data, offset + 200), simplexCache, satCache);
            seed.touching = touching;
            seed.child = child;
            seed.generation = generation;
            if (mesh) {
                seed.meshBounds = new b3AABB(vecAt(data, offset + 168), vecAt(data, offset + 180));
                int count = r.i32();
                if (!r.ok || count < 0 || count > (r.limit - r.cursor) / 20) {
                    return false;
                }
                seed.triangles = new int[count];
                seed.triangleSimplex = new b3SimplexCache[count];
                seed.triangleSat = new b3SATCache[count];
                int previous = -1;
                for (int j = 0; j < count; j++) {
                    int cacheOffset = take(r, 20);
                    if (cacheOffset < 0) {
                        return false;
                    }
                    int triangle = intAt(data, cacheOffset);
                    if (triangle <= previous) {
                        return false;
                    }
                    seed.triangles[j] = triangle;
                    previous = triangle;
                    if (typeB == b3_hullShape) {
                        seed.triangleSat[j] = readSnapshotSatCache(data, cacheOffset + 4);
                    } else {
                        seed.triangleSimplex[j] = readSnapshotSimplexCache(data, cacheOffset + 4);
                        if (seed.triangleSimplex[j] == null) {
                            return false;
                        }
                    }
                }
            }
            contactSeeds[i] = seed;
            B3WorldPort.prepareSnapshotContactForReplay(world, i, generation, shapeA, shapeB, child, null);
        }
        for (int bodyIndex = 0; bodyIndex < bodyCount; ++bodyIndex) {
            SeedBodySim sim = sims.get(bodyIndex);
            if (sim != null && sim.linearVelocity != null) {
                B3WorldPort.restoreBodyVelocityForReplay(actualBodies[bodyIndex], sim.linearVelocity,
                        sim.angularVelocity);
            }
        }
        if (!r.ok) {
            return false;
        }
        int jointCount = r.i32();
        if (jointCount != snapshotPoolNextIndices[3] || jointCount < 0
                || jointCount > (end - r.cursor) / 72) {
            return false;
        }
        SnapshotJointSeed[] jointSeeds = new SnapshotJointSeed[jointCount];
        byte[][] jointImages = new byte[jointCount][];
        for (int jointIndex = 0; jointIndex < jointCount; ++jointIndex) {
            int offset = take(r, 72);
            int generation = offset < 0 ? 0 : u16At(data, offset + 64);
            if (offset < 0) {
                return false;
            }
            jointImages[jointIndex] = Arrays.copyOfRange(data, offset, offset + 72);
            int slotId = intAt(data, offset + 44);
            if (slotId == -1) {
                continue;
            }
            if (slotId != jointIndex) {
                return false;
            }
            int bodyA = intAt(data, offset + 20);
            int bodyB = intAt(data, offset + 32);
            int type = intAt(data, offset + 60);
            if (bodyA < 0 || bodyA >= bodyCount || bodyB < 0 || bodyB >= bodyCount
                    || actualBodies[bodyA] == null || actualBodies[bodyB] == null
                    || type != b3_distanceJoint && type != b3_filterJoint && type != b3_motorJoint
                            && type != b3_parallelJoint && type != b3_weldJoint && type != b3_sphericalJoint
                            && type != b3_revoluteJoint && type != b3_prismaticJoint
                            && type != b3_wheelJoint
                            && !(revised && type >= B3.b3_moverJoint && type <= B3.b3_tireJoint)) {
                return false;
            }
            jointSeeds[jointIndex] = new SnapshotJointSeed(bodyA, bodyB, type, generation,
                    intAt(data, offset + 12), intAt(data, offset + 16), floatAt(data, offset + 56),
                    data[offset + 66] != 0);
        }
        int sensorCount = r.i32();
        if (sensorCount != expectedSensorIndex) {
            return false;
        }
        ArrayList<SnapshotSensorSeed> sensorSeeds = new ArrayList<>(sensorCount);
        for (int sensorIndex = 0; sensorIndex < sensorCount; ++sensorIndex) {
            int shapeId = r.i32();
            if (shapeId < 0 || shapeId >= shapeCount || actualShapes[shapeId] == null
                    || intAt(shapeImages[shapeId], 16) != sensorIndex
                    || !B3WorldPort.isShapeSensor(actualShapes[shapeId])) {
                return false;
            }
            TreeMap<Integer, Integer> hits = readSnapshotVisitors(r, actualShapes);
            TreeMap<Integer, Integer> overlaps1 = readSnapshotVisitors(r, actualShapes);
            TreeMap<Integer, Integer> overlaps2 = readSnapshotVisitors(r, actualShapes);
            if (hits == null || overlaps1 == null || overlaps2 == null) {
                return false;
            }
            SnapshotSensorSeed seed = new SnapshotSensorSeed(actualShapes[shapeId], overlaps1, overlaps2);
            seed.hits = hits;
            sensorSeeds.add(seed);
        }
        if (!r.ok) {
            return false;
        }
        SnapshotBroadPhaseSeed broadPhaseSeed = new SnapshotBroadPhaseSeed();
        SnapshotDistanceJointSimSeed[] jointSimSeeds = readSnapshotDistanceJointSims(data, r.cursor, end,
                jointCount, solverJointSimSeeds, broadPhaseSeed, current, revised);
        if (jointSimSeeds == null || broadPhaseSeed.islands.length != snapshotPoolNextIndices[4]
                || !B3WorldPort.restoreNamesForReplay(world, broadPhaseSeed.nameIds, broadPhaseSeed.names,
                        actualBodies, bodyNameIds, actualShapes, shapeNameIds)) {
            return false;
        }
        for (int jointIndex = 0; jointIndex < jointCount; ++jointIndex) {
            SnapshotJointSeed sparse = jointSeeds[jointIndex];
            SnapshotDistanceJointSimSeed sim = jointSimSeeds[jointIndex];
            B3WorldPort.prepareSnapshotSlotForReplay(world, 3, jointIndex, u16At(jointImages[jointIndex], 64),
                    sparse != null, jointImages[jointIndex]);
            if (sparse == null) {
                if (sim != null) {
                    return false;
                }
                continue;
            }
            if (sim == null || sim.bodyA != sparse.bodyA || sim.bodyB != sparse.bodyB
                    || sim.type != sparse.type) {
                return false;
            }
            b3JointId actual;
            if (sim.extensionOffset > 0) {
                WireReader reader = new WireReader(data, sim.extensionOffset, sim.extensionOffset + 276);
                actual = createSnapshotExtension(world, sparse, sim, actualBodies, reader);
                B3WorldPort.restoreExtensionForReplay(actual, reader, sim.invMassA, sim.invMassB, sim.invIA,
                        sim.invIB, new B3WorldPort.Softness(sim.constraintBiasRate, sim.constraintMassScale,
                                sim.constraintImpulseScale), sim.fixedRotation);
                if (!reader.ok) {
                    return false;
                }
            } else if (sim.type == b3_distanceJoint) {
                b3DistanceJointDef def = b3DefaultDistanceJointDef();
                copySnapshotJointBase(def.base, sparse, sim, actualBodies);
                def.length = sim.length;
                def.enableSpring = sim.enableSpring;
                def.lowerSpringForce = sim.lowerSpringForce;
                def.upperSpringForce = sim.upperSpringForce;
                def.hertz = sim.hertz;
                def.dampingRatio = sim.dampingRatio;
                def.enableLimit = sim.enableLimit;
                def.minLength = sim.minLength;
                def.maxLength = sim.maxLength;
                def.enableMotor = sim.enableMotor;
                def.maxMotorForce = sim.maxMotorForce;
                def.motorSpeed = sim.motorSpeed;
                actual = b3CreateDistanceJoint(world, def);
                B3WorldPort.restoreDistanceJointRuntimeForReplay(actual, sim.indexA, sim.indexB, sim.invMassA,
                        sim.invMassB, sim.invIA, sim.invIB, sim.anchorA, sim.anchorB, sim.deltaCenter,
                        sim.constraintBiasRate, sim.constraintMassScale, sim.constraintImpulseScale,
                        sim.distanceBiasRate, sim.distanceMassScale, sim.distanceImpulseScale, sim.axialMass,
                        sim.impulse, sim.lowerImpulse, sim.upperImpulse, sim.motorImpulse);
            } else if (sim.type == b3_filterJoint) {
                b3FilterJointDef def = b3DefaultFilterJointDef();
                copySnapshotJointBase(def.base, sparse, sim, actualBodies);
                actual = b3CreateFilterJoint(world, def);
                if (current) {
                    B3WorldPort.restoreFilterJointRuntimeForReplay(actual, sim.constraintBiasRate,
                            sim.constraintMassScale, sim.constraintImpulseScale);
                }
            } else if (sim.type == b3_motorJoint) {
                b3MotorJointDef def = b3DefaultMotorJointDef();
                copySnapshotJointBase(def.base, sparse, sim, actualBodies);
                def.linearVelocity = sim.motorLinearVelocity;
                def.angularVelocity = sim.motorAngularVelocity;
                def.maxVelocityForce = sim.maxVelocityForce;
                def.maxVelocityTorque = sim.maxVelocityTorque;
                def.linearHertz = sim.linearHertz;
                def.linearDampingRatio = sim.linearDampingRatio;
                def.maxSpringForce = sim.maxSpringForce;
                def.angularHertz = sim.angularHertz;
                def.angularDampingRatio = sim.angularDampingRatio;
                def.maxSpringTorque = sim.maxSpringTorque;
                actual = b3CreateMotorJoint(world, def);
                B3WorldPort.restoreMotorJointRuntimeForReplay(actual, sim.indexA, sim.indexB, sim.invMassA,
                        sim.invMassB, sim.invIA, sim.invIB, sim.motorFrameA, sim.motorFrameB, sim.deltaCenter,
                        sim.motorAngularMass, sim.constraintBiasRate, sim.constraintMassScale,
                        sim.constraintImpulseScale, sim.motorLinearBiasRate, sim.motorLinearMassScale,
                        sim.motorLinearImpulseScale, sim.motorAngularBiasRate, sim.motorAngularMassScale,
                        sim.motorAngularImpulseScale, sim.fixedRotation, sim.linearVelocityImpulse,
                        sim.angularVelocityImpulse, sim.linearSpringImpulse, sim.angularSpringImpulse);
            } else if (sim.type == b3_parallelJoint) {
                b3ParallelJointDef def = b3DefaultParallelJointDef();
                copySnapshotJointBase(def.base, sparse, sim, actualBodies);
                def.hertz = sim.parallelHertz;
                def.dampingRatio = sim.parallelDampingRatio;
                def.maxTorque = sim.parallelMaxTorque;
                actual = b3CreateParallelJoint(world, def);
                B3WorldPort.restoreParallelJointRuntimeForReplay(actual, sim.indexA, sim.indexB, sim.invMassA,
                        sim.invMassB, sim.invIA, sim.invIB, sim.constraintBiasRate, sim.constraintMassScale,
                        sim.constraintImpulseScale, sim.fixedRotation, sim.parallelPerpImpulse,
                        sim.parallelPerpAxisX, sim.parallelPerpAxisY, sim.parallelQuatA, sim.parallelQuatB,
                        sim.parallelBiasRate, sim.parallelMassScale, sim.parallelImpulseScale);
            } else if (sim.type == b3_weldJoint) {
                b3WeldJointDef def = b3DefaultWeldJointDef();
                copySnapshotJointBase(def.base, sparse, sim, actualBodies);
                def.linearHertz = sim.weldLinearHertz;
                def.angularHertz = sim.weldAngularHertz;
                def.linearDampingRatio = sim.weldLinearDampingRatio;
                def.angularDampingRatio = sim.weldAngularDampingRatio;
                actual = b3CreateWeldJoint(world, def);
                B3WorldPort.restoreWeldJointRuntimeForReplay(actual, sim.indexA, sim.indexB, sim.invMassA,
                        sim.invMassB, sim.invIA, sim.invIB, sim.constraintBiasRate, sim.constraintMassScale,
                        sim.constraintImpulseScale, sim.fixedRotation, sim.weldLinearBiasRate,
                        sim.weldLinearMassScale, sim.weldLinearImpulseScale, sim.weldAngularBiasRate,
                        sim.weldAngularMassScale, sim.weldAngularImpulseScale, sim.weldLinearImpulse,
                        sim.weldAngularImpulse, sim.weldFrameA, sim.weldFrameB, sim.deltaCenter,
                        sim.weldAngularMass);
            } else if (sim.type == b3_sphericalJoint) {
                b3SphericalJointDef def = b3DefaultSphericalJointDef();
                copySnapshotJointBase(def.base, sparse, sim, actualBodies);
                def.enableSpring = sim.sphericalEnableSpring;
                def.hertz = sim.sphericalHertz;
                def.dampingRatio = sim.sphericalDampingRatio;
                def.targetRotation = sim.sphericalTarget;
                def.enableConeLimit = sim.sphericalEnableCone;
                def.coneAngle = sim.sphericalConeAngle;
                def.enableTwistLimit = sim.sphericalEnableTwist;
                def.lowerTwistAngle = sim.sphericalLowerTwistAngle;
                def.upperTwistAngle = sim.sphericalUpperTwistAngle;
                def.enableMotor = sim.sphericalEnableMotor;
                def.maxMotorTorque = sim.sphericalMaxMotorTorque;
                def.motorVelocity = sim.sphericalMotorVelocity;
                actual = b3CreateSphericalJoint(world, def);
                B3WorldPort.restoreSphericalJointRuntimeForReplay(actual, sim.indexA, sim.indexB,
                        sim.invMassA, sim.invMassB, sim.invIA, sim.invIB, sim.constraintBiasRate,
                        sim.constraintMassScale, sim.constraintImpulseScale, sim.fixedRotation,
                        sim.sphericalLinearImpulse, sim.sphericalSpringImpulse, sim.sphericalMotorImpulse,
                        sim.sphericalLowerTwistImpulse, sim.sphericalUpperTwistImpulse,
                        sim.sphericalSwingImpulse, sim.sphericalFrameA, sim.sphericalFrameB, sim.deltaCenter,
                        sim.sphericalSwingAxis, sim.sphericalTwistJacobian, sim.sphericalRotationMass,
                        sim.sphericalSwingMass, sim.sphericalTwistMass, sim.sphericalSpringBiasRate,
                        sim.sphericalSpringMassScale, sim.sphericalSpringImpulseScale);
            } else if (sim.type == b3_revoluteJoint) {
                b3RevoluteJointDef def = b3DefaultRevoluteJointDef();
                copySnapshotJointBase(def.base, sparse, sim, actualBodies);
                def.enableSpring = sim.revoluteEnableSpring;
                def.hertz = sim.revoluteHertz;
                def.dampingRatio = sim.revoluteDampingRatio;
                def.targetAngle = sim.revoluteTargetAngle;
                def.enableLimit = sim.revoluteEnableLimit;
                def.lowerAngle = sim.revoluteLowerAngle;
                def.upperAngle = sim.revoluteUpperAngle;
                def.enableMotor = sim.revoluteEnableMotor;
                def.maxSpringTorque = sim.revoluteMaxSpringTorque;
                def.maxMotorTorque = sim.revoluteMaxMotorTorque;
                def.motorSpeed = sim.revoluteMotorSpeed;
                actual = b3CreateRevoluteJoint(world, def);
                B3WorldPort.restoreRevoluteJointRuntimeForReplay(actual, sim.indexA, sim.indexB, sim.invMassA,
                        sim.invMassB, sim.invIA, sim.invIB, sim.constraintBiasRate, sim.constraintMassScale,
                        sim.constraintImpulseScale, sim.fixedRotation, sim.revoluteLinearImpulse,
                        sim.revolutePerpImpulse, sim.revoluteSpringImpulse, sim.revoluteMotorImpulse,
                        sim.revoluteLowerImpulse, sim.revoluteUpperImpulse, sim.revoluteFrameA,
                        sim.revoluteFrameB, sim.revoluteAxis, sim.revolutePerpAxisX, sim.revolutePerpAxisY,
                        sim.deltaCenter, sim.revoluteDeltaAngle, sim.revoluteAxialMass,
                        sim.revoluteSpringBiasRate, sim.revoluteSpringMassScale,
                        sim.revoluteSpringImpulseScale);
            } else if (sim.type == b3_prismaticJoint) {
                b3PrismaticJointDef def = b3DefaultPrismaticJointDef();
                copySnapshotJointBase(def.base, sparse, sim, actualBodies);
                def.enableSpring = sim.prismaticEnableSpring;
                def.hertz = sim.prismaticHertz;
                def.dampingRatio = sim.prismaticDampingRatio;
                def.targetTranslation = sim.prismaticTargetTranslation;
                def.enableLimit = sim.prismaticEnableLimit;
                def.lowerTranslation = sim.prismaticLowerTranslation;
                def.upperTranslation = sim.prismaticUpperTranslation;
                def.enableMotor = sim.prismaticEnableMotor;
                def.maxMotorForce = sim.prismaticMaxMotorForce;
                def.motorSpeed = sim.prismaticMotorSpeed;
                actual = b3CreatePrismaticJoint(world, def);
                B3WorldPort.restorePrismaticJointRuntimeForReplay(actual, sim.indexA, sim.indexB,
                        sim.invMassA, sim.invMassB, sim.invIA, sim.invIB, sim.constraintBiasRate,
                        sim.constraintMassScale, sim.constraintImpulseScale, sim.fixedRotation,
                        sim.prismaticPerpImpulse, sim.prismaticAngularImpulse, sim.prismaticSpringImpulse,
                        sim.prismaticMotorImpulse, sim.prismaticLowerImpulse, sim.prismaticUpperImpulse,
                        sim.prismaticFrameA, sim.prismaticFrameB, sim.prismaticJointAxis,
                        sim.prismaticPerpAxisY, sim.prismaticPerpAxisZ, sim.deltaCenter,
                        sim.prismaticDeltaAngle, sim.prismaticRotationMass, sim.prismaticSpringBiasRate,
                        sim.prismaticSpringMassScale, sim.prismaticSpringImpulseScale);
            } else {
                b3WheelJointDef def = b3DefaultWheelJointDef();
                copySnapshotJointBase(def.base, sparse, sim, actualBodies);
                def.enableSuspensionSpring = sim.wheelEnableSuspensionSpring;
                def.suspensionHertz = sim.wheelSuspensionHertz;
                def.suspensionDampingRatio = sim.wheelSuspensionDampingRatio;
                def.enableSuspensionLimit = sim.wheelEnableSuspensionLimit;
                def.lowerSuspensionLimit = sim.wheelLowerSuspensionLimit;
                def.upperSuspensionLimit = sim.wheelUpperSuspensionLimit;
                def.enableSpinMotor = sim.wheelEnableSpinMotor;
                def.maxSpinTorque = sim.wheelMaxSpinTorque;
                def.spinSpeed = sim.wheelSpinSpeed;
                def.enableSteering = sim.wheelEnableSteering;
                def.steeringHertz = sim.wheelSteeringHertz;
                def.steeringDampingRatio = sim.wheelSteeringDampingRatio;
                def.targetSteeringAngle = sim.wheelTargetSteeringAngle;
                def.maxSteeringTorque = sim.wheelMaxSteeringTorque;
                def.enableSteeringLimit = sim.wheelEnableSteeringLimit;
                def.lowerSteeringLimit = sim.wheelLowerSteeringLimit;
                def.upperSteeringLimit = sim.wheelUpperSteeringLimit;
                actual = b3CreateWheelJoint(world, def);
                B3WorldPort.restoreWheelJointRuntimeForReplay(actual, sim.indexA, sim.indexB, sim.invMassA,
                        sim.invMassB, sim.invIA, sim.invIB, sim.constraintBiasRate, sim.constraintMassScale,
                        sim.constraintImpulseScale, sim.fixedRotation, sim.wheelLinearImpulse,
                        sim.wheelAngularImpulse, sim.wheelSpinImpulse, sim.wheelSuspensionSpringImpulse,
                        sim.wheelLowerSuspensionImpulse, sim.wheelUpperSuspensionImpulse,
                        sim.wheelSteeringSpringImpulse, sim.wheelLowerSteeringImpulse,
                        sim.wheelUpperSteeringImpulse, sim.wheelFrameA, sim.wheelFrameB, sim.deltaCenter,
                        sim.wheelSpinMass, sim.wheelSuspensionMass, sim.wheelSteeringMass,
                        sim.wheelSuspensionBiasRate, sim.wheelSuspensionMassScale,
                        sim.wheelSuspensionImpulseScale, sim.wheelSteeringBiasRate,
                        sim.wheelSteeringMassScale, sim.wheelSteeringImpulseScale,
                        sim.wheelEnableSteeringMotor);
            }
            if (actual.index1 != jointIndex + 1) {
                return false;
            }
            B3WorldPort.restoreJointGenerationForReplay(actual, sparse.generation);
        }
        for (int bodyIndex = 0; bodyIndex < bodyCount; ++bodyIndex) {
            if (disableAfterJoints[bodyIndex]) {
                b3Body_Disable(actualBodies[bodyIndex]);
            }
        }
        B3WorldPort.restoreWorldStepStateForReplay(world, snapshotStepIndex, snapshotInvH, snapshotInvDt);
        B3WorldPort.restoreBroadPhaseSnapshotForReplay(world, broadPhaseSeed.trees, broadPhaseSeed.moveArray);
        if (current) {
            for (int i = 0; i < shapeCount; i++) {
                if (actualShapes[i] != null) {
                    B3WorldPort.restoreCurrentShapeProxyKeyForReplay(actualShapes[i], snapshotProxyKeys[i]);
                }
            }
        }
        for (int contactIndex = 0; contactIndex < contactCount; ++contactIndex) {
            SnapshotContactSeed seed = contactSeeds[contactIndex];
            if (seed == null) {
                continue;
            }
            B3WorldPort.restoreContactSnapshotForReplay(world, contactIndex, seed.shapeA, seed.shapeB,
                    seed.manifolds, seed.relativeTransformValid, seed.recycleHint, seed.cachedRotationA,
                    seed.cachedRotationB,
                    seed.cachedRelativePose, seed.enableContactEvents, seed.enableHitEvents, seed.friction,
                    seed.restitution, seed.rollingResistance, seed.tangentVelocity, seed.simplexCache,
                    seed.satCache);
            if (seed.meshBounds != null) {
                B3WorldPort.restoreSnapshotContactCacheForReplay(world, contactIndex, seed.meshBounds,
                        seed.triangles, seed.triangleSimplex, seed.triangleSat);
            }
        }
        B3WorldPort.restoreSnapshotLinksForReplay(world, bodyImages, shapeImages, contactImages, jointImages);
        B3WorldPort.restoreSnapshotSolverSetsForReplay(world, setIndices, setBodyIds, setContactIds,
                setJointIds);
        B3WorldPort.restoreSnapshotIslandsForReplay(world, broadPhaseSeed.islands);
        B3WorldPort.restoreSnapshotPairSetForReplay(world, broadPhaseSeed.pairSet);
        B3WorldPort.restoreSnapshotGraphBlocksForReplay(world, broadPhaseSeed.graphBlocks);
        B3WorldPort.restoreSplitIslandIdForReplay(world, snapshotSplitIslandId);
        B3WorldPort.restoreSnapshotIdPoolsForReplay(world, snapshotPoolNextIndices, snapshotPoolFreeIds);
        int[] snapshotJointColors = new int[jointCount];
        int[] snapshotJointLocals = new int[jointCount];
        for (int jointIndex = 0; jointIndex < jointCount; ++jointIndex) {
            snapshotJointColors[jointIndex] = intAt(jointImages[jointIndex], 12);
            snapshotJointLocals[jointIndex] = intAt(jointImages[jointIndex], 16);
        }
        B3WorldPort.restoreConstraintGraphForReplay(world, snapshotJointColors, snapshotJointLocals,
                snapshotContactColors, snapshotContactLocals);
        for (int sensorIndex = 0; sensorIndex < sensorSeeds.size(); sensorIndex++) {
            SnapshotSensorSeed seed = sensorSeeds.get(sensorIndex);
            B3WorldPort.restoreSensorSnapshotHistoryForReplay(seed.shapeId, sensorIndex, seed.previous,
                    seed.current);
            B3WorldPort.restoreSnapshotSensorHitsForReplay(seed.shapeId, seed.hits);
        }
        B3WorldPort.restoreEndEventArrayIndexForReplay(world, snapshotEndEventArrayIndex);
        B3WorldPort.restoreMaxCapacityForReplay(world, intAt(data, start + capacityOffset),
                intAt(data, start + capacityOffset + 4), intAt(data, start + capacityOffset + 8),
                intAt(data, start + capacityOffset + 12), intAt(data, start + capacityOffset + 16));
        return r.ok;
    }

    private static b3JointId createSnapshotExtension(b3WorldId world, SnapshotJointSeed sparse,
            SnapshotDistanceJointSimSeed sim, b3BodyId[] bodies, WireReader r) {
        if (sim.type == B3.b3_moverJoint) {
            b3MoverJointDef def = B3.b3DefaultMoverJointDef();
            copySnapshotJointBase(def.base, sparse, sim, bodies);
            def.linearVelocity = r.vec3();
            def.maxForce = r.f32();
            return B3.b3CreateMoverJoint(world, def);
        }
        if (sim.type == B3.b3_pogoJoint) {
            b3PogoJointDef def = B3.b3DefaultPogoJointDef();
            copySnapshotJointBase(def.base, sparse, sim, bodies);
            def.normal = r.vec3();
            def.restLength = r.f32();
            def.hertz = r.f32();
            def.dampingRatio = r.f32();
            def.maxTensionForce = r.f32();
            def.maxCompressionForce = r.f32();
            def.impulse = r.f32();
            return B3.b3CreatePogoJoint(world, def);
        }
        if (sim.type == B3.b3_motionLockJoint) {
            b3MotionLockJointDef def = B3.b3DefaultMotionLockJointDef();
            copySnapshotJointBase(def.base, sparse, sim, bodies);
            return B3.b3CreateMotionLockJoint(world, def);
        }
        b3TireJointDef def = B3.b3DefaultTireJointDef();
        copySnapshotJointBase(def.base, sparse, sim, bodies);
        b3Vec3 localNormal = r.vec3();
        def.normal = B3.b3RotateVector(B3.b3Body_GetRotation(def.base.bodyIdA), localNormal);
        def.radius = r.f32();
        def.halfWidth = r.f32();
        def.maxSuspensionLength = r.f32();
        def.restLength = r.f32();
        def.suspensionHertz = r.f32();
        def.suspensionDampingRatio = r.f32();
        def.bumpDampingRatio = r.f32();
        def.maxSuspensionForce = r.f32();
        def.bumpStopHertz = r.f32();
        def.bumpStopDampingRatio = r.f32();
        def.lateralFriction = r.f32();
        def.rollingFriction = r.f32();
        def.rollingResistance = r.f32();
        def.brakeForce = r.f32();
        def.tireForceHeight = r.f32();
        def.suspensionImpulse = r.f32();
        def.stopImpulse = r.f32();
        def.lateralImpulse = r.f32();
        def.rollingImpulse = r.f32();
        b3JointId id = B3.b3CreateTireJoint(world, def);
        B3WorldPort.restoreTireNormal(id, localNormal);
        return id;
    }

    private static void copySnapshotJointBase(b3JointDef base, SnapshotJointSeed sparse,
            SnapshotDistanceJointSimSeed sim, b3BodyId[] actualBodies) {
        base.bodyIdA = actualBodies[sparse.bodyA];
        base.bodyIdB = actualBodies[sparse.bodyB];
        base.localFrameA = sim.localFrameA;
        base.localFrameB = sim.localFrameB;
        base.forceThreshold = sim.forceThreshold;
        base.torqueThreshold = sim.torqueThreshold;
        base.constraintHertz = sim.constraintHertz;
        base.constraintDampingRatio = sim.constraintDampingRatio;
        base.drawScale = sparse.drawScale;
        base.collideConnected = sparse.collideConnected;
    }

    private static b3Manifold readSnapshotManifold(byte[] data, int offset, boolean current) {
        if (offset < 0 || offset + 268 > data.length) {
            return null;
        }
        b3Manifold manifold = new b3Manifold();
        for (int i = 0; i < B3_MAX_MANIFOLD_POINTS; ++i) {
            int pointOffset = offset + 56 * i;
            b3ManifoldPoint point = manifold.points[i];
            point.anchorA = vecAt(data, pointOffset);
            point.anchorB = vecAt(data, pointOffset + 12);
            point.separation = floatAt(data, pointOffset + 24);
            point.baseSeparation = floatAt(data, pointOffset + (current ? 40 : 28));
            point.normalImpulse = floatAt(data, pointOffset + (current ? 28 : 32));
            point.totalNormalImpulse = floatAt(data, pointOffset + (current ? 32 : 36));
            point.normalVelocity = floatAt(data, pointOffset + (current ? 36 : 40));
            point.featureId = intAt(data, pointOffset + 44);
            point.triangleIndex = intAt(data, pointOffset + 48);
            point.persisted = data[pointOffset + 52] != 0;
            point.triangleFeature = Byte.toUnsignedInt(data[pointOffset + 53]);
            point.meshFlags = Byte.toUnsignedInt(data[pointOffset + 54]);
        }
        manifold.normal = vecAt(data, offset + 224);
        manifold.twistImpulse = floatAt(data, offset + 236);
        manifold.frictionImpulse = vecAt(data, offset + 240);
        manifold.rollingImpulse = vecAt(data, offset + 252);
        manifold.pointCount = intAt(data, offset + 264);
        return manifold.pointCount > 0 && manifold.pointCount <= B3_MAX_MANIFOLD_POINTS ? manifold : null;
    }

    private static b3SimplexCache readSnapshotSimplexCache(byte[] data, int offset) {
        b3SimplexCache cache = new b3SimplexCache();
        cache.metric = floatAt(data, offset);
        cache.count = u16At(data, offset + 4);
        if (cache.count > 4) {
            return null;
        }
        for (int i = 0; i < 4; ++i) {
            cache.indexA[i] = data[offset + 6 + i] & 0xff;
            cache.indexB[i] = data[offset + 10 + i] & 0xff;
        }
        return cache;
    }

    private static b3SATCache readSnapshotSatCache(byte[] data, int offset) {
        b3SATCache cache = new b3SATCache();
        cache.separation = floatAt(data, offset);
        cache.type = data[offset + 4] & 0xff;
        cache.indexA = data[offset + 5] & 0xff;
        cache.indexB = data[offset + 6] & 0xff;
        cache.hit = data[offset + 7] & 0xff;
        return cache;
    }

    private static boolean isSnapshotConvexType(int type) {
        return type == b3_sphereShape || type == b3_capsuleShape || type == b3_hullShape;
    }

    private static TreeMap<Integer, Integer> readSnapshotVisitors(WireReader r, b3ShapeId[] actualShapes) {
        int count = r.i32();
        if (count < 0 || count > actualShapes.length) {
            return null;
        }
        TreeMap<Integer, Integer> visitors = new TreeMap<>();
        for (int i = 0; i < count; ++i) {
            int visitorId = r.i32();
            int generation = r.u16();
            r.u16();
            if (visitorId < 0 || visitorId >= actualShapes.length
                    || visitors.put(visitorId, generation) != null) {
                return null;
            }
        }
        return r.ok ? visitors : null;
    }

    private static SnapshotDistanceJointSimSeed[] readSnapshotDistanceJointSims(byte[] data, int start,
            int end, int expectedCount, HashMap<Integer, SnapshotDistanceJointSimSeed> solverSeeds,
            SnapshotBroadPhaseSeed broadPhaseSeed, boolean current, boolean revised) {
        WireReader r = new WireReader(data, start, end);
        int islandCount = r.i32();
        if (islandCount < 0 || islandCount > (end - r.cursor) / 28) {
            return null;
        }
        broadPhaseSeed.islands = new B3WorldPort.SnapshotIslandReplaySeed[islandCount];
        for (int i = 0; i < islandCount; ++i) {
            int setIndex = r.i32();
            int localIndex = r.i32();
            int islandId = r.i32();
            int constraintRemoveCount = r.i32();
            int bodyCount = r.i32();
            if (bodyCount < 0 || bodyCount > (end - r.cursor) / 4) {
                return null;
            }
            int[] bodyIds = new int[bodyCount];
            for (int j = 0; j < bodyCount; ++j) {
                bodyIds[j] = r.i32();
            }
            int contactCount = r.i32();
            if (contactCount < 0 || contactCount > (end - r.cursor) / 12) {
                return null;
            }
            int[] contactIds = new int[contactCount];
            for (int j = 0; j < contactCount; ++j) {
                contactIds[j] = r.i32();
                r.i32();
                r.i32();
            }
            int jointCount = r.i32();
            if (jointCount < 0 || jointCount > (end - r.cursor) / 12) {
                return null;
            }
            int[] jointIds = new int[jointCount];
            for (int j = 0; j < jointCount; ++j) {
                jointIds[j] = r.i32();
                r.i32();
                r.i32();
            }
            if (!r.ok) {
                return null;
            }
            broadPhaseSeed.islands[i] = new B3WorldPort.SnapshotIslandReplaySeed(setIndex, localIndex,
                    islandId, constraintRemoveCount, bodyIds, contactIds, jointIds);
        }
        for (int treeIndex = 0; treeIndex < 3; ++treeIndex) {
            if (current) {
                b3DynamicTree tree = readCurrentSnapshotTree(r);
                if (tree == null) {
                    return null;
                }
                broadPhaseSeed.trees[treeIndex] = tree;
                continue;
            }
            b3DynamicTree tree = new b3DynamicTree();
            tree.version = r.u64();
            tree.root = r.i32();
            tree.nodeCount = r.i32();
            tree.nodeCapacity = r.i32();
            tree.freeList = r.i32();
            tree.proxyCount = r.i32();
            if (tree.nodeCapacity < 0 || tree.nodeCount < 0 || tree.nodeCount > tree.nodeCapacity
                    || tree.proxyCount < 0 || tree.proxyCount > tree.nodeCount) {
                return null;
            }
            tree.nodes = new b3TreeNode[tree.nodeCapacity];
            for (int nodeIndex = 0; nodeIndex < tree.nodeCapacity; ++nodeIndex) {
                b3TreeNode node = new b3TreeNode();
                node.aabb = new b3AABB(r.vec3(), r.vec3());
                node.categoryBits = r.u64();
                long union = r.u64();
                int link = r.i32();
                node.height = r.u16();
                node.flags = r.u16();
                if (node.isAllocated()) {
                    node.parent = link;
                    if (node.isLeaf()) {
                        node.userData = union;
                    } else {
                        node.setChildren((int) union, (int) (union >>> 32));
                    }
                } else {
                    node.unionData = union;
                    node.next = link;
                }
                tree.nodes[nodeIndex] = node;
            }
            broadPhaseSeed.trees[treeIndex] = tree;
        }
        if (!current) {
            for (int bitSet = 0; bitSet < 3; ++bitSet) {
                if (!skipSnapshotBitSet(r)) {
                    return null;
                }
            }
            int moveCount = r.i32();
            if (moveCount < 0 || moveCount > 100000) {
                return null;
            }
            broadPhaseSeed.moveArray = new int[moveCount];
            for (int i = 0; i < moveCount; ++i) {
                broadPhaseSeed.moveArray[i] = r.i32();
            }
        }
        int hashCapacity = r.u32();
        int hashCount = r.u32();
        if (hashCapacity < 0 || hashCount < 0 || hashCount > hashCapacity
                || hashCapacity != 0 && (hashCapacity & (hashCapacity - 1)) != 0) {
            return null;
        }
        b3HashSet pairs = new b3HashSet();
        pairs.capacity = hashCapacity;
        pairs.count = hashCount;
        if (hashCapacity > (end - r.cursor) / 16) {
            return null;
        }
        pairs.items = new b3SetItem[hashCapacity];
        for (int i = 0; i < hashCapacity; i++) {
            pairs.items[i] = new b3SetItem();
            pairs.items[i].key = r.u64();
            pairs.items[i].hash = r.u32();
            r.u32();
        }
        broadPhaseSeed.pairSet = pairs;
        SnapshotDistanceJointSimSeed[] result = new SnapshotDistanceJointSimSeed[expectedCount];
        int found = 0;
        for (java.util.Map.Entry<Integer, SnapshotDistanceJointSimSeed> entry : solverSeeds.entrySet()) {
            int jointId = entry.getKey();
            if (jointId < 0 || jointId >= expectedCount || result[jointId] != null) {
                return null;
            }
            result[jointId] = entry.getValue();
            ++found;
        }
        for (int color = 0; color < 24; ++color) {
            if (color < 23) {
                int blocks = r.u32();
                if (blocks < 0 || !skip(r, 8L * blocks)) {
                    return null;
                }
                broadPhaseSeed.graphBlocks[color] = blocks;
            }
            int jointCount = r.i32();
            if (jointCount < 0 || jointCount > expectedCount) {
                return null;
            }
            for (int i = 0; i < jointCount; ++i) {
                int offset = take(r, revised ? 460 : 444);
                SnapshotDistanceJointSimSeed seed = readSnapshotJointSim(data, offset, revised);
                if (seed == null || seed.jointId < 0 || seed.jointId >= expectedCount
                        || result[seed.jointId] != null) {
                    return null;
                }
                result[seed.jointId] = seed;
                ++found;
            }
            if (!skipSnapshotPodArray(r, 4) || !skipSnapshotPodArray(r, 12)) {
                return null;
            }
        }
        int nameCount = r.i32();
        if (nameCount < 0 || nameCount > (end - r.cursor) / 8) {
            return null;
        }
        broadPhaseSeed.nameIds = new int[nameCount];
        broadPhaseSeed.names = new String[nameCount];
        for (int i = 0; i < nameCount; ++i) {
            broadPhaseSeed.nameIds[i] = r.u32();
            int length = r.i32();
            int nameOffset = take(r, length);
            if (length < 0 || nameOffset < 0) {
                return null;
            }
            broadPhaseSeed.names[i] = new String(data, nameOffset, length, StandardCharsets.UTF_8);
        }
        return r.ok && r.cursor == end && found <= expectedCount ? result : null;
    }

    private static SnapshotDistanceJointSimSeed readSnapshotJointSim(byte[] data, int offset,
            boolean revised) {
        if (offset < 0 || offset > data.length - (revised ? 460 : 444)) {
            return null;
        }
        int type = intAt(data, offset + 12);
        if (revised && type >= B3.b3_moverJoint && type <= B3.b3_tireJoint) {
            SnapshotDistanceJointSimSeed seed = readSnapshotJointCommon(data, offset, type);
            seed.extensionOffset = offset + 184;
            return seed;
        }
        if (type == b3_wheelJoint) {
            return readSnapshotWheelJointSim(data, offset);
        }
        if (type != b3_prismaticJoint) {
            return readSnapshotDistanceJointSim(data, offset, revised);
        }
        SnapshotDistanceJointSimSeed seed = readSnapshotJointCommon(data, offset, type);
        seed.prismaticPerpImpulse = new b3Vec2(floatAt(data, offset + 184), floatAt(data, offset + 188));
        seed.prismaticAngularImpulse = vecAt(data, offset + 192);
        seed.prismaticSpringImpulse = floatAt(data, offset + 204);
        seed.prismaticMotorImpulse = floatAt(data, offset + 208);
        seed.prismaticLowerImpulse = floatAt(data, offset + 212);
        seed.prismaticUpperImpulse = floatAt(data, offset + 216);
        seed.prismaticHertz = floatAt(data, offset + 220);
        seed.prismaticDampingRatio = floatAt(data, offset + 224);
        seed.prismaticMaxMotorForce = floatAt(data, offset + 228);
        seed.prismaticMotorSpeed = floatAt(data, offset + 232);
        seed.prismaticTargetTranslation = floatAt(data, offset + 236);
        seed.prismaticLowerTranslation = floatAt(data, offset + 240);
        seed.prismaticUpperTranslation = floatAt(data, offset + 244);
        seed.indexA = intAt(data, offset + 248);
        seed.indexB = intAt(data, offset + 252);
        seed.prismaticFrameA = new b3Transform(vecAt(data, offset + 256), quatAt(data, offset + 268));
        seed.prismaticFrameB = new b3Transform(vecAt(data, offset + 284), quatAt(data, offset + 296));
        seed.prismaticJointAxis = vecAt(data, offset + 312);
        seed.prismaticPerpAxisY = vecAt(data, offset + 324);
        seed.prismaticPerpAxisZ = vecAt(data, offset + 336);
        seed.deltaCenter = vecAt(data, offset + 348);
        seed.prismaticDeltaAngle = floatAt(data, offset + 360);
        seed.prismaticRotationMass = matrixAt(data, offset + 364);
        seed.prismaticSpringBiasRate = floatAt(data, offset + 400);
        seed.prismaticSpringMassScale = floatAt(data, offset + 404);
        seed.prismaticSpringImpulseScale = floatAt(data, offset + 408);
        seed.prismaticEnableSpring = data[offset + 412] != 0;
        seed.prismaticEnableLimit = data[offset + 413] != 0;
        seed.prismaticEnableMotor = data[offset + 414] != 0;
        return seed;
    }

    private static SnapshotDistanceJointSimSeed readSnapshotWheelJointSim(byte[] data, int offset) {
        SnapshotDistanceJointSimSeed seed = readSnapshotJointCommon(data, offset, b3_wheelJoint);
        seed.wheelLinearImpulse = new b3Vec2(floatAt(data, offset + 184), floatAt(data, offset + 188));
        seed.wheelAngularImpulse = new b3Vec2(floatAt(data, offset + 192), floatAt(data, offset + 196));
        seed.wheelSpinImpulse = floatAt(data, offset + 200);
        seed.wheelMaxSpinTorque = floatAt(data, offset + 204);
        seed.wheelSpinSpeed = floatAt(data, offset + 208);
        seed.wheelSuspensionSpringImpulse = floatAt(data, offset + 212);
        seed.wheelLowerSuspensionImpulse = floatAt(data, offset + 216);
        seed.wheelUpperSuspensionImpulse = floatAt(data, offset + 220);
        seed.wheelLowerSuspensionLimit = floatAt(data, offset + 224);
        seed.wheelUpperSuspensionLimit = floatAt(data, offset + 228);
        seed.wheelSuspensionHertz = floatAt(data, offset + 232);
        seed.wheelSuspensionDampingRatio = floatAt(data, offset + 236);
        seed.wheelSteeringSpringImpulse = floatAt(data, offset + 240);
        seed.wheelLowerSteeringImpulse = floatAt(data, offset + 244);
        seed.wheelUpperSteeringImpulse = floatAt(data, offset + 248);
        seed.wheelLowerSteeringLimit = floatAt(data, offset + 252);
        seed.wheelUpperSteeringLimit = floatAt(data, offset + 256);
        seed.wheelTargetSteeringAngle = floatAt(data, offset + 260);
        seed.wheelMaxSteeringTorque = floatAt(data, offset + 264);
        seed.wheelSteeringHertz = floatAt(data, offset + 268);
        seed.wheelSteeringDampingRatio = floatAt(data, offset + 272);
        seed.indexA = intAt(data, offset + 276);
        seed.indexB = intAt(data, offset + 280);
        seed.wheelFrameA = new b3Transform(vecAt(data, offset + 284), quatAt(data, offset + 296));
        seed.wheelFrameB = new b3Transform(vecAt(data, offset + 312), quatAt(data, offset + 324));
        seed.deltaCenter = vecAt(data, offset + 340);
        seed.wheelSpinMass = floatAt(data, offset + 352);
        seed.wheelSuspensionMass = floatAt(data, offset + 356);
        seed.wheelSteeringMass = floatAt(data, offset + 360);
        seed.wheelSuspensionBiasRate = floatAt(data, offset + 364);
        seed.wheelSuspensionMassScale = floatAt(data, offset + 368);
        seed.wheelSuspensionImpulseScale = floatAt(data, offset + 372);
        seed.wheelSteeringBiasRate = floatAt(data, offset + 376);
        seed.wheelSteeringMassScale = floatAt(data, offset + 380);
        seed.wheelSteeringImpulseScale = floatAt(data, offset + 384);
        seed.wheelEnableSpinMotor = data[offset + 388] != 0;
        seed.wheelEnableSuspensionSpring = data[offset + 389] != 0;
        seed.wheelEnableSuspensionLimit = data[offset + 390] != 0;
        seed.wheelEnableSteering = data[offset + 391] != 0;
        seed.wheelEnableSteeringLimit = data[offset + 392] != 0;
        seed.wheelEnableSteeringMotor = data[offset + 393] != 0;
        return seed;
    }

    private static SnapshotDistanceJointSimSeed readSnapshotJointCommon(byte[] data, int offset, int type) {
        SnapshotDistanceJointSimSeed seed = new SnapshotDistanceJointSimSeed();
        seed.jointId = intAt(data, offset);
        seed.bodyA = intAt(data, offset + 4);
        seed.bodyB = intAt(data, offset + 8);
        seed.type = type;
        seed.localFrameA = new b3Transform(vecAt(data, offset + 16), quatAt(data, offset + 28));
        seed.localFrameB = new b3Transform(vecAt(data, offset + 44), quatAt(data, offset + 56));
        seed.invMassA = floatAt(data, offset + 72);
        seed.invMassB = floatAt(data, offset + 76);
        seed.invIA = matrixAt(data, offset + 80);
        seed.invIB = matrixAt(data, offset + 116);
        seed.constraintHertz = floatAt(data, offset + 152);
        seed.constraintDampingRatio = floatAt(data, offset + 156);
        seed.constraintBiasRate = floatAt(data, offset + 160);
        seed.constraintMassScale = floatAt(data, offset + 164);
        seed.constraintImpulseScale = floatAt(data, offset + 168);
        seed.forceThreshold = floatAt(data, offset + 172);
        seed.torqueThreshold = floatAt(data, offset + 176);
        seed.fixedRotation = data[offset + 180] != 0;
        return seed;
    }

    private static SnapshotDistanceJointSimSeed readSnapshotDistanceJointSim(byte[] data, int offset,
            boolean revised) {
        if (offset < 0 || offset + 444 > data.length) {
            return null;
        }
        int type = intAt(data, offset + 12);
        if (type != b3_distanceJoint && type != b3_filterJoint && type != b3_motorJoint
                && type != b3_parallelJoint && type != b3_weldJoint && type != b3_sphericalJoint
                && type != b3_revoluteJoint) {
            return null;
        }
        SnapshotDistanceJointSimSeed seed = new SnapshotDistanceJointSimSeed();
        seed.jointId = intAt(data, offset);
        seed.bodyA = intAt(data, offset + 4);
        seed.bodyB = intAt(data, offset + 8);
        seed.type = type;
        seed.localFrameA = new b3Transform(vecAt(data, offset + 16), quatAt(data, offset + 28));
        seed.localFrameB = new b3Transform(vecAt(data, offset + 44), quatAt(data, offset + 56));
        seed.invMassA = floatAt(data, offset + 72);
        seed.invMassB = floatAt(data, offset + 76);
        seed.invIA = matrixAt(data, offset + 80);
        seed.invIB = matrixAt(data, offset + 116);
        seed.constraintHertz = floatAt(data, offset + 152);
        seed.constraintDampingRatio = floatAt(data, offset + 156);
        seed.constraintBiasRate = floatAt(data, offset + 160);
        seed.constraintMassScale = floatAt(data, offset + 164);
        seed.constraintImpulseScale = floatAt(data, offset + 168);
        seed.forceThreshold = floatAt(data, offset + 172);
        seed.torqueThreshold = floatAt(data, offset + 176);
        seed.fixedRotation = data[offset + 180] != 0;
        if (type == b3_distanceJoint) {
            seed.length = floatAt(data, offset + 184);
            seed.hertz = floatAt(data, offset + 188);
            seed.dampingRatio = floatAt(data, offset + 192);
            seed.lowerSpringForce = floatAt(data, offset + 196);
            seed.upperSpringForce = floatAt(data, offset + 200);
            seed.minLength = floatAt(data, offset + 204);
            seed.maxLength = floatAt(data, offset + 208);
            seed.maxMotorForce = floatAt(data, offset + 212);
            seed.motorSpeed = floatAt(data, offset + 216);
            seed.impulse = floatAt(data, offset + 220);
            seed.lowerImpulse = floatAt(data, offset + 224);
            seed.upperImpulse = floatAt(data, offset + 228);
            seed.motorImpulse = floatAt(data, offset + 232);
            seed.indexA = intAt(data, offset + 236);
            seed.indexB = intAt(data, offset + 240);
            seed.anchorA = vecAt(data, offset + 244);
            seed.anchorB = vecAt(data, offset + 256);
            seed.deltaCenter = vecAt(data, offset + 268);
            seed.distanceBiasRate = floatAt(data, offset + 280);
            seed.distanceMassScale = floatAt(data, offset + 284);
            seed.distanceImpulseScale = floatAt(data, offset + 288);
            seed.axialMass = floatAt(data, offset + 292);
            seed.enableSpring = data[offset + 296] != 0;
            seed.enableLimit = data[offset + 297] != 0;
            seed.enableMotor = data[offset + 298] != 0;
        } else if (type == b3_motorJoint) {
            seed.motorLinearVelocity = vecAt(data, offset + 184);
            seed.motorAngularVelocity = vecAt(data, offset + 196);
            seed.maxVelocityForce = floatAt(data, offset + 208);
            seed.maxVelocityTorque = floatAt(data, offset + 212);
            seed.linearHertz = floatAt(data, offset + 216);
            seed.linearDampingRatio = floatAt(data, offset + 220);
            seed.maxSpringForce = floatAt(data, offset + 224);
            seed.angularHertz = floatAt(data, offset + 228);
            seed.angularDampingRatio = floatAt(data, offset + 232);
            seed.maxSpringTorque = floatAt(data, offset + 236);
            seed.linearVelocityImpulse = vecAt(data, offset + 240);
            seed.angularVelocityImpulse = vecAt(data, offset + 252);
            seed.linearSpringImpulse = vecAt(data, offset + 264);
            seed.angularSpringImpulse = vecAt(data, offset + 276);
            seed.motorLinearBiasRate = floatAt(data, offset + 288);
            seed.motorLinearMassScale = floatAt(data, offset + 292);
            seed.motorLinearImpulseScale = floatAt(data, offset + 296);
            seed.motorAngularBiasRate = floatAt(data, offset + 300);
            seed.motorAngularMassScale = floatAt(data, offset + 304);
            seed.motorAngularImpulseScale = floatAt(data, offset + 308);
            seed.indexA = intAt(data, offset + 312);
            seed.indexB = intAt(data, offset + 316);
            seed.motorFrameA = new b3Transform(vecAt(data, offset + 320), quatAt(data, offset + 332));
            seed.motorFrameB = new b3Transform(vecAt(data, offset + 348), quatAt(data, offset + 360));
            seed.deltaCenter = vecAt(data, offset + 376);
            seed.motorAngularMass = matrixAt(data, offset + 388);
        } else if (type == b3_parallelJoint) {
            seed.parallelHertz = floatAt(data, offset + 184);
            seed.parallelDampingRatio = floatAt(data, offset + 188);
            seed.parallelMaxTorque = floatAt(data, offset + 192);
            seed.parallelPerpImpulse = new b3Vec2(floatAt(data, offset + 196), floatAt(data, offset + 200));
            seed.parallelPerpAxisX = vecAt(data, offset + 204);
            seed.parallelPerpAxisY = vecAt(data, offset + 216);
            seed.parallelQuatA = quatAt(data, offset + 228);
            seed.parallelQuatB = quatAt(data, offset + 244);
            seed.indexA = intAt(data, offset + 260);
            seed.indexB = intAt(data, offset + 264);
            seed.parallelBiasRate = floatAt(data, offset + 268);
            seed.parallelMassScale = floatAt(data, offset + 272);
            seed.parallelImpulseScale = floatAt(data, offset + 276);
        } else if (type == b3_weldJoint) {
            seed.weldLinearHertz = floatAt(data, offset + 184);
            seed.weldLinearDampingRatio = floatAt(data, offset + 188);
            seed.weldAngularHertz = floatAt(data, offset + 192);
            seed.weldAngularDampingRatio = floatAt(data, offset + 196);
            seed.weldLinearBiasRate = floatAt(data, offset + 200);
            seed.weldLinearMassScale = floatAt(data, offset + 204);
            seed.weldLinearImpulseScale = floatAt(data, offset + 208);
            seed.weldAngularBiasRate = floatAt(data, offset + 212);
            seed.weldAngularMassScale = floatAt(data, offset + 216);
            seed.weldAngularImpulseScale = floatAt(data, offset + 220);
            seed.weldLinearImpulse = vecAt(data, offset + 224);
            seed.weldAngularImpulse = vecAt(data, offset + 236);
            seed.indexA = intAt(data, offset + 248);
            seed.indexB = intAt(data, offset + 252);
            seed.weldFrameA = new b3Transform(vecAt(data, offset + 256), quatAt(data, offset + 268));
            seed.weldFrameB = new b3Transform(vecAt(data, offset + 284), quatAt(data, offset + 296));
            seed.deltaCenter = vecAt(data, offset + 312);
            seed.weldAngularMass = matrixAt(data, offset + 324);
        } else if (type == b3_sphericalJoint) {
            seed.sphericalLinearImpulse = vecAt(data, offset + 184);
            seed.sphericalSpringImpulse = vecAt(data, offset + 196);
            seed.sphericalMotorImpulse = vecAt(data, offset + 208);
            seed.sphericalLowerTwistImpulse = floatAt(data, offset + 220);
            seed.sphericalUpperTwistImpulse = floatAt(data, offset + 224);
            seed.sphericalSwingImpulse = floatAt(data, offset + 228);
            seed.sphericalHertz = floatAt(data, offset + 232);
            seed.sphericalDampingRatio = floatAt(data, offset + 236);
            seed.sphericalMaxMotorTorque = floatAt(data, offset + 240);
            seed.sphericalMotorVelocity = vecAt(data, offset + 244);
            seed.sphericalLowerTwistAngle = floatAt(data, offset + 256);
            seed.sphericalUpperTwistAngle = floatAt(data, offset + 260);
            seed.sphericalConeAngle = floatAt(data, offset + 264);
            seed.sphericalTarget = quatAt(data, offset + 268);
            seed.indexA = intAt(data, offset + 284);
            seed.indexB = intAt(data, offset + 288);
            seed.sphericalFrameA = new b3Transform(vecAt(data, offset + 292), quatAt(data, offset + 304));
            seed.sphericalFrameB = new b3Transform(vecAt(data, offset + 320), quatAt(data, offset + 332));
            seed.deltaCenter = vecAt(data, offset + 348);
            seed.sphericalSwingAxis = vecAt(data, offset + 360);
            seed.sphericalTwistJacobian = vecAt(data, offset + 372);
            seed.sphericalRotationMass = matrixAt(data, offset + 384);
            seed.sphericalSwingMass = floatAt(data, offset + 420);
            seed.sphericalTwistMass = floatAt(data, offset + 424);
            seed.sphericalSpringBiasRate = floatAt(data, offset + 428);
            seed.sphericalSpringMassScale = floatAt(data, offset + 432);
            seed.sphericalSpringImpulseScale = floatAt(data, offset + 436);
            seed.sphericalEnableSpring = data[offset + 440] != 0;
            seed.sphericalEnableMotor = data[offset + 441] != 0;
            seed.sphericalEnableCone = data[offset + 442] != 0;
            seed.sphericalEnableTwist = data[offset + 443] != 0;
        } else {
            seed.revoluteLinearImpulse = vecAt(data, offset + 184);
            seed.revolutePerpImpulse = new b3Vec2(floatAt(data, offset + 196), floatAt(data, offset + 200));
            seed.revoluteSpringImpulse = floatAt(data, offset + 204);
            seed.revoluteMotorImpulse = floatAt(data, offset + 208);
            seed.revoluteLowerImpulse = floatAt(data, offset + 212);
            seed.revoluteUpperImpulse = floatAt(data, offset + 216);
            seed.revoluteHertz = floatAt(data, offset + 220);
            seed.revoluteDampingRatio = floatAt(data, offset + 224);
            if (revised) {
                seed.revoluteMaxSpringTorque = floatAt(data, offset + 228);
                offset += 4;
            }
            seed.revoluteMaxMotorTorque = floatAt(data, offset + 228);
            seed.revoluteMotorSpeed = floatAt(data, offset + 232);
            seed.revoluteTargetAngle = floatAt(data, offset + 236);
            seed.revoluteLowerAngle = floatAt(data, offset + 240);
            seed.revoluteUpperAngle = floatAt(data, offset + 244);
            seed.indexA = intAt(data, offset + 248);
            seed.indexB = intAt(data, offset + 252);
            seed.revoluteFrameA = new b3Transform(vecAt(data, offset + 256), quatAt(data, offset + 268));
            seed.revoluteFrameB = new b3Transform(vecAt(data, offset + 284), quatAt(data, offset + 296));
            seed.revoluteAxis = vecAt(data, offset + 312);
            seed.revolutePerpAxisX = vecAt(data, offset + 324);
            seed.revolutePerpAxisY = vecAt(data, offset + 336);
            seed.deltaCenter = vecAt(data, offset + 348);
            seed.revoluteDeltaAngle = floatAt(data, offset + 360);
            seed.revoluteAxialMass = floatAt(data, offset + 364);
            seed.revoluteSpringBiasRate = floatAt(data, offset + 368);
            seed.revoluteSpringMassScale = floatAt(data, offset + 372);
            seed.revoluteSpringImpulseScale = floatAt(data, offset + 376);
            seed.revoluteEnableSpring = data[offset + 380] != 0;
            seed.revoluteEnableMotor = data[offset + 381] != 0;
            seed.revoluteEnableLimit = data[offset + 382] != 0;
        }
        return seed;
    }

    static final class ReplaySession {
        final byte[] data;
        final int headerEnd;
        final int registryEnd;
        final float lengthScale;
        final float previousLengthScale;
        final ArrayList<RegistrySeed> registry;
        final HashMap<Long, b3BodyId> bodies;
        final HashMap<Long, b3ShapeId> shapes;
        final WireReader reader;
        b3WorldId worldId;
        boolean destroyed;
        boolean diverged;
        int lastOpcode = -1;

        ReplaySession(byte[] data, int headerEnd, int registryEnd, float lengthScale,
                float previousLengthScale, ArrayList<RegistrySeed> registry,
                b3WorldId worldId, HashMap<Long, b3BodyId> bodies,
                HashMap<Long, b3ShapeId> shapes) {
            this.data = data;
            this.headerEnd = headerEnd;
            this.registryEnd = registryEnd;
            this.lengthScale = lengthScale;
            this.previousLengthScale = previousLengthScale;
            this.registry = registry;
            this.worldId = worldId;
            this.bodies = bodies;
            this.shapes = shapes;
            this.reader = new WireReader(data, headerEnd, registryEnd);
        }
    }

    static b3Recording createKeyframeRegistry(ReplaySession session) {
        b3Recording recording = b3CreateRecording(0);
        recording.revised = isRevisedRecording(session.data);
        for (int i = 0; i < session.registry.size(); ++i) {
            RegistrySeed seed = session.registry.get(i);
            int id = appendGeometry(recording, seed.kind, hash64Blob(seed.bytes), seed.bytes);
            if (id != i) {
                throw new IllegalStateException("invalid keyframe registry slot");
            }
        }
        return recording;
    }

    static ReplaySession createReplaySession(byte[] source, int size, int workerCount,
            b3CreateDebugShapeCallback createDebugShape,
            b3DestroyDebugShapeCallback destroyDebugShape,
            Object debugShapeContext) {
        if (source == null || size < B3_REC_HEADER_SIZE || size > source.length) {
            return null;
        }
        byte[] data = Arrays.copyOf(source, size);
        WireReader header = new WireReader(data, 0, size);
        if (header.u32() != B3_REC_MAGIC) {
            return null;
        }
        int major = header.u16();
        int minor = header.u16();
        requireRecordingVersion(major, minor);
        if (header.u8() != 8 || header.u8() != 0) {
            return null;
        }
        header.u8();
        header.u8();
        float lengthScale = header.f32();
        header.u32();
        header.u32();
        long snapshotSize = header.u64();
        long registryOffset = header.u64();
        long registrySize = header.u64();
        long headerEnd64 = B3_REC_HEADER_SIZE + snapshotSize;
        long registryEnd64 = registryOffset == 0 ? size : registryOffset;
        if (!header.ok || snapshotSize <= 0 || headerEnd64 > registryEnd64 || registryEnd64 > size
                || registryOffset + registrySize > size) {
            return null;
        }
        requireSnapshotVersion(data, B3_REC_HEADER_SIZE, (int) headerEnd64);
        ArrayList<RegistrySeed> registry = parseRegistry(data, registryOffset, registrySize);
        if (registry == null) {
            return null;
        }
        float previousScale = b3GetLengthUnitsPerMeter();
        b3WorldId replay = null;
        b3Recording canonicalRecording = null;
        boolean success = false;
        try {
            if (lengthScale > 0.0f) {
                b3SetLengthUnitsPerMeter(lengthScale);
            }
            int snapshotStart = B3_REC_HEADER_SIZE;
            int headerEnd = (int) headerEnd64;
            WireReader sr = new WireReader(data, snapshotStart, headerEnd);
            SnapshotConfig config = readSnapshotConfig(sr);
            if (config == null) {
                return null;
            }
            b3WorldDef def = config.def;
            float recycle = config.recycle;
            int flags = config.flags;
            def.workerCount = b3ClampInt(workerCount, 1, B3_MAX_WORKERS);
            def.createDebugShape = createDebugShape;
            def.destroyDebugShape = destroyDebugShape;
            def.userDebugShapeContext = debugShapeContext;
            replay = config.current ? B3WorldPort.createWorldForCurrentReference(def) : b3CreateWorld(def);
            b3World_EnableWarmStarting(replay, (flags & 2) != 0);
            b3World_EnableSpeculative(replay, (flags & 8) != 0);
            b3World_SetContactRecycleDistance(replay, recycle);
            HashMap<Long, b3BodyId> bodies = new HashMap<>();
            HashMap<Long, b3ShapeId> shapes = new HashMap<>();
            if (!restoreSupportedSnapshot(data, snapshotStart, headerEnd, replay, bodies, shapes, registry)) {
                return null;
            }
            canonicalRecording = b3CreateRecording(64);
            canonicalRecording.revised = def.useCurrentRevision;
            prepareCapture(canonicalRecording);
            byte[] canonical = B3WorldPort.getRecordingSnapshotForTest(replay, canonicalRecording);
            if (canonical.length != snapshotSize
                    || !Arrays.equals(canonical, Arrays.copyOfRange(data, B3_REC_HEADER_SIZE, headerEnd))
                    || !sameRegistry(canonicalRecording, registry)) {
                return null;
            }
            ReplaySession session = new ReplaySession(data, headerEnd, (int) registryEnd64, lengthScale,
                    previousScale, registry, replay, bodies, shapes);
            success = true;
            return session;
        } catch (IllegalArgumentException malformed) {
            return null;
        } finally {
            if (canonicalRecording != null) {
                b3DestroyRecording(canonicalRecording);
            }
            if (!success) {
                if (replay != null && b3World_IsValid(replay)) {
                    b3DestroyWorld(replay);
                }
                b3SetLengthUnitsPerMeter(previousScale);
            }
        }
    }

    static boolean dispatchReplayOne(ReplaySession s) {
        boolean current = isCurrentRecording(s.data);
        boolean revised = isRevisedRecording(s.data);
        WireReader r = s.reader;
        if (!r.ok || r.cursor + 4 > r.limit) {
            return false;
        }
        int opcode = r.u8();
        int payloadSize = r.u24();
        int payloadStart = r.cursor;
        int payloadEnd = payloadStart + payloadSize;
        if (!r.ok || payloadEnd > r.limit) {
            return false;
        }
        b3WorldId replay = s.worldId;
        HashMap<Long, b3BodyId> bodies = s.bodies;
        HashMap<Long, b3ShapeId> shapes = s.shapes;
        ArrayList<RegistrySeed> registry = s.registry;
        boolean destroyed = s.destroyed;
        if (opcode == 0x5C) {
            b3ShapeId shape = shapes.get(handleKey(r.u64()));
            if (shape == null) {
                return false;
            }
            b3Shape_SetName(shape, r.string());
            if (!r.ok || r.cursor > payloadEnd) {
                return false;
            }
            r.cursor = payloadEnd;
            s.lastOpcode = opcode;
            return true;
        }
        switch (opcode) {
            case 0x0E:
                r.u32();
                b3World_SetRestitutionIterations(replay, r.i32());
                break;
            case 0x0F:
                r.u32();
                b3World_EnableRestitutionPropagation(replay, r.bool());
                break;
            case 0x70:
                r.u32();
                b3World_SetIsotropicInertiaTolerance(replay, r.f32());
                break;
            case 0x3A: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_AllowFastRotation(body, r.bool());
                break;
            }
            case 0x3B: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetSafetyFactor(body, r.f32());
                break;
            }
            case 0x02:
                r.u32();
                b3World_EnableSleeping(replay, r.bool());
                break;
            case 0x03:
                r.u32();
                b3World_EnableContinuous(replay, r.bool());
                break;
            case 0x04:
                r.u32();
                b3World_SetRestitutionThreshold(replay, r.f32());
                break;
            case 0x05:
                r.u32();
                b3World_SetHitEventThreshold(replay, r.f32());
                break;
            case 0x06:
                r.u32();
                b3World_SetGravity(replay, r.vec3());
                break;
            case 0x07: {
                r.u32();
                b3ExplosionDef explosion = b3DefaultExplosionDef();
                explosion.maskBits = r.u64();
                explosion.position = new b3Pos(r.vec3());
                explosion.radius = r.f32();
                explosion.falloff = r.f32();
                explosion.impulsePerArea = r.f32();
                b3World_Explode(replay, explosion);
                break;
            }
            case 0x08: {
                r.u32();
                float hertz = r.f32();
                float dampingRatio = r.f32();
                float contactSpeed = r.f32();
                b3World_SetContactTuning(replay, hertz, dampingRatio, contactSpeed);
                break;
            }
            case 0x09:
                r.u32();
                b3World_SetContactRecycleDistance(replay, r.f32());
                break;
            case 0x0A:
                r.u32();
                b3World_SetMaximumLinearSpeed(replay, r.f32());
                break;
            case 0x0B:
                r.u32();
                b3World_EnableWarmStarting(replay, r.bool());
                break;
            case 0x0C:
                r.u32();
                b3World_RebuildStaticTree(replay);
                break;
            case 0x0D:
                r.u32();
                b3World_EnableSpeculative(replay, r.bool());
                break;
            case 0x10: {
                r.u32();
                b3BodyDef bodyDef = r.bodyDef();
                long expected = r.u64();
                b3BodyId actual = b3CreateBody(replay, bodyDef);
                if (!sameBodyHandle(expected, actual)) {
                    return false;
                }
                bodies.put(handleKey(expected), actual);
                break;
            }
            case 0x11: {
                long stored = r.u64();
                b3BodyId body = bodies.remove(handleKey(stored));
                if (body == null) {
                    return false;
                }
                b3DestroyBody(body);
                break;
            }
            case 0x20: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetTransform(body, new b3Pos(r.vec3()), r.quat());
                break;
            }
            case 0x22: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetType(body, r.i32());
                break;
            }
            case 0x23: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetName(body, r.string());
                break;
            }
            case 0x24: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetAngularVelocity(body, r.vec3());
                break;
            }
            case 0x25: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3WorldTransform target = new b3WorldTransform(new b3Pos(r.vec3()), r.quat());
                b3Body_SetTargetTransform(body, target, r.f32(), r.bool());
                break;
            }
            case 0x26: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_ApplyForce(body, r.vec3(), new b3Pos(r.vec3()), r.bool());
                break;
            }
            case 0x27: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_ApplyForceToCenter(body, r.vec3(), r.bool());
                break;
            }
            case 0x28: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_ApplyTorque(body, r.vec3(), r.bool());
                break;
            }
            case 0x29: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_ApplyLinearImpulse(body, r.vec3(), new b3Pos(r.vec3()), r.bool());
                break;
            }
            case 0x2A: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_ApplyLinearImpulseToCenter(body, r.vec3(), r.bool());
                break;
            }
            case 0x2B: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_ApplyAngularImpulse(body, r.vec3(), r.bool());
                break;
            }
            case 0x2C: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetMassData(body, r.massData());
                break;
            }
            case 0x2D: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_ApplyMassFromShapes(body);
                break;
            }
            case 0x2E: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetLinearDamping(body, r.f32());
                break;
            }
            case 0x2F: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetAngularDamping(body, r.f32());
                break;
            }
            case 0x30: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetGravityScale(body, r.f32());
                break;
            }
            case 0x31: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetAwake(body, r.bool());
                break;
            }
            case 0x32: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_EnableSleep(body, r.bool());
                break;
            }
            case 0x33: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetSleepThreshold(body, r.f32());
                break;
            }
            case 0x34: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_Disable(body);
                break;
            }
            case 0x35: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_Enable(body);
                break;
            }
            case 0x36: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                if (revised) {
                    B3.b3Body_SetFixedRotation(body, r.bool());
                } else {
                    b3Body_SetMotionLocks(body, r.locks());
                }
                break;
            }
            case 0x37: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetBullet(body, r.bool());
                break;
            }
            case 0x38: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_EnableContactRecycling(body, r.bool());
                break;
            }
            case 0x39: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_EnableHitEvents(body, r.bool());
                break;
            }
            case 0x40: {
                long recordedBody = r.u64();
                b3BodyId body = bodies.get(handleKey(recordedBody));
                if (body == null) {
                    return false;
                }
                b3ShapeDef shapeDef = r.shapeDef();
                b3Sphere sphere = new b3Sphere(r.vec3(), r.f32());
                long expected = r.u64();
                b3ShapeId actual = b3CreateSphereShape(body, shapeDef, sphere);
                if (!sameShapeHandle(expected, actual)) {
                    return false;
                }
                shapes.put(handleKey(expected), actual);
                break;
            }
            case 0x41: {
                long recordedBody = r.u64();
                b3BodyId body = bodies.get(handleKey(recordedBody));
                if (body == null) {
                    return false;
                }
                b3ShapeDef shapeDef = r.shapeDef();
                b3Capsule capsule = new b3Capsule(r.vec3(), r.vec3(), r.f32());
                long expected = r.u64();
                b3ShapeId actual = b3CreateCapsuleShape(body, shapeDef, capsule);
                if (!sameShapeHandle(expected, actual)) {
                    return false;
                }
                shapes.put(handleKey(expected), actual);
                break;
            }
            case 0x42: {
                long recordedBody = r.u64();
                b3BodyId body = bodies.get(handleKey(recordedBody));
                if (body == null) {
                    return false;
                }
                b3ShapeDef shapeDef = r.shapeDef();
                int geometryId = r.i32();
                if (geometryId < 0 || geometryId >= registry.size() || registry.get(geometryId).kind != 0) {
                    return false;
                }
                b3HullData hull = current ? B3HullFormat.read(registry.get(geometryId).bytes)
                        : B3CompoundPort.convertHullFromBytes(registry.get(geometryId).bytes);
                if (hull == null) {
                    return false;
                }
                long expected = r.u64();
                b3ShapeId actual = b3CreateHullShape(body, shapeDef, hull);
                if (!sameShapeHandle(expected, actual)) {
                    return false;
                }
                shapes.put(handleKey(expected), actual);
                break;
            }
            case 0x43: {
                long recordedBody = r.u64();
                b3BodyId body = bodies.get(handleKey(recordedBody));
                if (body == null) {
                    return false;
                }
                b3ShapeDef shapeDef = r.shapeDef();
                int geometryId = r.i32();
                if (geometryId < 0 || geometryId >= registry.size() || registry.get(geometryId).kind != 1) {
                    return false;
                }
                b3MeshData mesh = current ? B3MeshFormat.read(registry.get(geometryId).bytes)
                        : B3CompoundPort.convertMeshFromBytes(registry.get(geometryId).bytes);
                if (mesh == null) {
                    return false;
                }
                b3Vec3 scale = r.vec3();
                long expected = r.u64();
                b3ShapeId actual = b3CreateMeshShape(body, shapeDef, mesh, scale);
                if (!sameShapeHandle(expected, actual)) {
                    return false;
                }
                shapes.put(handleKey(expected), actual);
                break;
            }
            case 0x44: {
                long recordedBody = r.u64();
                b3BodyId body = bodies.get(handleKey(recordedBody));
                if (body == null) {
                    return false;
                }
                b3ShapeDef shapeDef = r.shapeDef();
                int geometryId = r.i32();
                if (geometryId < 0 || geometryId >= registry.size() || registry.get(geometryId).kind != 2) {
                    return false;
                }
                b3HeightFieldData heightField = current
                        ? B3HeightFieldFormat.read(registry.get(geometryId).bytes)
                        : B3HeightFieldPort.convertFromBytes(registry.get(geometryId).bytes);
                if (heightField == null) {
                    return false;
                }
                long expected = r.u64();
                b3ShapeId actual = b3CreateHeightFieldShape(body, shapeDef, heightField);
                if (!sameShapeHandle(expected, actual)) {
                    return false;
                }
                shapes.put(handleKey(expected), actual);
                break;
            }
            case 0x45: {
                long recordedBody = r.u64();
                b3BodyId body = bodies.get(handleKey(recordedBody));
                if (body == null) {
                    return false;
                }
                b3ShapeDef shapeDef = r.shapeDef();
                int geometryId = r.i32();
                if (geometryId < 0 || geometryId >= registry.size() || registry.get(geometryId).kind != 3) {
                    return false;
                }
                byte[] compoundBytes = registry.get(geometryId).bytes.clone();
                b3CompoundData compound = current ? B3CompoundFormat.read(compoundBytes)
                        : B3CompoundPort.convertFromBytes(compoundBytes, compoundBytes.length);
                if (compound == null) {
                    return false;
                }
                long expected = r.u64();
                b3ShapeId actual = b3CreateCompoundShape(body, shapeDef, compound);
                if (!sameShapeHandle(expected, actual)) {
                    return false;
                }
                shapes.put(handleKey(expected), actual);
                break;
            }
            case 0x46: {
                long stored = r.u64();
                b3ShapeId shape = shapes.remove(handleKey(stored));
                if (shape == null) {
                    return false;
                }
                b3DestroyShape(shape, r.bool());
                break;
            }
            case 0x50: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_SetDensity(shape, r.f32(), r.bool());
                break;
            }
            case 0x51: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_SetFriction(shape, r.f32());
                break;
            }
            case 0x52: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_SetRestitution(shape, r.f32());
                break;
            }
            case 0x53: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_SetSurfaceMaterial(shape, r.material());
                break;
            }
            case 0x54: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_SetFilter(shape, r.filter(), r.bool());
                break;
            }
            case 0x55: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_EnableSensorEvents(shape, r.bool());
                break;
            }
            case 0x56: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_EnableContactEvents(shape, r.bool());
                break;
            }
            case 0x57: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_EnablePreSolveEvents(shape, r.bool());
                break;
            }
            case 0x58: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_EnableHitEvents(shape, r.bool());
                break;
            }
            case 0x5D: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3SurfaceMaterial material = r.material();
                b3Shape_SetMeshMaterial(shape, material, r.i32());
                break;
            }
            case 0x5E: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                int geometryId = r.i32();
                if (shape == null || geometryId < 0 || geometryId >= registry.size()
                        || registry.get(geometryId).kind != 0) {
                    return false;
                }
                b3Shape_SetHull(shape, B3HullFormat.read(registry.get(geometryId).bytes));
                break;
            }
            case 0x5F: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                int geometryId = r.i32();
                if (shape == null || geometryId < 0 || geometryId >= registry.size()
                        || registry.get(geometryId).kind != 1) {
                    return false;
                }
                b3Shape_SetMesh(shape, B3MeshFormat.read(registry.get(geometryId).bytes), r.vec3());
                break;
            }
            case 0x59: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_SetSphere(shape, new b3Sphere(r.vec3(), r.f32()));
                break;
            }
            case 0x5A: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                b3Shape_SetCapsule(shape, new b3Capsule(r.vec3(), r.vec3(), r.f32()));
                break;
            }
            case 0x60: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (!revised || shape == null) {
                    return false;
                }
                B3.b3Shape_ApplyBuoyancy(shape, r.vec3(), new b3Pos(r.vec3()), r.f32(), r.vec3(),
                        r.f32(), r.f32(), r.bool());
                break;
            }
            case 0x5B: {
                b3ShapeId shape = shapes.get(handleKey(r.u64()));
                if (shape == null) {
                    return false;
                }
                if (revised) {
                    b3Shape_ApplyWind(shape, r.vec3(), r.f32(), r.f32(), r.bool());
                } else {
                    b3Shape_ApplyWind(shape, r.vec3(), r.f32(), r.f32(), r.f32(), r.bool());
                }
                break;
            }
            case 0x21: {
                b3BodyId body = bodies.get(handleKey(r.u64()));
                if (body == null) {
                    return false;
                }
                b3Body_SetLinearVelocity(body, r.vec3());
                break;
            }
            case 0x81: {
                if (!revised) {
                    return false;
                }
                r.u32();
                b3MoverJointDef def = B3.b3DefaultMoverJointDef();
                def.base = r.jointDef(bodies);
                def.base.internalValue = B3_SECRET_COOKIE;
                def.linearVelocity = r.vec3();
                def.maxForce = r.f32();
                long expected = r.u64();
                if (!r.ok || !sameJointHandle(expected, B3.b3CreateMoverJoint(replay, def))) {
                    return false;
                }
                break;
            }
            case 0x84: {
                if (!revised) {
                    return false;
                }
                r.u32();
                b3PogoJointDef def = B3.b3DefaultPogoJointDef();
                def.base = r.jointDef(bodies);
                def.base.internalValue = B3_SECRET_COOKIE;
                def.normal = r.vec3();
                def.hertz = r.f32();
                def.dampingRatio = r.f32();
                def.restLength = r.f32();
                def.maxTensionForce = r.f32();
                def.maxCompressionForce = r.f32();
                def.impulse = r.f32();
                def.velocity = r.f32();
                long expected = r.u64();
                if (!r.ok || !sameJointHandle(expected, B3.b3CreatePogoJoint(replay, def))) {
                    return false;
                }
                break;
            }
            case 0x8B: {
                if (!revised) {
                    return false;
                }
                r.u32();
                b3MotionLockJointDef def = B3.b3DefaultMotionLockJointDef();
                def.base = r.jointDef(bodies);
                def.base.internalValue = B3_SECRET_COOKIE;
                def.lockLinearX = r.bool();
                def.lockLinearY = r.bool();
                def.lockLinearZ = r.bool();
                def.lockAngularXY = r.bool();
                long expected = r.u64();
                if (!r.ok || !sameJointHandle(expected, B3.b3CreateMotionLockJoint(replay, def))) {
                    return false;
                }
                break;
            }
            case 0x8E: {
                if (!revised) {
                    return false;
                }
                r.u32();
                b3TireJointDef def = B3.b3DefaultTireJointDef();
                def.base = r.jointDef(bodies);
                def.base.internalValue = B3_SECRET_COOKIE;
                def.normal = r.vec3();
                def.radius = r.f32();
                def.halfWidth = r.f32();
                def.maxSuspensionLength = r.f32();
                def.restLength = r.f32();
                def.suspensionHertz = r.f32();
                def.suspensionDampingRatio = r.f32();
                def.bumpDampingRatio = r.f32();
                def.maxSuspensionForce = r.f32();
                def.bumpStopHertz = r.f32();
                def.bumpStopDampingRatio = r.f32();
                def.lateralFriction = r.f32();
                def.rollingFriction = r.f32();
                def.rollingResistance = r.f32();
                def.brakeForce = r.f32();
                def.tireForceHeight = r.f32();
                def.suspensionImpulse = r.f32();
                def.stopImpulse = r.f32();
                def.lateralImpulse = r.f32();
                def.rollingImpulse = r.f32();
                long expected = r.u64();
                if (!r.ok || !sameJointHandle(expected, B3.b3CreateTireJoint(replay, def))) {
                    return false;
                }
                break;
            }
            case 0x90: {
                r.u32();
                b3ParallelJointDef jointDef = r.parallelJointDef(bodies);
                jointDef.base.internalValue = B3_SECRET_COOKIE;
                long expected = r.u64();
                b3JointId actual = b3CreateParallelJoint(replay, jointDef);
                if (!sameJointHandle(expected, actual)) {
                    return false;
                }
                break;
            }
            case 0x91: {
                r.u32();
                b3DistanceJointDef jointDef = r.distanceJointDef(bodies);
                jointDef.base.internalValue = B3_SECRET_COOKIE;
                long expected = r.u64();
                b3JointId actual = b3CreateDistanceJoint(replay, jointDef);
                if (!sameJointHandle(expected, actual)) {
                    return false;
                }
                break;
            }
            case 0x92: {
                r.u32();
                b3FilterJointDef jointDef = r.filterJointDef(bodies);
                jointDef.base.internalValue = B3_SECRET_COOKIE;
                long expected = r.u64();
                b3JointId actual = b3CreateFilterJoint(replay, jointDef);
                if (!sameJointHandle(expected, actual)) {
                    return false;
                }
                break;
            }
            case 0x93: {
                r.u32();
                b3MotorJointDef jointDef = r.motorJointDef(bodies);
                jointDef.base.internalValue = B3_SECRET_COOKIE;
                long expected = r.u64();
                b3JointId actual = b3CreateMotorJoint(replay, jointDef);
                if (!sameJointHandle(expected, actual)) {
                    return false;
                }
                break;
            }
            case 0x94: {
                r.u32();
                b3PrismaticJointDef jointDef = r.prismaticJointDef(bodies);
                jointDef.base.internalValue = B3_SECRET_COOKIE;
                long expected = r.u64();
                b3JointId actual = b3CreatePrismaticJoint(replay, jointDef);
                if (!sameJointHandle(expected, actual)) {
                    return false;
                }
                break;
            }
            case 0x95: {
                r.u32();
                b3RevoluteJointDef jointDef = r.revoluteJointDef(bodies);
                jointDef.base.internalValue = B3_SECRET_COOKIE;
                long expected = r.u64();
                b3JointId actual = b3CreateRevoluteJoint(replay, jointDef);
                if (!sameJointHandle(expected, actual)) {
                    return false;
                }
                break;
            }
            case 0x96: {
                r.u32();
                b3SphericalJointDef jointDef = r.sphericalJointDef(bodies);
                jointDef.base.internalValue = B3_SECRET_COOKIE;
                long expected = r.u64();
                b3JointId actual = b3CreateSphericalJoint(replay, jointDef);
                if (!sameJointHandle(expected, actual)) {
                    return false;
                }
                break;
            }
            case 0x97: {
                r.u32();
                b3WeldJointDef jointDef = r.weldJointDef(bodies);
                jointDef.base.internalValue = B3_SECRET_COOKIE;
                long expected = r.u64();
                b3JointId actual = b3CreateWeldJoint(replay, jointDef);
                if (!sameJointHandle(expected, actual)) {
                    return false;
                }
                break;
            }
            case 0x98: {
                r.u32();
                b3WheelJointDef jointDef = r.wheelJointDef(bodies);
                jointDef.base.internalValue = B3_SECRET_COOKIE;
                long expected = r.u64();
                b3JointId actual = b3CreateWheelJoint(replay, jointDef);
                if (!sameJointHandle(expected, actual)) {
                    return false;
                }
                break;
            }
            case 0x99: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DestroyJoint(joint, r.bool());
                break;
            }
            case 0x82: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3MoverJoint_SetLinearVelocity(joint, r.vec3());
                break;
            }
            case 0x83: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3MoverJoint_SetMaxVelocityForce(joint, r.f32());
                break;
            }
            case 0x85: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3PogoJoint_SetRestLength(joint, r.f32());
                break;
            }
            case 0x86: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3PogoJoint_SetSpringHertz(joint, r.f32());
                break;
            }
            case 0x87: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3PogoJoint_SetSpringDampingRatio(joint, r.f32());
                break;
            }
            case 0x88: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3PogoJoint_SetMaxTensionForce(joint, r.f32());
                break;
            }
            case 0x89: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3PogoJoint_SetMaxCompressionForce(joint, r.f32());
                break;
            }
            case 0x8A: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3PogoJoint_SetNormal(joint, r.vec3());
                break;
            }
            case 0x8C: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3MotionLockJoint_EnableLinearLock(joint, r.i32(), r.bool());
                break;
            }
            case 0x8D: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3MotionLockJoint_EnableAngularLock(joint, r.bool());
                break;
            }
            case 0x8F: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3TireJoint_SetContact(joint, r.vec3(), r.vec3());
                break;
            }
            case 0x71: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3TireJoint_SetBrakeForce(joint, r.f32());
                break;
            }
            case 0x72: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (!revised || joint == null) {
                    return false;
                }
                B3.b3RevoluteJoint_SetMaxSpringTorque(joint, r.f32());
                break;
            }
            case 0x9A: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3Joint_SetLocalFrameA(joint, r.transform());
                break;
            }
            case 0x9B: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3Joint_SetLocalFrameB(joint, r.transform());
                break;
            }
            case 0x9C: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3Joint_SetCollideConnected(joint, r.bool());
                break;
            }
            case 0x9D: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3Joint_WakeBodies(joint);
                break;
            }
            case 0x9E: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3Joint_SetConstraintTuning(joint, r.f32(), r.f32());
                break;
            }
            case 0x9F: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3Joint_SetForceThreshold(joint, r.f32());
                break;
            }
            case 0xA0: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3Joint_SetTorqueThreshold(joint, r.f32());
                break;
            }
            case 0xA1: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3ParallelJoint_SetSpringHertz(joint, r.f32());
                break;
            }
            case 0xA2: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3ParallelJoint_SetSpringDampingRatio(joint, r.f32());
                break;
            }
            case 0xA3: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3ParallelJoint_SetMaxTorque(joint, r.f32());
                break;
            }
            case 0xA4: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DistanceJoint_SetLength(joint, r.f32());
                break;
            }
            case 0xA5: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DistanceJoint_EnableSpring(joint, r.bool());
                break;
            }
            case 0xA6: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DistanceJoint_SetSpringForceRange(joint, r.f32(), r.f32());
                break;
            }
            case 0xA7: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DistanceJoint_SetSpringHertz(joint, r.f32());
                break;
            }
            case 0xA8: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DistanceJoint_SetSpringDampingRatio(joint, r.f32());
                break;
            }
            case 0xA9: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DistanceJoint_EnableLimit(joint, r.bool());
                break;
            }
            case 0xAA: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DistanceJoint_SetLengthRange(joint, r.f32(), r.f32());
                break;
            }
            case 0xAB: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DistanceJoint_EnableMotor(joint, r.bool());
                break;
            }
            case 0xAC: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DistanceJoint_SetMotorSpeed(joint, r.f32());
                break;
            }
            case 0xAD: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3DistanceJoint_SetMaxMotorForce(joint, r.f32());
                break;
            }
            case 0xAE: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3MotorJoint_SetLinearVelocity(joint, r.vec3());
                break;
            }
            case 0xAF: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3MotorJoint_SetAngularVelocity(joint, r.vec3());
                break;
            }
            case 0xB0: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3MotorJoint_SetMaxVelocityForce(joint, r.f32());
                break;
            }
            case 0xB1: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3MotorJoint_SetMaxVelocityTorque(joint, r.f32());
                break;
            }
            case 0xB2: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3MotorJoint_SetLinearHertz(joint, r.f32());
                break;
            }
            case 0xB3: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3MotorJoint_SetLinearDampingRatio(joint, r.f32());
                break;
            }
            case 0xB4: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3MotorJoint_SetAngularHertz(joint, r.f32());
                break;
            }
            case 0xB5: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3MotorJoint_SetAngularDampingRatio(joint, r.f32());
                break;
            }
            case 0xB6: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3MotorJoint_SetMaxSpringForce(joint, r.f32());
                break;
            }
            case 0xB7: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3MotorJoint_SetMaxSpringTorque(joint, r.f32());
                break;
            }
            case 0xB8: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3PrismaticJoint_EnableSpring(joint, r.bool());
                break;
            }
            case 0xB9: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3PrismaticJoint_SetSpringHertz(joint, r.f32());
                break;
            }
            case 0xBA: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3PrismaticJoint_SetSpringDampingRatio(joint, r.f32());
                break;
            }
            case 0xBB: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3PrismaticJoint_SetTargetTranslation(joint, r.f32());
                break;
            }
            case 0xBC: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3PrismaticJoint_EnableLimit(joint, r.bool());
                break;
            }
            case 0xBD: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3PrismaticJoint_SetLimits(joint, r.f32(), r.f32());
                break;
            }
            case 0xBE: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3PrismaticJoint_EnableMotor(joint, r.bool());
                break;
            }
            case 0xBF: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3PrismaticJoint_SetMotorSpeed(joint, r.f32());
                break;
            }
            case 0xC0: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3PrismaticJoint_SetMaxMotorForce(joint, r.f32());
                break;
            }
            case 0xC1: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3RevoluteJoint_EnableSpring(joint, r.bool());
                break;
            }
            case 0xC2: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3RevoluteJoint_SetSpringHertz(joint, r.f32());
                break;
            }
            case 0xC3: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3RevoluteJoint_SetSpringDampingRatio(joint, r.f32());
                break;
            }
            case 0xC4: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3RevoluteJoint_SetTargetAngle(joint, r.f32());
                break;
            }
            case 0xC5: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3RevoluteJoint_EnableLimit(joint, r.bool());
                break;
            }
            case 0xC6: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3RevoluteJoint_SetLimits(joint, r.f32(), r.f32());
                break;
            }
            case 0xC7: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3RevoluteJoint_EnableMotor(joint, r.bool());
                break;
            }
            case 0xC8: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3RevoluteJoint_SetMotorSpeed(joint, r.f32());
                break;
            }
            case 0xC9: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3RevoluteJoint_SetMaxMotorTorque(joint, r.f32());
                break;
            }
            case 0xCA: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_EnableConeLimit(joint, r.bool());
                break;
            }
            case 0xCB: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_SetConeLimit(joint, r.f32());
                break;
            }
            case 0xCC: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_EnableTwistLimit(joint, r.bool());
                break;
            }
            case 0xCD: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_SetTwistLimits(joint, r.f32(), r.f32());
                break;
            }
            case 0xCE: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_EnableSpring(joint, r.bool());
                break;
            }
            case 0xCF: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_SetSpringHertz(joint, r.f32());
                break;
            }
            case 0xD0: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_SetSpringDampingRatio(joint, r.f32());
                break;
            }
            case 0xD1: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_SetTargetRotation(joint, r.quat());
                break;
            }
            case 0xD2: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_EnableMotor(joint, r.bool());
                break;
            }
            case 0xD3: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_SetMotorVelocity(joint, r.vec3());
                break;
            }
            case 0xD4: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3SphericalJoint_SetMaxMotorTorque(joint, r.f32());
                break;
            }
            case 0xD5: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WeldJoint_SetLinearHertz(joint, r.f32());
                break;
            }
            case 0xD6: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WeldJoint_SetLinearDampingRatio(joint, r.f32());
                break;
            }
            case 0xD7: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WeldJoint_SetAngularHertz(joint, r.f32());
                break;
            }
            case 0xD8: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WeldJoint_SetAngularDampingRatio(joint, r.f32());
                break;
            }
            case 0xD9: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_EnableSuspension(joint, r.bool());
                break;
            }
            case 0xDA: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_SetSuspensionHertz(joint, r.f32());
                break;
            }
            case 0xDB: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_SetSuspensionDampingRatio(joint, r.f32());
                break;
            }
            case 0xDC: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_EnableSuspensionLimit(joint, r.bool());
                break;
            }
            case 0xDD: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_SetSuspensionLimits(joint, r.f32(), r.f32());
                break;
            }
            case 0xDE: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_EnableSpinMotor(joint, r.bool());
                break;
            }
            case 0xDF: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_SetSpinMotorSpeed(joint, r.f32());
                break;
            }
            case 0xE0: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_SetMaxSpinTorque(joint, r.f32());
                break;
            }
            case 0xE1: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_EnableSteering(joint, r.bool());
                break;
            }
            case 0xE2: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_SetSteeringHertz(joint, r.f32());
                break;
            }
            case 0xE3: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_SetSteeringDampingRatio(joint, r.f32());
                break;
            }
            case 0xE4: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_SetMaxSteeringTorque(joint, r.f32());
                break;
            }
            case 0xE5: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_EnableSteeringLimit(joint, r.bool());
                break;
            }
            case 0xE6: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_SetSteeringLimits(joint, r.f32(), r.f32());
                break;
            }
            case 0xE7: {
                b3JointId joint = replayJoint(replay, r.u64());
                if (joint == null) {
                    return false;
                }
                b3WheelJoint_SetTargetSteeringAngle(joint, r.f32());
                break;
            }
            case 0xE8:
                if (!replayQueryOverlapAabb(r, replay)) {
                    s.diverged = true;
                }
                break;
            case 0xE9:
                if (!replayQueryOverlapShape(r, replay)) {
                    s.diverged = true;
                }
                break;
            case 0xEA:
                if (!replayQueryCastRay(r, replay)) {
                    s.diverged = true;
                }
                break;
            case 0xEB:
                if (!replayQueryCastShape(r, replay)) {
                    s.diverged = true;
                }
                break;
            case 0xEC:
                if (!replayQueryCastRayClosest(r, replay)) {
                    s.diverged = true;
                }
                break;
            case 0xED:
                if (!replayQueryCastMover(r, replay)) {
                    s.diverged = true;
                }
                break;
            case 0xEE:
                if (!replayQueryCollideMover(r, replay)) {
                    s.diverged = true;
                }
                break;
            case 0xEF:
                r.u64();
                break;
            case 0x80:
                r.u32();
                b3World_Step(replay, r.f32(), r.i32());
                break;
            case 0xF1:
                r.u32();
                if (B3WorldPort.getWorldStateHashForTest(replay) != r.u64()) {
                    s.diverged = true;
                }
                break;
            case 0xF2:
                r.vec3();
                r.vec3();
                break;
            case 0x01:
                r.u32();
                destroyed = true;
                break;
            default:
                break;
        }
        if (!r.ok || r.cursor > payloadEnd) {
            return false;
        }
        r.cursor = payloadEnd;
        s.destroyed = destroyed;
        s.lastOpcode = opcode;
        return true;
    }

    static boolean restartReplaySession(ReplaySession session, int workerCount,
            b3CreateDebugShapeCallback createDebugShape,
            b3DestroyDebugShapeCallback destroyDebugShape,
            Object debugShapeContext) {
        if (session == null || session.worldId == null || !b3World_IsValid(session.worldId)) {
            return false;
        }
        WireReader sr = new WireReader(session.data, B3_REC_HEADER_SIZE, session.headerEnd);
        SnapshotConfig config = readSnapshotConfig(sr);
        if (config == null) {
            return false;
        }
        b3WorldDef def = config.def;
        float recycle = config.recycle;
        int flags = config.flags;
        def.workerCount = b3ClampInt(workerCount, 1, B3_MAX_WORKERS);
        def.createDebugShape = createDebugShape;
        def.destroyDebugShape = destroyDebugShape;
        def.userDebugShapeContext = debugShapeContext;
        B3WorldPort.DebugShapeRestore debugShapes = B3WorldPort.resetWorldForReplay(session.worldId, def);
        boolean restored = false;
        try {
            b3World_EnableWarmStarting(session.worldId, (flags & 2) != 0);
            b3World_EnableSpeculative(session.worldId, (flags & 8) != 0);
            b3World_SetContactRecycleDistance(session.worldId, recycle);
            session.bodies.clear();
            session.shapes.clear();
            if (!restoreSupportedSnapshot(session.data, B3_REC_HEADER_SIZE, session.headerEnd,
                    session.worldId, session.bodies, session.shapes, session.registry)) {
                return false;
            }
            session.reader.cursor = session.headerEnd;
            session.reader.ok = true;
            session.destroyed = false;
            session.diverged = false;
            session.lastOpcode = -1;
            restored = true;
            return true;
        } finally {
            B3WorldPort.finishWorldReplayReset(session.worldId, debugShapes, restored);
        }
    }

    static boolean restoreReplayKeyframe(ReplaySession session, byte[] image, int cursor,
            boolean diverged, int workerCount,
            b3CreateDebugShapeCallback createDebugShape,
            b3DestroyDebugShapeCallback destroyDebugShape,
            Object debugShapeContext) {
        if (session == null || image == null
                || session.worldId == null || !b3World_IsValid(session.worldId)) {
            return false;
        }
        WireReader sr = new WireReader(image, 0, image.length);
        SnapshotConfig config = readSnapshotConfig(sr);
        if (config == null) {
            return false;
        }
        b3WorldDef def = config.def;
        float recycle = config.recycle;
        int flags = config.flags;
        def.workerCount = b3ClampInt(workerCount, 1, B3_MAX_WORKERS);
        def.createDebugShape = createDebugShape;
        def.destroyDebugShape = destroyDebugShape;
        def.userDebugShapeContext = debugShapeContext;
        B3WorldPort.DebugShapeRestore debugShapes = B3WorldPort.resetWorldForReplay(session.worldId, def);
        boolean restored = false;
        try {
            b3World_EnableWarmStarting(session.worldId, (flags & 2) != 0);
            b3World_EnableSpeculative(session.worldId, (flags & 8) != 0);
            b3World_SetContactRecycleDistance(session.worldId, recycle);
            session.bodies.clear();
            session.shapes.clear();
            if (!restoreSupportedSnapshot(image, 0, image.length, session.worldId,
                    session.bodies, session.shapes, session.registry)) {
                return false;
            }
            session.reader.cursor = cursor;
            session.reader.ok = true;
            session.destroyed = false;
            session.diverged = diverged;
            session.lastOpcode = -1;
            restored = true;
            return true;
        } finally {
            B3WorldPort.finishWorldReplayReset(session.worldId, debugShapes, restored);
        }
    }

    static void destroyReplaySession(ReplaySession session) {
        if (session == null) {
            return;
        }
        if (session.worldId != null && b3World_IsValid(session.worldId)) {
            b3DestroyWorld(session.worldId);
        }
        session.worldId = null;
        b3SetLengthUnitsPerMeter(session.previousLengthScale);
    }

    private static final class SnapshotConfig {
        final b3WorldDef def = b3DefaultWorldDef();
        boolean current;
        float recycle;
        int flags;
    }

    private static SnapshotConfig readSnapshotConfig(WireReader r) {
        if (r.u32() != 0x33534E42) {
            return null;
        }
        int version = r.u32();
        if (version != 11 && version != 12) {
            throw unsupportedSnapshot(version);
        }
        SnapshotConfig result = new SnapshotConfig();
        result.current = true;
        if (r.u32() != (version == 12 ? SNAPSHOT_12_LAYOUT : 0x2b80ea51) || r.u32() != 0) {
            return null;
        }
        b3WorldDef def = result.def;
        def.useCurrentRevision = version == 12;
        def.gravity = r.vec3();
        def.hitEventThreshold = r.f32();
        def.restitutionThreshold = r.f32();
        if (result.current) {
            def.restitutionIterations = r.i32();
        }
        def.maximumLinearSpeed = r.f32();
        if (result.current) {
            def.isotropicInertiaTolerance = r.f32();
        }
        def.contactSpeed = r.f32();
        def.contactHertz = r.f32();
        def.contactDampingRatio = r.f32();
        result.recycle = r.f32();
        r.u64();
        r.i32();
        r.f32();
        r.f32();
        r.i32();
        if (result.current) {
            r.i32();
        }
        def.capacity.staticShapeCount = r.i32();
        def.capacity.dynamicShapeCount = r.i32();
        def.capacity.staticBodyCount = r.i32();
        def.capacity.dynamicBodyCount = r.i32();
        def.capacity.contactCount = r.i32();
        result.flags = r.u8();
        if (!r.ok) {
            return null;
        }
        def.enableSleep = (result.flags & 1) != 0;
        def.enableContinuous = (result.flags & 4) != 0;
        def.enableRestitutionPropagation = (result.flags & 16) != 0;
        // Older and native snapshots retain the native limit by leaving this flag clear.
        def.enableDynamicMeshContacts = (result.flags & 32) != 0;
        def.useFullTOIRadius = (result.flags & 64) != 0;
        return result;
    }

    private static b3DynamicTree readCurrentSnapshotTree(WireReader r) {
        if (r.u64() != B3PairedTree.VERSION) {
            return null;
        }
        int end = r.i32();
        int free = r.i32();
        int count = r.i32();
        int capacity = r.i32();
        int proxyFree = r.i32();
        int ordered = r.i32();
        if (!r.ok || end < 2 || (end & 1) != 0 || capacity < 1 || count < 0 || count > capacity || ordered < 0
                || ordered > 1) {
            return null;
        }
        long imageBytes = 36L * end + 24L * capacity;
        if (imageBytes > Integer.MAX_VALUE - 112) {
            return null;
        }
        int offset = take(r, (int) imageBytes);
        if (offset < 0) {
            return null;
        }
        java.nio.ByteBuffer bytes = java.nio.ByteBuffer.allocate(112 + (int) imageBytes)
                .order(java.nio.ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, B3PairedTree.VERSION);
        bytes.putInt(32, end);
        bytes.putInt(36, end);
        bytes.putInt(40, free);
        bytes.putInt(44, count);
        bytes.putInt(48, capacity);
        bytes.putInt(52, proxyFree);
        bytes.put(108, (byte) ordered);
        bytes.position(112);
        bytes.put(r.data, offset, r.cursor - offset);
        try {
            return B3PairedTree.load(bytes.array(), 1f);
        } catch (IllegalArgumentException malformed) {
            return null;
        }
    }

    private static void requireRecordingVersion(int major, int minor) {
        if ((major != B3_REC_VERSION_MAJOR || minor != B3_REC_VERSION_MINOR)
                && (major != CURRENT_MAJOR || minor != CURRENT_MINOR)) {
            throw new IllegalArgumentException("Unsupported recording format " + major + "." + minor
                    + ". Expected 6.9 or 9.11.");
        }
    }

    private static IllegalArgumentException unsupportedSnapshot(int version) {
        return new IllegalArgumentException("Unsupported snapshot format " + version
                + ". Expected snapshot 11 for 6.9 or 12 for 9.11.");
    }

    private static void requireSnapshotVersion(byte[] data, int start, int end) {
        if (end - start >= 8 && readU32(data, start) == 0x33534E42
                && readU32(data, start + 4) != (isRevisedRecording(data) ? 12 : 11)) {
            throw unsupportedSnapshot(readU32(data, start + 4));
        }
    }

    static boolean isCurrentRecording(byte[] data) {
        return data != null && data.length >= 8 && readU32(data, 0) == B3_REC_MAGIC
                && ((u16At(data, 4) == 6 && u16At(data, 6) == 9) || isRevisedRecording(data));
    }

    private static boolean isRevisedRecording(byte[] data) {
        return data != null && data.length >= 8 && readU32(data, 0) == B3_REC_MAGIC
                && u16At(data, 4) == CURRENT_MAJOR && u16At(data, 6) == CURRENT_MINOR;
    }

    private static boolean skipSnapshotPodArray(WireReader r, int elementSize) {
        int count = r.i32();
        return count >= 0 && skip(r, (long) count * elementSize);
    }

    private static boolean skipSnapshotBitSet(WireReader r) {
        int blockCount = r.u32();
        return blockCount >= 0 && skip(r, 8L * blockCount);
    }

    private static ArrayList<RegistrySeed> parseRegistry(byte[] data, long offset, long size) {
        ArrayList<RegistrySeed> result = new ArrayList<>();
        if (offset == 0 && size == 0) {
            return result;
        }
        if (offset < 0 || size < 8 || offset + size > data.length) {
            return null;
        }
        WireReader reader = new WireReader(data, (int) offset, (int) (offset + size));
        int count = reader.i32();
        if (count < 0 || count > 100000) {
            return null;
        }
        for (int index = 0; index < count; index++) {
            int kind = reader.u8();
            int byteCount = reader.i32();
            int start = take(reader, byteCount);
            if (start < 0 || kind < 0 || kind > 3) {
                return null;
            }
            byte[] blob = Arrays.copyOfRange(data, start, start + byteCount);
            // Compound blobs are consumed by shape creation during replay. Reject malformed entries
            // before allocating the replay world, matching native load/replay failure semantics.
            if (kind == 3 && b3ValidateCompound(blob, byteCount) == null) {
                return null;
            }
            result.add(new RegistrySeed(kind, blob));
        }
        int tagCount = reader.i32();
        if (tagCount < 0 || tagCount > 100000) {
            return null;
        }
        for (int index = 0; index < tagCount; index++) {
            reader.u64();
            reader.u64();
            reader.string();
        }
        return reader.ok && reader.cursor == reader.limit ? result : null;
    }

    private static boolean sameRegistry(b3Recording recording, ArrayList<RegistrySeed> registry) {
        if (recording.registryBytes.size() > registry.size()) {
            return false;
        }
        for (int i = 0; i < recording.registryBytes.size(); ++i) {
            if (recording.registryKinds.get(i) != registry.get(i).kind
                    || !Arrays.equals(recording.registryBytes.get(i), registry.get(i).bytes)) {
                return false;
            }
        }
        return true;
    }

    private static long handleKey(long value) {
        return value & 0xffffffff0000ffffL;
    }

    private static boolean skip(WireReader r, long count) {
        if (count < 0 || count > Integer.MAX_VALUE || r.cursor + count > r.limit) {
            r.ok = false;
            return false;
        }
        r.cursor += (int) count;
        return true;
    }

    private static int take(WireReader r, int count) {
        int offset = r.cursor;
        return skip(r, count) ? offset : -1;
    }

    private static int intAt(byte[] d, int o) {
        return (d[o] & 255) | (d[o + 1] & 255) << 8 | (d[o + 2] & 255) << 16 | d[o + 3] << 24;
    }

    private static int u16At(byte[] d, int o) {
        return (d[o] & 255) | (d[o + 1] & 255) << 8;
    }

    private static long longAt(byte[] d, int o) {
        return (intAt(d, o) & 0xffffffffL) | (long) intAt(d, o + 4) << 32;
    }

    private static float floatAt(byte[] d, int o) {
        return Float.intBitsToFloat(intAt(d, o));
    }

    private static b3Vec3 vecAt(byte[] d, int o) {
        return new b3Vec3(floatAt(d, o), floatAt(d, o + 4), floatAt(d, o + 8));
    }

    private static b3Matrix3 matrixAt(byte[] d, int o) {
        return new b3Matrix3(vecAt(d, o), vecAt(d, o + 12), vecAt(d, o + 24));
    }

    private static b3Quat quatAt(byte[] d, int o) {
        return new b3Quat(vecAt(d, o), floatAt(d, o + 12));
    }

    private static String fixedStringAt(byte[] d, int o, int count) {
        int n = 0;
        while (n < count && d[o + n] != 0) {
            ++n;
        }
        return new String(d, o, n, StandardCharsets.UTF_8);
    }

    private static b3SurfaceMaterial materialAt(byte[] d, int o) {
        b3SurfaceMaterial m = new b3SurfaceMaterial();
        m.friction = floatAt(d, o);
        m.restitution = floatAt(d, o + 4);
        m.rollingResistance = floatAt(d, o + 8);
        m.tangentVelocity = vecAt(d, o + 12);
        m.userMaterialId = longAt(d, o + 24);
        m.customColor = intAt(d, o + 32);
        m.padding = intAt(d, o + 36);
        return m;
    }

    private static final class SeedBodySim {
        int bodyId;
        int setIndex;
        int flags;
        int stateFlags;
        float maxAngularVelocity;
        float linearDamping;
        float angularDamping;
        float gravityScale;
        b3Pos position;
        b3Quat rotation;
        b3Vec3 linearVelocity;
        b3Vec3 angularVelocity;
        b3Vec3 localCenter;
        b3Vec3 force;
        b3Vec3 torque;
        b3Vec3 maxExtent;
        b3Pos worldCenter;
        float mass;
        float inverseMass;
        float minExtent;
        b3Matrix3 inertia;
        b3Matrix3 localInverseInertia;
        b3Matrix3 worldInverseInertia;
    }

    private static final class SnapshotJointSeed {
        final int bodyA;
        final int bodyB;
        final int type;
        final int generation;
        final int colorIndex;
        final int localIndex;
        final float drawScale;
        final boolean collideConnected;

        SnapshotJointSeed(int bodyA, int bodyB, int type, int generation, int colorIndex, int localIndex,
                float drawScale, boolean collideConnected) {
            this.bodyA = bodyA;
            this.bodyB = bodyB;
            this.type = type;
            this.generation = generation;
            this.colorIndex = colorIndex;
            this.localIndex = localIndex;
            this.drawScale = drawScale;
            this.collideConnected = collideConnected;
        }
    }

    private static final class SnapshotContactSeed {
        int child;
        long generation;
        boolean touching;
        b3AABB meshBounds;
        int[] triangles;
        b3SimplexCache[] triangleSimplex;
        b3SATCache[] triangleSat;
        final int shapeA;
        final int shapeB;
        final b3Manifold[] manifolds;
        final boolean relativeTransformValid;
        final boolean recycleHint;
        final boolean enableContactEvents;
        final boolean enableHitEvents;
        final b3Quat cachedRotationA;
        final b3Quat cachedRotationB;
        final b3Transform cachedRelativePose;
        final float friction;
        final float restitution;
        final float rollingResistance;
        final b3Vec3 tangentVelocity;
        final b3SimplexCache simplexCache;
        final b3SATCache satCache;

        SnapshotContactSeed(int shapeA, int shapeB, b3Manifold[] manifolds, boolean relativeTransformValid,
                boolean recycleHint,
                b3Quat cachedRotationA, b3Quat cachedRotationB, b3Transform cachedRelativePose,
                boolean enableContactEvents, boolean enableHitEvents, float friction, float restitution,
                float rollingResistance, b3Vec3 tangentVelocity, b3SimplexCache simplexCache,
                b3SATCache satCache) {
            this.shapeA = shapeA;
            this.shapeB = shapeB;
            this.manifolds = manifolds;
            this.relativeTransformValid = relativeTransformValid;
            this.recycleHint = recycleHint;
            this.cachedRotationA = cachedRotationA;
            this.cachedRotationB = cachedRotationB;
            this.cachedRelativePose = cachedRelativePose;
            this.enableContactEvents = enableContactEvents;
            this.enableHitEvents = enableHitEvents;
            this.friction = friction;
            this.restitution = restitution;
            this.rollingResistance = rollingResistance;
            this.tangentVelocity = tangentVelocity;
            this.simplexCache = simplexCache;
            this.satCache = satCache;
        }
    }

    private static final class SnapshotDistanceJointSimSeed {
        int extensionOffset;
        int jointId;
        int bodyA;
        int bodyB;
        int type;
        int indexA;
        int indexB;
        float invMassA;
        float invMassB;
        float constraintHertz;
        float constraintDampingRatio;
        float constraintBiasRate;
        float constraintMassScale;
        float constraintImpulseScale;
        float forceThreshold;
        float torqueThreshold;
        float length;
        float hertz;
        float dampingRatio;
        float lowerSpringForce;
        float upperSpringForce;
        float minLength;
        float maxLength;
        float maxMotorForce;
        float motorSpeed;
        float impulse;
        float lowerImpulse;
        float upperImpulse;
        float motorImpulse;
        float distanceBiasRate;
        float distanceMassScale;
        float distanceImpulseScale;
        float axialMass;
        float maxVelocityForce;
        float maxVelocityTorque;
        float linearHertz;
        float linearDampingRatio;
        float maxSpringForce;
        float angularHertz;
        float angularDampingRatio;
        float maxSpringTorque;
        float motorLinearBiasRate;
        float motorLinearMassScale;
        float motorLinearImpulseScale;
        float motorAngularBiasRate;
        float motorAngularMassScale;
        float motorAngularImpulseScale;
        float parallelHertz;
        float parallelDampingRatio;
        float parallelMaxTorque;
        float parallelBiasRate;
        float parallelMassScale;
        float parallelImpulseScale;
        float weldLinearHertz;
        float weldLinearDampingRatio;
        float weldAngularHertz;
        float weldAngularDampingRatio;
        float weldLinearBiasRate;
        float weldLinearMassScale;
        float weldLinearImpulseScale;
        float weldAngularBiasRate;
        float weldAngularMassScale;
        float weldAngularImpulseScale;
        float sphericalLowerTwistImpulse;
        float sphericalUpperTwistImpulse;
        float sphericalSwingImpulse;
        float sphericalHertz;
        float sphericalDampingRatio;
        float sphericalMaxMotorTorque;
        float sphericalLowerTwistAngle;
        float sphericalUpperTwistAngle;
        float sphericalConeAngle;
        float sphericalSwingMass;
        float sphericalTwistMass;
        float sphericalSpringBiasRate;
        float sphericalSpringMassScale;
        float sphericalSpringImpulseScale;
        float revoluteSpringImpulse;
        float revoluteMotorImpulse;
        float revoluteLowerImpulse;
        float revoluteUpperImpulse;
        float revoluteHertz;
        float revoluteDampingRatio;
        float revoluteMaxSpringTorque = Float.MAX_VALUE;
        float revoluteMaxMotorTorque;
        float revoluteMotorSpeed;
        float revoluteTargetAngle;
        float revoluteLowerAngle;
        float revoluteUpperAngle;
        float revoluteDeltaAngle;
        float revoluteAxialMass;
        float revoluteSpringBiasRate;
        float revoluteSpringMassScale;
        float revoluteSpringImpulseScale;
        float prismaticSpringImpulse;
        float prismaticMotorImpulse;
        float prismaticLowerImpulse;
        float prismaticUpperImpulse;
        float prismaticHertz;
        float prismaticDampingRatio;
        float prismaticMaxMotorForce;
        float prismaticMotorSpeed;
        float prismaticTargetTranslation;
        float prismaticLowerTranslation;
        float prismaticUpperTranslation;
        float prismaticDeltaAngle;
        float prismaticSpringBiasRate;
        float prismaticSpringMassScale;
        float prismaticSpringImpulseScale;
        float wheelSpinImpulse;
        float wheelMaxSpinTorque;
        float wheelSpinSpeed;
        float wheelSuspensionSpringImpulse;
        float wheelLowerSuspensionImpulse;
        float wheelUpperSuspensionImpulse;
        float wheelLowerSuspensionLimit;
        float wheelUpperSuspensionLimit;
        float wheelSuspensionHertz;
        float wheelSuspensionDampingRatio;
        float wheelSteeringSpringImpulse;
        float wheelLowerSteeringImpulse;
        float wheelUpperSteeringImpulse;
        float wheelLowerSteeringLimit;
        float wheelUpperSteeringLimit;
        float wheelTargetSteeringAngle;
        float wheelMaxSteeringTorque;
        float wheelSteeringHertz;
        float wheelSteeringDampingRatio;
        float wheelSpinMass;
        float wheelSuspensionMass;
        float wheelSteeringMass;
        float wheelSuspensionBiasRate;
        float wheelSuspensionMassScale;
        float wheelSuspensionImpulseScale;
        float wheelSteeringBiasRate;
        float wheelSteeringMassScale;
        float wheelSteeringImpulseScale;
        boolean enableSpring;
        boolean enableLimit;
        boolean enableMotor;
        boolean fixedRotation;
        boolean sphericalEnableSpring;
        boolean sphericalEnableMotor;
        boolean sphericalEnableCone;
        boolean sphericalEnableTwist;
        boolean revoluteEnableSpring;
        boolean revoluteEnableMotor;
        boolean revoluteEnableLimit;
        boolean prismaticEnableSpring;
        boolean prismaticEnableLimit;
        boolean prismaticEnableMotor;
        boolean wheelEnableSpinMotor;
        boolean wheelEnableSuspensionSpring;
        boolean wheelEnableSuspensionLimit;
        boolean wheelEnableSteering;
        boolean wheelEnableSteeringLimit;
        boolean wheelEnableSteeringMotor;
        b3Transform localFrameA;
        b3Transform localFrameB;
        b3Transform motorFrameA;
        b3Transform motorFrameB;
        b3Transform weldFrameA;
        b3Transform weldFrameB;
        b3Transform sphericalFrameA;
        b3Transform sphericalFrameB;
        b3Transform revoluteFrameA;
        b3Transform revoluteFrameB;
        b3Transform prismaticFrameA;
        b3Transform prismaticFrameB;
        b3Transform wheelFrameA;
        b3Transform wheelFrameB;
        b3Matrix3 invIA;
        b3Matrix3 invIB;
        b3Matrix3 motorAngularMass;
        b3Matrix3 weldAngularMass;
        b3Matrix3 sphericalRotationMass;
        b3Matrix3 prismaticRotationMass;
        b3Vec2 parallelPerpImpulse;
        b3Vec2 revolutePerpImpulse;
        b3Vec2 prismaticPerpImpulse;
        b3Vec2 wheelLinearImpulse;
        b3Vec2 wheelAngularImpulse;
        b3Vec3 anchorA;
        b3Vec3 anchorB;
        b3Vec3 deltaCenter;
        b3Vec3 motorLinearVelocity;
        b3Vec3 motorAngularVelocity;
        b3Vec3 linearVelocityImpulse;
        b3Vec3 angularVelocityImpulse;
        b3Vec3 linearSpringImpulse;
        b3Vec3 angularSpringImpulse;
        b3Vec3 parallelPerpAxisX;
        b3Vec3 parallelPerpAxisY;
        b3Vec3 weldLinearImpulse;
        b3Vec3 weldAngularImpulse;
        b3Vec3 sphericalLinearImpulse;
        b3Vec3 sphericalSpringImpulse;
        b3Vec3 sphericalMotorImpulse;
        b3Vec3 sphericalMotorVelocity;
        b3Vec3 sphericalSwingAxis;
        b3Vec3 sphericalTwistJacobian;
        b3Vec3 revoluteLinearImpulse;
        b3Vec3 revoluteAxis;
        b3Vec3 revolutePerpAxisX;
        b3Vec3 revolutePerpAxisY;
        b3Vec3 prismaticAngularImpulse;
        b3Vec3 prismaticJointAxis;
        b3Vec3 prismaticPerpAxisY;
        b3Vec3 prismaticPerpAxisZ;
        b3Quat parallelQuatA;
        b3Quat parallelQuatB;
        b3Quat sphericalTarget;
    }

    private static final class SnapshotSensorSeed {
        TreeMap<Integer, Integer> hits = new TreeMap<>();
        final b3ShapeId shapeId;
        final TreeMap<Integer, Integer> previous;
        final TreeMap<Integer, Integer> current;

        SnapshotSensorSeed(b3ShapeId shapeId, TreeMap<Integer, Integer> previous,
                TreeMap<Integer, Integer> current) {
            this.shapeId = shapeId;
            this.previous = previous;
            this.current = current;
        }
    }

    private static final class SnapshotBroadPhaseSeed {
        final int[] graphBlocks = new int[B3_GRAPH_COLOR_COUNT - 1];
        b3HashSet pairSet;
        final b3DynamicTree[] trees = new b3DynamicTree[3];
        int[] moveArray = new int[0];
        int[] nameIds = new int[0];
        String[] names = new String[0];
        B3WorldPort.SnapshotIslandReplaySeed[] islands = new B3WorldPort.SnapshotIslandReplaySeed[0];
    }

    private static final class RegistrySeed {
        final int kind;
        final byte[] bytes;

        RegistrySeed(int kind, byte[] bytes) {
            this.kind = kind;
            this.bytes = bytes;
        }
    }

    private static final class RecordedOverlap {
        long shape;
        boolean result;
    }

    private static final class RecordedCast {
        long shape;
        b3Pos point;
        b3Vec3 normal;
        float fraction;
        long material;
        int triangle;
        int child;
        float result;
    }

    private static final class RecordedPlaneGroup {
        long shape;
        b3PlaneResult[] planes;
        boolean result;
    }

    private static boolean sameBodyHandle(long expected, b3BodyId actual) {
        return (int) (expected >>> 32) == actual.index1 && (int) (expected & 0xffff) == actual.generation;
    }

    private static boolean sameShapeHandle(long expected, b3ShapeId actual) {
        return (int) (expected >>> 32) == actual.index1 && (int) (expected & 0xffff) == actual.generation;
    }

    private static boolean sameJointHandle(long expected, b3JointId actual) {
        return (int) (expected >>> 32) == actual.index1 && (int) (expected & 0xffff) == actual.generation;
    }

    private static b3JointId replayJoint(b3WorldId world, long stored) {
        b3JointId actual = new b3JointId((int) (stored >>> 32), world.index1 - 1, (int) (stored & 0xffff));
        return b3Joint_IsValid(actual) ? actual : null;
    }

    private static b3QueryFilter readQueryFilter(WireReader r) {
        b3QueryFilter filter = b3DefaultQueryFilter();
        filter.categoryBits = r.u64();
        filter.maskBits = r.u64();
        return filter;
    }

    private static b3ShapeProxy readShapeProxy(WireReader r) {
        int count = r.i32();
        if (count < 0 || count > B3_MAX_SHAPE_CAST_POINTS) {
            r.ok = false;
            return new b3ShapeProxy();
        }
        b3Vec3[] points = new b3Vec3[count];
        for (int i = 0; i < count; ++i) {
            points[i] = r.vec3();
        }
        return new b3ShapeProxy(points, count, r.f32());
    }

    private static RecordedOverlap[] readOverlapTail(WireReader r) {
        int count = r.i32();
        if (count < 0 || count > 100000) {
            r.ok = false;
            return null;
        }
        RecordedOverlap[] hits = new RecordedOverlap[count];
        for (int i = 0; i < count; ++i) {
            RecordedOverlap h = new RecordedOverlap();
            h.shape = r.u64();
            h.result = r.bool();
            hits[i] = h;
        }
        return hits;
    }

    private static RecordedCast[] readCastTail(WireReader r) {
        int count = r.i32();
        if (count < 0 || count > 100000) {
            r.ok = false;
            return null;
        }
        RecordedCast[] hits = new RecordedCast[count];
        for (int i = 0; i < count; ++i) {
            RecordedCast h = new RecordedCast();
            h.shape = r.u64();
            h.point = new b3Pos(r.vec3());
            h.normal = r.vec3();
            h.fraction = r.f32();
            h.material = r.u64();
            h.triangle = r.i32();
            h.child = r.i32();
            h.result = r.f32();
            hits[i] = h;
        }
        return hits;
    }

    private static boolean sameFloat(float a, float b) {
        return Float.floatToRawIntBits(a) == Float.floatToRawIntBits(b);
    }

    private static boolean sameVec(b3Vec3 a, b3Vec3 b) {
        return sameFloat(a.x, b.x) && sameFloat(a.y, b.y) && sameFloat(a.z, b.z);
    }

    private static boolean samePosition(b3Pos a, b3Pos b) {
        return Float.floatToRawIntBits(a.x - b.x) == 0 && Float.floatToRawIntBits(a.y - b.y) == 0
                && Float.floatToRawIntBits(a.z - b.z) == 0;
    }

    private static boolean replayQueryOverlapAabb(WireReader r, b3WorldId world) {
        r.u32();
        b3AABB aabb = new b3AABB(r.vec3(), r.vec3());
        b3QueryFilter filter = readQueryFilter(r);
        RecordedOverlap[] hits = readOverlapTail(r);
        r.i32();
        r.i32();
        if (!r.ok || hits == null) {
            return false;
        }
        int[] cursor = { 0 };
        boolean[] same = { true };
        b3World_OverlapAABB(world, aabb, filter, (b3ShapeId id, Object context) -> {
            if (cursor[0] >= hits.length) {
                same[0] = false;
                return false;
            }
            RecordedOverlap h = hits[cursor[0]++];
            if (!sameShapeHandle(h.shape, id)) {
                same[0] = false;
            }
            return h.result;
        }, null);
        return same[0] && cursor[0] == hits.length;
    }

    private static boolean replayQueryOverlapShape(WireReader r, b3WorldId world) {
        r.u32();
        b3Pos origin = new b3Pos(r.vec3());
        b3ShapeProxy proxy = readShapeProxy(r);
        b3QueryFilter filter = readQueryFilter(r);
        RecordedOverlap[] hits = readOverlapTail(r);
        r.i32();
        r.i32();
        if (!r.ok || hits == null) {
            return false;
        }
        int[] cursor = { 0 };
        boolean[] same = { true };
        b3World_OverlapShape(world, origin, proxy, filter, (b3ShapeId id, Object context) -> {
            if (cursor[0] >= hits.length) {
                same[0] = false;
                return false;
            }
            RecordedOverlap h = hits[cursor[0]++];
            if (!sameShapeHandle(h.shape, id)) {
                same[0] = false;
            }
            return h.result;
        }, null);
        return same[0] && cursor[0] == hits.length;
    }

    private static boolean replayCastHits(RecordedCast[] hits,
            java.util.function.Function<b3CastResultFcn, b3TreeStats> query) {
        int[] cursor = { 0 };
        boolean[] same = { true };
        query.apply((b3ShapeId id, b3Pos point, b3Vec3 normal, float fraction, long material, int triangle,
                int child, Object context) -> {
            if (cursor[0] >= hits.length) {
                same[0] = false;
                return 0.0f;
            }
            RecordedCast h = hits[cursor[0]++];
            if (!sameShapeHandle(h.shape, id) || !samePosition(point, h.point) || !sameVec(normal, h.normal)
                    || !sameFloat(fraction, h.fraction) || material != h.material || triangle != h.triangle
                    || child != h.child) {
                same[0] = false;
            }
            return h.result;
        });
        return same[0] && cursor[0] == hits.length;
    }

    private static boolean replayQueryCastRay(WireReader r, b3WorldId world) {
        r.u32();
        b3Pos origin = new b3Pos(r.vec3());
        b3Vec3 translation = r.vec3();
        b3QueryFilter filter = readQueryFilter(r);
        RecordedCast[] hits = readCastTail(r);
        r.i32();
        r.i32();
        return r.ok && hits != null && replayCastHits(hits,
                (b3CastResultFcn callback) -> b3World_CastRay(world, origin, translation, filter, callback,
                        null));
    }

    private static boolean replayQueryCastShape(WireReader r, b3WorldId world) {
        r.u32();
        b3Pos origin = new b3Pos(r.vec3());
        b3ShapeProxy proxy = readShapeProxy(r);
        b3Vec3 translation = r.vec3();
        b3QueryFilter filter = readQueryFilter(r);
        RecordedCast[] hits = readCastTail(r);
        r.i32();
        r.i32();
        return r.ok && hits != null && replayCastHits(hits,
                (b3CastResultFcn callback) -> b3World_CastShape(world, origin, proxy, translation, filter,
                        callback, null));
    }

    private static boolean replayQueryCastRayClosest(WireReader r, b3WorldId world) {
        r.u32();
        b3Pos origin = new b3Pos(r.vec3());
        b3Vec3 translation = r.vec3();
        b3QueryFilter filter = readQueryFilter(r);
        long shape = r.u64();
        b3Pos point = new b3Pos(r.vec3());
        b3Vec3 normal = r.vec3();
        long material = r.u64();
        float fraction = r.f32();
        r.i32();
        r.i32();
        boolean hit = r.bool();
        if (!r.ok) {
            return false;
        }
        b3RayResult got = b3World_CastRayClosest(world, origin, translation, filter);
        return got.hit == hit && (!hit || sameShapeHandle(shape, got.shapeId)
                && samePosition(got.point, point) && sameVec(got.normal, normal)
                && sameFloat(got.fraction, fraction) && got.userMaterialId == material);
    }

    private static boolean replayQueryCastMover(WireReader r, b3WorldId world) {
        r.u32();
        b3Pos origin = new b3Pos(r.vec3());
        b3Capsule mover = new b3Capsule(r.vec3(), r.vec3(), r.f32());
        b3Vec3 translation = r.vec3();
        b3QueryFilter filter = readQueryFilter(r);
        RecordedOverlap[] hits = readOverlapTail(r);
        float fraction = r.f32();
        if (!r.ok || hits == null) {
            return false;
        }
        int[] cursor = { 0 };
        boolean[] same = { true };
        float got = b3World_CastMover(world, origin, mover, translation, filter,
                (b3ShapeId id, Object context) -> {
                    if (cursor[0] >= hits.length) {
                        same[0] = false;
                        return false;
                    }
                    RecordedOverlap h = hits[cursor[0]++];
                    if (!sameShapeHandle(h.shape, id)) {
                        same[0] = false;
                    }
                    return h.result;
                }, null);
        return same[0] && cursor[0] == hits.length && sameFloat(got, fraction);
    }

    private static boolean replayQueryCollideMover(WireReader r, b3WorldId world) {
        r.u32();
        b3Pos origin = new b3Pos(r.vec3());
        b3Capsule mover = new b3Capsule(r.vec3(), r.vec3(), r.f32());
        b3QueryFilter filter = readQueryFilter(r);
        int count = r.i32();
        if (count < 0 || count > 100000) {
            r.ok = false;
            return false;
        }
        RecordedPlaneGroup[] groups = new RecordedPlaneGroup[count];
        for (int i = 0; i < count; ++i) {
            RecordedPlaneGroup g = new RecordedPlaneGroup();
            g.shape = r.u64();
            int planeCount = r.i32();
            if (planeCount < 0 || planeCount > 64) {
                r.ok = false;
                return false;
            }
            g.planes = new b3PlaneResult[planeCount];
            for (int j = 0; j < planeCount; ++j) {
                b3PlaneResult p = new b3PlaneResult();
                p.plane = new b3Plane(r.vec3(), r.f32());
                p.point = r.vec3();
                if (isCurrentRecording(r.data)) {
                    p.triangleIndex = r.i32();
                    p.childIndex = r.i32();
                    p.materialIndex = r.i32();
                }
                g.planes[j] = p;
            }
            g.result = r.bool();
            groups[i] = g;
        }
        if (!r.ok) {
            return false;
        }
        int[] cursor = { 0 };
        boolean[] same = { true };
        b3World_CollideMover(world, origin, mover, filter,
                (b3ShapeId id, b3PlaneResult[] planes, int planeCount, Object context) -> {
                    if (cursor[0] >= groups.length) {
                        same[0] = false;
                        return true;
                    }
                    RecordedPlaneGroup g = groups[cursor[0]++];
                    if (!sameShapeHandle(g.shape, id) || planeCount != g.planes.length) {
                        same[0] = false;
                    }
                    int n = b3MinInt(planeCount, g.planes.length);
                    for (int i = 0; i < n; ++i) {
                        if (!sameVec(planes[i].plane.normal, g.planes[i].plane.normal)
                                || !sameFloat(planes[i].plane.offset, g.planes[i].plane.offset)
                                || !sameVec(planes[i].point, g.planes[i].point)
                                || isCurrentRecording(r.data)
                                        && (planes[i].triangleIndex != g.planes[i].triangleIndex
                                                || planes[i].childIndex != g.planes[i].childIndex
                                                || planes[i].materialIndex != g.planes[i].materialIndex)) {
                            same[0] = false;
                        }
                    }
                    return g.result;
                }, null);
        return same[0] && cursor[0] == groups.length;
    }

    private static void record(b3Recording recording, int opcode,
            java.util.function.Consumer<WireWriter> payload) {
        requireLive(recording);
        synchronized (recording) {
            WireWriter writer = new WireWriter(recording);
            writer.u8(opcode);
            int sizeOffset = recording.size;
            writer.u8(0);
            writer.u8(0);
            writer.u8(0);
            int start = recording.size;
            payload.accept(writer);
            int size = recording.size - start;
            if (size >= 1 << 24) {
                throw new IllegalStateException("record payload too large");
            }
            recording.data[sizeOffset] = (byte) size;
            recording.data[sizeOffset + 1] = (byte) (size >>> 8);
            recording.data[sizeOffset + 2] = (byte) (size >>> 16);
        }
    }

    static final class QueryCapture {
        final b3Recording owner;
        final b3Recording payload;
        final WireWriter writer;
        final long tagId;
        final String tagName;
        int countOffset = -1;
        int hitCount;

        QueryCapture(b3Recording owner, b3QueryFilter filter) {
            this.owner = owner;
            payload = new b3Recording(64);
            writer = new WireWriter(payload);
            tagId = filter.id;
            tagName = filter.name;
        }

        void reserveCount() {
            countOffset = payload.size;
            writer.u32(0);
        }

        void patchCount() {
            if (countOffset < 0) {
                throw new IllegalStateException("query has no hit count");
            }
            patchU32(payload.data, countOffset, hitCount);
        }
    }

    private static void commitQuery(QueryCapture q, int opcode) {
        byte[] payload = Arrays.copyOf(q.payload.data, q.payload.size);
        b3Free(q.payload.allocation, q.payload.data.length);
        q.payload.allocation = null;
        q.payload.data = null;
        synchronized (q.owner) {
            boolean tagged = q.tagId != 0 || q.tagName != null && !q.tagName.isEmpty();
            if (tagged) {
                long key = hashQueryTag(q.tagId, q.tagName);
                internQueryTag(q.owner, key, q.tagId, q.tagName);
                record(q.owner, 0xEF, (B3RecordingPort.WireWriter w) -> w.u64(key));
            }
            record(q.owner, opcode, (B3RecordingPort.WireWriter w) -> w.bytes(payload));
        }
    }

    static long hashQueryTag(long id, String name) {
        long hash = 0xcbf29ce484222325L;
        for (int i = 0; i < 8; ++i) {
            hash = (hash ^ ((id >>> (8 * i)) & 255L)) * 0x100000001b3L;
        }
        if (name != null) {
            for (byte value : name.getBytes(StandardCharsets.UTF_8)) {
                hash = (hash ^ (value & 255L)) * 0x100000001b3L;
            }
        }
        return hash != 0 ? hash : 1;
    }

    private static void internQueryTag(b3Recording recording, long key, long id, String name) {
        if (recording.tagKeys.contains(key)) {
            return;
        }
        byte[] bytes = name == null ? new byte[0] : name.getBytes(StandardCharsets.UTF_8);
        if (bytes.length > 18) {
            bytes = Arrays.copyOf(bytes, 18);
        }
        recording.tagKeys.add(key);
        recording.tagIds.add(id);
        recording.tagNames.add(bytes);
    }

    private static final class WireWriter {
        final b3Recording recording;

        WireWriter(b3Recording recording) {
            this.recording = recording;
        }

        void ensure(int count) {
            int required = recording.size + count;
            if (required <= recording.data.length) {
                return;
            }
            int capacity = recording.data.length * 2;
            if (capacity < required + 64) {
                capacity = required + 64;
            }
            byte[] grown = Arrays.copyOf(recording.data, capacity);
            b3Free(recording.allocation, recording.data.length);
            recording.allocation = b3Alloc(capacity);
            recording.data = grown;
        }

        void u8(int value) {
            ensure(1);
            recording.data[recording.size++] = (byte) value;
        }

        void u16(int value) {
            u8(value);
            u8(value >>> 8);
        }

        void u32(int value) {
            ensure(4);
            u8(value);
            u8(value >>> 8);
            u8(value >>> 16);
            u8(value >>> 24);
        }

        void u64(long value) {
            ensure(8);
            for (int i = 0; i < 8; ++i) {
                u8((int) (value >>> (8 * i)));
            }
        }

        void f32(float value) {
            u32(Float.floatToRawIntBits(value));
        }

        void vec3(b3Vec3 value) {
            f32(value.x);
            f32(value.y);
            f32(value.z);
        }

        void bytes(byte[] value) {
            ensure(value.length);
            System.arraycopy(value, 0, recording.data, recording.size, value.length);
            recording.size += value.length;
        }

        void bool(boolean value) {
            u8(value ? 1 : 0);
        }

        void string(String value) {
            if (value == null) {
                u16(0xffff);
                return;
            }
            byte[] bytes = value.getBytes(StandardCharsets.UTF_8);
            int count = Math.min(bytes.length, 65534);
            u16(count);
            ensure(count);
            System.arraycopy(bytes, 0, recording.data, recording.size, count);
            recording.size += count;
        }

        void quat(b3Quat value) {
            vec3(value.v);
            f32(value.s);
        }

        void transform(b3Transform value) {
            vec3(value.p);
            quat(value.q);
        }

        void matrix3(b3Matrix3 value) {
            vec3(value.cx);
            vec3(value.cy);
            vec3(value.cz);
        }

        void massData(b3MassData value) {
            f32(value.mass);
            vec3(value.center);
            matrix3(value.inertia);
        }

        void locks(b3MotionLocks value) {
            bool(value.linearX);
            bool(value.linearY);
            bool(value.linearZ);
            bool(value.angularX);
            bool(value.angularY);
            bool(value.angularZ);
        }

        void material(b3SurfaceMaterial value) {
            f32(value.friction);
            f32(value.restitution);
            f32(value.rollingResistance);
            vec3(value.tangentVelocity);
            u64(value.userMaterialId);
            u32(value.customColor);
        }

        void filter(b3Filter value) {
            u64(value.categoryBits);
            u64(value.maskBits);
            u32(value.groupIndex);
        }

        void queryFilter(b3QueryFilter value) {
            u64(value.categoryBits);
            u64(value.maskBits);
        }

        void shapeProxy(b3ShapeProxy value) {
            int count = b3ClampInt(value.count, 0, B3_MAX_SHAPE_CAST_POINTS);
            u32(count);
            for (int i = 0; i < count; ++i) {
                vec3(value.points[i]);
            }
            f32(value.radius);
        }

        void explosionDef(b3ExplosionDef value) {
            u64(value.maskBits);
            vec3(value.position);
            f32(value.radius);
            f32(value.falloff);
            f32(value.impulsePerArea);
        }

        void bodyDef(b3BodyDef value) {
            u32(value.type);
            vec3(value.position);
            quat(value.rotation);
            vec3(value.linearVelocity);
            vec3(value.fixedRotation ? new b3Vec3() : value.angularVelocity);
            f32(value.linearDamping);
            f32(value.angularDamping);
            f32(value.gravityScale);
            f32(value.sleepThreshold);
            if (isCurrentRecording(recording.data)) {
                f32(value.safetyFactor);
            }
            string(value.name);
            u64(0);
            if (recording.revised) {
                bool(value.fixedRotation || value.motionLocks.angularX);
            } else {
                bool(value.motionLocks.linearX);
                bool(value.motionLocks.linearY);
                bool(value.motionLocks.linearZ);
                bool(value.fixedRotation || value.motionLocks.angularX);
                bool(value.fixedRotation || value.motionLocks.angularY);
                bool(value.fixedRotation || value.motionLocks.angularZ);
            }
            bool(value.enableSleep);
            bool(value.isAwake);
            bool(value.isBullet);
            bool(value.isEnabled);
            bool(value.allowFastRotation);
            bool(value.enableContactRecycling);
        }

        void shapeDef(b3ShapeDef value) {
            string(value.name);
            u64(0);
            int materialCount = value.materials == null ? 0 : value.materialCount;
            u32(materialCount);
            for (int i = 0; i < materialCount; ++i) {
                material(value.materials[i]);
            }
            material(value.baseMaterial);
            f32(value.density);
            f32(value.explosionScale);
            u64(value.filter.categoryBits);
            u64(value.filter.maskBits);
            u32(value.filter.groupIndex);
            bool(value.enableCustomFiltering);
            bool(value.isSensor);
            bool(value.enableSensorEvents);
            bool(value.enableContactEvents);
            bool(value.enableHitEvents);
            bool(value.enablePreSolveEvents);
            bool(value.invokeContactCreation);
            bool(value.updateBodyMass);
            bool(value.enableSpeculativeContact);
        }

        void jointDef(b3JointDef value) {
            u64(0);
            u64(b3StoreBodyId(value.bodyIdA));
            u64(b3StoreBodyId(value.bodyIdB));
            transform(value.localFrameA);
            transform(value.localFrameB);
            f32(value.forceThreshold);
            f32(value.torqueThreshold);
            f32(value.constraintHertz);
            f32(value.constraintDampingRatio);
            f32(value.drawScale);
            bool(value.collideConnected);
        }

        void parallelJointDef(b3ParallelJointDef value) {
            jointDef(value.base);
            f32(value.hertz);
            f32(value.dampingRatio);
            f32(value.maxTorque);
        }

        void distanceJointDef(b3DistanceJointDef value) {
            jointDef(value.base);
            f32(value.length);
            bool(value.enableSpring);
            f32(value.lowerSpringForce);
            f32(value.upperSpringForce);
            f32(value.hertz);
            f32(value.dampingRatio);
            bool(value.enableLimit);
            f32(value.minLength);
            f32(value.maxLength);
            bool(value.enableMotor);
            f32(value.maxMotorForce);
            f32(value.motorSpeed);
        }

        void motorJointDef(b3MotorJointDef value) {
            jointDef(value.base);
            vec3(value.linearVelocity);
            f32(value.maxVelocityForce);
            vec3(value.angularVelocity);
            f32(value.maxVelocityTorque);
            f32(value.linearHertz);
            f32(value.linearDampingRatio);
            f32(value.maxSpringForce);
            f32(value.angularHertz);
            f32(value.angularDampingRatio);
            f32(value.maxSpringTorque);
        }

        void prismaticJointDef(b3PrismaticJointDef value) {
            jointDef(value.base);
            bool(value.enableSpring);
            f32(value.hertz);
            f32(value.dampingRatio);
            f32(value.targetTranslation);
            bool(value.enableLimit);
            f32(value.lowerTranslation);
            f32(value.upperTranslation);
            bool(value.enableMotor);
            f32(value.maxMotorForce);
            f32(value.motorSpeed);
        }

        void revoluteJointDef(b3RevoluteJointDef value) {
            jointDef(value.base);
            f32(value.targetAngle);
            bool(value.enableSpring);
            f32(value.hertz);
            f32(value.dampingRatio);
            if (recording.revised) {
                f32(value.maxSpringTorque);
            }
            bool(value.enableLimit);
            f32(value.lowerAngle);
            f32(value.upperAngle);
            bool(value.enableMotor);
            f32(value.maxMotorTorque);
            f32(value.motorSpeed);
        }

        void sphericalJointDef(b3SphericalJointDef value) {
            jointDef(value.base);
            bool(value.enableSpring);
            f32(value.hertz);
            f32(value.dampingRatio);
            quat(value.targetRotation);
            bool(value.enableConeLimit);
            f32(value.coneAngle);
            bool(value.enableTwistLimit);
            f32(value.lowerTwistAngle);
            f32(value.upperTwistAngle);
            bool(value.enableMotor);
            f32(value.maxMotorTorque);
            vec3(value.motorVelocity);
        }

        void weldJointDef(b3WeldJointDef value) {
            jointDef(value.base);
            f32(value.linearHertz);
            f32(value.angularHertz);
            f32(value.linearDampingRatio);
            f32(value.angularDampingRatio);
        }

        void wheelJointDef(b3WheelJointDef value) {
            jointDef(value.base);
            bool(value.enableSuspensionSpring);
            f32(value.suspensionHertz);
            f32(value.suspensionDampingRatio);
            bool(value.enableSuspensionLimit);
            f32(value.lowerSuspensionLimit);
            f32(value.upperSuspensionLimit);
            bool(value.enableSpinMotor);
            f32(value.maxSpinTorque);
            f32(value.spinSpeed);
            bool(value.enableSteering);
            f32(value.steeringHertz);
            f32(value.steeringDampingRatio);
            f32(value.targetSteeringAngle);
            f32(value.maxSteeringTorque);
            bool(value.enableSteeringLimit);
            f32(value.lowerSteeringLimit);
            f32(value.upperSteeringLimit);
        }
    }

    static final class WireReader {
        final byte[] data;
        final int limit;
        int cursor;
        boolean ok = true;

        WireReader(byte[] data, int cursor, int limit) {
            this.data = data;
            this.cursor = cursor;
            this.limit = limit;
        }

        int u8() {
            if (cursor >= limit) {
                ok = false;
                return 0;
            }
            return data[cursor++] & 255;
        }

        int u16() {
            return u8() | u8() << 8;
        }

        int u24() {
            return u16() | u8() << 16;
        }

        int u32() {
            return u16() | u16() << 16;
        }

        int i32() {
            return u32();
        }

        long u64() {
            return (u32() & 0xffffffffL) | (long) u32() << 32;
        }

        float f32() {
            return Float.intBitsToFloat(u32());
        }

        boolean bool() {
            return u8() != 0;
        }

        b3Vec3 vec3() {
            return new b3Vec3(f32(), f32(), f32());
        }

        b3Quat quat() {
            return new b3Quat(vec3(), f32());
        }

        b3Transform transform() {
            return new b3Transform(vec3(), quat());
        }

        b3Matrix3 matrix3() {
            return new b3Matrix3(vec3(), vec3(), vec3());
        }

        b3MassData massData() {
            b3MassData value = new b3MassData();
            value.mass = f32();
            value.center = vec3();
            value.inertia = matrix3();
            return value;
        }

        b3MotionLocks locks() {
            b3MotionLocks value = new b3MotionLocks();
            value.linearX = bool();
            value.linearY = bool();
            value.linearZ = bool();
            value.angularX = bool();
            value.angularY = bool();
            value.angularZ = bool();
            return value;
        }

        String string() {
            int count = u16();
            if (count == 0xffff) {
                return null;
            }
            if (count < 0 || cursor + count > limit) {
                ok = false;
                return null;
            }
            String value = new String(data, cursor, count, StandardCharsets.UTF_8);
            cursor += count;
            return value;
        }

        b3SurfaceMaterial material() {
            b3SurfaceMaterial value = new b3SurfaceMaterial();
            value.friction = f32();
            value.restitution = f32();
            value.rollingResistance = f32();
            value.tangentVelocity = vec3();
            value.userMaterialId = u64();
            value.customColor = u32();
            return value;
        }

        b3Filter filter() {
            b3Filter value = new b3Filter();
            value.categoryBits = u64();
            value.maskBits = u64();
            value.groupIndex = i32();
            return value;
        }

        b3BodyDef bodyDef() {
            b3BodyDef value = b3DefaultBodyDef();
            value.type = i32();
            value.position = new b3Pos(vec3());
            value.rotation = quat();
            value.linearVelocity = vec3();
            value.angularVelocity = vec3();
            value.linearDamping = f32();
            value.angularDamping = f32();
            value.gravityScale = f32();
            value.sleepThreshold = f32();
            if (isCurrentRecording(data)) {
                value.safetyFactor = f32();
            }
            value.name = string();
            u64();
            if (isRevisedRecording(data)) {
                value.fixedRotation = bool();
            } else {
                value.motionLocks.linearX = bool();
                value.motionLocks.linearY = bool();
                value.motionLocks.linearZ = bool();
                value.motionLocks.angularX = bool();
                value.motionLocks.angularY = bool();
                value.motionLocks.angularZ = bool();
            }
            value.enableSleep = bool();
            value.isAwake = bool();
            value.isBullet = bool();
            value.isEnabled = bool();
            value.allowFastRotation = bool();
            value.enableContactRecycling = bool();
            return value;
        }

        b3ShapeDef shapeDef() {
            b3ShapeDef value = b3DefaultShapeDef();
            value.name = string();
            u64();
            int count = i32();
            if (count < 0 || count > 1024) {
                ok = false;
                return value;
            }
            if (count > 0) {
                value.materials = new b3SurfaceMaterial[count];
                value.materialCount = count;
                for (int i = 0; i < count; ++i) {
                    value.materials[i] = material();
                }
            }
            value.baseMaterial = material();
            value.density = f32();
            value.explosionScale = f32();
            value.filter.categoryBits = u64();
            value.filter.maskBits = u64();
            value.filter.groupIndex = i32();
            value.enableCustomFiltering = bool();
            value.isSensor = bool();
            value.enableSensorEvents = bool();
            value.enableContactEvents = bool();
            value.enableHitEvents = bool();
            value.enablePreSolveEvents = bool();
            value.invokeContactCreation = bool();
            value.updateBodyMass = bool();
            value.enableSpeculativeContact = bool();
            return value;
        }

        b3JointDef jointDef(HashMap<Long, b3BodyId> bodies) {
            b3JointDef value = new b3JointDef();
            u64();
            value.bodyIdA = bodies.get(handleKey(u64()));
            value.bodyIdB = bodies.get(handleKey(u64()));
            value.localFrameA = transform();
            value.localFrameB = transform();
            value.forceThreshold = f32();
            value.torqueThreshold = f32();
            value.constraintHertz = f32();
            value.constraintDampingRatio = f32();
            value.drawScale = f32();
            value.collideConnected = bool();
            if (value.bodyIdA == null || value.bodyIdB == null) {
                ok = false;
            }
            return value;
        }

        b3ParallelJointDef parallelJointDef(HashMap<Long, b3BodyId> bodies) {
            b3ParallelJointDef value = b3DefaultParallelJointDef();
            value.base = jointDef(bodies);
            value.hertz = f32();
            value.dampingRatio = f32();
            value.maxTorque = f32();
            return value;
        }

        b3DistanceJointDef distanceJointDef(HashMap<Long, b3BodyId> bodies) {
            b3DistanceJointDef value = b3DefaultDistanceJointDef();
            value.base = jointDef(bodies);
            value.length = f32();
            value.enableSpring = bool();
            value.lowerSpringForce = f32();
            value.upperSpringForce = f32();
            value.hertz = f32();
            value.dampingRatio = f32();
            value.enableLimit = bool();
            value.minLength = f32();
            value.maxLength = f32();
            value.enableMotor = bool();
            value.maxMotorForce = f32();
            value.motorSpeed = f32();
            return value;
        }

        b3FilterJointDef filterJointDef(HashMap<Long, b3BodyId> bodies) {
            b3FilterJointDef value = b3DefaultFilterJointDef();
            value.base = jointDef(bodies);
            return value;
        }

        b3MotorJointDef motorJointDef(HashMap<Long, b3BodyId> bodies) {
            b3MotorJointDef value = b3DefaultMotorJointDef();
            value.base = jointDef(bodies);
            value.linearVelocity = vec3();
            value.maxVelocityForce = f32();
            value.angularVelocity = vec3();
            value.maxVelocityTorque = f32();
            value.linearHertz = f32();
            value.linearDampingRatio = f32();
            value.maxSpringForce = f32();
            value.angularHertz = f32();
            value.angularDampingRatio = f32();
            value.maxSpringTorque = f32();
            return value;
        }

        b3PrismaticJointDef prismaticJointDef(HashMap<Long, b3BodyId> bodies) {
            b3PrismaticJointDef value = b3DefaultPrismaticJointDef();
            value.base = jointDef(bodies);
            value.enableSpring = bool();
            value.hertz = f32();
            value.dampingRatio = f32();
            value.targetTranslation = f32();
            value.enableLimit = bool();
            value.lowerTranslation = f32();
            value.upperTranslation = f32();
            value.enableMotor = bool();
            value.maxMotorForce = f32();
            value.motorSpeed = f32();
            return value;
        }

        b3RevoluteJointDef revoluteJointDef(HashMap<Long, b3BodyId> bodies) {
            b3RevoluteJointDef value = b3DefaultRevoluteJointDef();
            value.base = jointDef(bodies);
            value.targetAngle = f32();
            value.enableSpring = bool();
            value.hertz = f32();
            value.dampingRatio = f32();
            if (isRevisedRecording(data)) {
                value.maxSpringTorque = f32();
            }
            value.enableLimit = bool();
            value.lowerAngle = f32();
            value.upperAngle = f32();
            value.enableMotor = bool();
            value.maxMotorTorque = f32();
            value.motorSpeed = f32();
            return value;
        }

        b3SphericalJointDef sphericalJointDef(HashMap<Long, b3BodyId> bodies) {
            b3SphericalJointDef value = b3DefaultSphericalJointDef();
            value.base = jointDef(bodies);
            value.enableSpring = bool();
            value.hertz = f32();
            value.dampingRatio = f32();
            value.targetRotation = quat();
            value.enableConeLimit = bool();
            value.coneAngle = f32();
            value.enableTwistLimit = bool();
            value.lowerTwistAngle = f32();
            value.upperTwistAngle = f32();
            value.enableMotor = bool();
            value.maxMotorTorque = f32();
            value.motorVelocity = vec3();
            return value;
        }

        b3WeldJointDef weldJointDef(HashMap<Long, b3BodyId> bodies) {
            b3WeldJointDef value = b3DefaultWeldJointDef();
            value.base = jointDef(bodies);
            value.linearHertz = f32();
            value.angularHertz = f32();
            value.linearDampingRatio = f32();
            value.angularDampingRatio = f32();
            return value;
        }

        b3WheelJointDef wheelJointDef(HashMap<Long, b3BodyId> bodies) {
            b3WheelJointDef value = b3DefaultWheelJointDef();
            value.base = jointDef(bodies);
            value.enableSuspensionSpring = bool();
            value.suspensionHertz = f32();
            value.suspensionDampingRatio = f32();
            value.enableSuspensionLimit = bool();
            value.lowerSuspensionLimit = f32();
            value.upperSuspensionLimit = f32();
            value.enableSpinMotor = bool();
            value.maxSpinTorque = f32();
            value.spinSpeed = f32();
            value.enableSteering = bool();
            value.steeringHertz = f32();
            value.steeringDampingRatio = f32();
            value.targetSteeringAngle = f32();
            value.maxSteeringTorque = f32();
            value.enableSteeringLimit = bool();
            value.lowerSteeringLimit = f32();
            value.upperSteeringLimit = f32();
            return value;
        }
    }

    private static void patchU32(byte[] data, int offset, int value) {
        for (int i = 0; i < 4; ++i) {
            data[offset + i] = (byte) (value >>> (8 * i));
        }
    }

    private static void patchU64(byte[] data, int offset, long value) {
        for (int i = 0; i < 8; ++i) {
            data[offset + i] = (byte) (value >>> (8 * i));
        }
    }

    private static int readU32(byte[] data, int offset) {
        return (data[offset] & 0xff) | (data[offset + 1] & 0xff) << 8
                | (data[offset + 2] & 0xff) << 16 | (data[offset + 3] & 0xff) << 24;
    }

    private static void requireLive(b3Recording recording) {
        if (recording == null || recording.destroyed) {
            throw new IllegalStateException("recording is null or destroyed");
        }
    }

    private static void clearRegistry(b3Recording recording) {
        for (int i = 0; i < recording.registryAllocations.size(); ++i) {
            b3Free(recording.registryAllocations.get(i), recording.registryBytes.get(i).length);
        }
        recording.registryKinds.clear();
        recording.registryHashes.clear();
        recording.registryBytes.clear();
        recording.registryAllocations.clear();
        recording.registryHashNext.clear();
        recording.registryDedupMap.clear();
        recording.tagKeys.clear();
        recording.tagIds.clear();
        recording.tagNames.clear();
    }
}
