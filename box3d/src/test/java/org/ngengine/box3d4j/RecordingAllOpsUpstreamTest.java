package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.b3Body_ApplyAngularImpulse;
import static org.ngengine.box3d4j.B3.b3Body_ApplyForce;
import static org.ngengine.box3d4j.B3.b3Body_ApplyForceToCenter;
import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulse;
import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulseToCenter;
import static org.ngengine.box3d4j.B3.b3Body_ApplyMassFromShapes;
import static org.ngengine.box3d4j.B3.b3Body_ApplyTorque;
import static org.ngengine.box3d4j.B3.b3Body_Disable;
import static org.ngengine.box3d4j.B3.b3Body_Enable;
import static org.ngengine.box3d4j.B3.b3Body_EnableContactRecycling;
import static org.ngengine.box3d4j.B3.b3Body_EnableHitEvents;
import static org.ngengine.box3d4j.B3.b3Body_EnableSleep;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetSafetyFactor;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularDamping;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetBullet;
import static org.ngengine.box3d4j.B3.b3Body_SetFixedRotation;
import static org.ngengine.box3d4j.B3.b3Body_SetGravityScale;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearDamping;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3Body_SetName;
import static org.ngengine.box3d4j.B3.b3Body_SetSafetyFactor;
import static org.ngengine.box3d4j.B3.b3Body_SetSleepThreshold;
import static org.ngengine.box3d4j.B3.b3Body_SetTargetTransform;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3Body_SetType;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateFilterJoint;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateMotionLockJoint;
import static org.ngengine.box3d4j.B3.b3CreateMotorJoint;
import static org.ngengine.box3d4j.B3.b3CreateMoverJoint;
import static org.ngengine.box3d4j.B3.b3CreateParallelJoint;
import static org.ngengine.box3d4j.B3.b3CreatePogoJoint;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRecording;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateTransformedHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWheelJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDebugDraw;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultExplosionDef;
import static org.ngengine.box3d4j.B3.b3DefaultFilter;
import static org.ngengine.box3d4j.B3.b3DefaultFilterJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotionLockJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotorJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultMoverJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultParallelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPogoJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWheelJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyRecording;
import static org.ngengine.box3d4j.B3.b3DestroyShape;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetLength;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetLengthRange;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetSpringForceRange;
import static org.ngengine.box3d4j.B3.b3DistanceJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3Joint_IsValid;
import static org.ngengine.box3d4j.B3.b3Joint_SetCollideConnected;
import static org.ngengine.box3d4j.B3.b3Joint_SetConstraintTuning;
import static org.ngengine.box3d4j.B3.b3Joint_SetForceThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_SetLocalFrameA;
import static org.ngengine.box3d4j.B3.b3Joint_SetLocalFrameB;
import static org.ngengine.box3d4j.B3.b3Joint_SetTorqueThreshold;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3LoadRecordingFromFile;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Mat3_identity;
import static org.ngengine.box3d4j.B3.b3MotionLockJoint_EnableAngularLock;
import static org.ngengine.box3d4j.B3.b3MotionLockJoint_EnableLinearLock;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetAngularDampingRatio;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetAngularHertz;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetLinearDampingRatio;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetLinearHertz;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxSpringForce;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxSpringTorque;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxVelocityForce;
import static org.ngengine.box3d4j.B3.b3MotorJoint_SetMaxVelocityTorque;
import static org.ngengine.box3d4j.B3.b3MoverJoint_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3MoverJoint_SetMaxVelocityForce;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_SetMaxTorque;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3ParallelJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3PogoJoint_GetCurrentSpeed;
import static org.ngengine.box3d4j.B3.b3PogoJoint_GetImpulse;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetMaxCompressionForce;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetMaxTensionForce;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetNormal;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetRestLength;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3PogoJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetLimits;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetMaxMotorForce;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetTargetTranslation;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Create;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Destroy;
import static org.ngengine.box3d4j.B3.b3RecPlayer_DrawFrameQueries;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetFrame;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetInfo;
import static org.ngengine.box3d4j.B3.b3RecPlayer_GetWorldId;
import static org.ngengine.box3d4j.B3.b3RecPlayer_HasDiverged;
import static org.ngengine.box3d4j.B3.b3RecPlayer_IsAtEnd;
import static org.ngengine.box3d4j.B3.b3RecPlayer_Restart;
import static org.ngengine.box3d4j.B3.b3RecPlayer_StepFrame;
import static org.ngengine.box3d4j.B3.b3Recording_GetData;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableLimit;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetLimits;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMaxSpringTorque;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetTargetAngle;
import static org.ngengine.box3d4j.B3.b3SaveRecordingToFile;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyBuoyancy;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyWind;
import static org.ngengine.box3d4j.B3.b3Shape_EnableContactEvents;
import static org.ngengine.box3d4j.B3.b3Shape_EnableHitEvents;
import static org.ngengine.box3d4j.B3.b3Shape_EnablePreSolveEvents;
import static org.ngengine.box3d4j.B3.b3Shape_EnableSensorEvents;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3Shape_SetCapsule;
import static org.ngengine.box3d4j.B3.b3Shape_SetDensity;
import static org.ngengine.box3d4j.B3.b3Shape_SetFilter;
import static org.ngengine.box3d4j.B3.b3Shape_SetFriction;
import static org.ngengine.box3d4j.B3.b3Shape_SetHull;
import static org.ngengine.box3d4j.B3.b3Shape_SetMesh;
import static org.ngengine.box3d4j.B3.b3Shape_SetMeshMaterial;
import static org.ngengine.box3d4j.B3.b3Shape_SetName;
import static org.ngengine.box3d4j.B3.b3Shape_SetRestitution;
import static org.ngengine.box3d4j.B3.b3Shape_SetSphere;
import static org.ngengine.box3d4j.B3.b3Shape_SetSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableMotor;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableSpring;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_EnableTwistLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetConeLimit;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMaxMotorTorque;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetMotorVelocity;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringDampingRatio;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetSpringHertz;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetTargetRotation;
import static org.ngengine.box3d4j.B3.b3SphericalJoint_SetTwistLimits;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3ValidateReplay;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetAngularDampingRatio;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetAngularHertz;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetLinearDampingRatio;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetLinearHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSpinMotor;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSteering;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSteeringLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSuspension;
import static org.ngengine.box3d4j.B3.b3WheelJoint_EnableSuspensionLimit;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetMaxSpinTorque;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetMaxSteeringTorque;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSpinMotorSpeed;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSteeringDampingRatio;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSteeringHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSteeringLimits;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSuspensionDampingRatio;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSuspensionHertz;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetSuspensionLimits;
import static org.ngengine.box3d4j.B3.b3WheelJoint_SetTargetSteeringAngle;
import static org.ngengine.box3d4j.B3.b3World_CastMover;
import static org.ngengine.box3d4j.B3.b3World_CastRay;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3World_CollideMover;
import static org.ngengine.box3d4j.B3.b3World_EnableContinuous;
import static org.ngengine.box3d4j.B3.b3World_EnableRestitutionPropagation;
import static org.ngengine.box3d4j.B3.b3World_EnableSleeping;
import static org.ngengine.box3d4j.B3.b3World_EnableSpeculative;
import static org.ngengine.box3d4j.B3.b3World_EnableWarmStarting;
import static org.ngengine.box3d4j.B3.b3World_Explode;
import static org.ngengine.box3d4j.B3.b3World_IsValid;
import static org.ngengine.box3d4j.B3.b3World_OverlapAABB;
import static org.ngengine.box3d4j.B3.b3World_OverlapShape;
import static org.ngengine.box3d4j.B3.b3World_RebuildStaticTree;
import static org.ngengine.box3d4j.B3.b3World_SetContactRecycleDistance;
import static org.ngengine.box3d4j.B3.b3World_SetContactTuning;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3World_SetHitEventThreshold;
import static org.ngengine.box3d4j.B3.b3World_SetIsotropicInertiaTolerance;
import static org.ngengine.box3d4j.B3.b3World_SetMaximumLinearSpeed;
import static org.ngengine.box3d4j.B3.b3World_SetRestitutionIterations;
import static org.ngengine.box3d4j.B3.b3World_SetRestitutionThreshold;
import static org.ngengine.box3d4j.B3.b3World_StartRecording;
import static org.ngengine.box3d4j.B3.b3World_Step;
import static org.ngengine.box3d4j.B3.b3World_StopRecording;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;
import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

/**
 * Direct one-to-one scenario port of upstream RecordingTest / AllOps.
 */
final class RecordingAllOpsParityTest {
    @Test
    void allRecordedOperationsRoundTripThroughValidatorFileAndPlayer() throws Exception {
        b3Recording recording = b3CreateRecording(0);
        b3Recording loaded = null;
        b3RecPlayer player = null;
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.workerCount = 1;
        b3WorldId world = b3CreateWorld(worldDef);
        int nativeWorldIndex = world.index1;
        int nativeWorldGeneration = world.generation;
        assertTrue(b3World_IsValid(world));

        b3HullData customHull = null;
        b3MeshData meshData = null;
        b3MeshData swapMeshData = null;
        b3MeshData compoundMeshData = null;
        b3HeightFieldData heightField = null;
        b3CompoundData compound = null;
        Path file = new File(".").getCanonicalFile().toPath()
                .resolve("build/parity/all-ops-java.b3r");
        Files.createDirectories(file.getParent());
        try {
            b3World_StartRecording(world, recording);

            b3BodyDef groundDef = b3DefaultBodyDef();
            groundDef.type = b3_staticBody;
            b3BodyId ground = b3CreateBody(world, groundDef);
            assertTrue(b3Body_IsValid(ground));
            b3ShapeId groundShape = b3CreateHullShape(ground, b3DefaultShapeDef(),
                    b3MakeBoxHull(50.0f, 1.0f, 50.0f).base);
            assertTrue(b3Shape_IsValid(groundShape));

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(0.0f, 5.0f, 0.0f);
            bodyDef.name = "testBodyWithVeryLongNameThatIsAVeryLongNameLength";
            b3BodyId body = b3CreateBody(world, bodyDef);
            assertTrue(b3Body_IsValid(body));
            b3ShapeDef sphereShapeDef = b3DefaultShapeDef();
            sphereShapeDef.density = 1.0f;
            sphereShapeDef.name = "sphereNameThatExceedsTheLimit";
            b3ShapeId sphereShape = b3CreateSphereShape(body, sphereShapeDef,
                    new b3Sphere(new b3Vec3(), 0.5f));
            assertTrue(b3Shape_IsValid(sphereShape));

            b3BodyDef capsuleBodyDef = b3DefaultBodyDef();
            capsuleBodyDef.type = b3_dynamicBody;
            capsuleBodyDef.position = new b3Pos(3.0f, 5.0f, 0.0f);
            b3BodyId capsuleBody = b3CreateBody(world, capsuleBodyDef);
            b3ShapeDef capsuleShapeDef = b3DefaultShapeDef();
            capsuleShapeDef.density = 1.0f;
            b3ShapeId capsuleShape = b3CreateCapsuleShape(capsuleBody, capsuleShapeDef,
                    new b3Capsule(new b3Vec3(0.0f, -0.4f, 0.0f),
                            new b3Vec3(0.0f, 0.4f, 0.0f), 0.25f));
            assertTrue(b3Shape_IsValid(capsuleShape));

            b3Vec3[] hullPoints = {
                    new b3Vec3(-0.5f, -0.5f, -0.5f), new b3Vec3(0.5f, -0.5f, -0.5f),
                    new b3Vec3(0.5f, 0.5f, -0.5f), new b3Vec3(-0.5f, 0.5f, -0.5f),
                    new b3Vec3(-0.5f, -0.5f, 0.5f), new b3Vec3(0.5f, -0.5f, 0.5f),
                    new b3Vec3(0.5f, 0.5f, 0.5f), new b3Vec3(-0.5f, 0.5f, 0.5f)
            };
            customHull = b3CreateHull(hullPoints, hullPoints.length, hullPoints.length);
            assertNotNull(customHull);
            b3BodyId hullBody = dynamicBody(world, -3.0f, 5.0f, 0.0f);
            b3ShapeDef hullShapeDef = b3DefaultShapeDef();
            hullShapeDef.density = 1.0f;
            assertTrue(b3Shape_IsValid(b3CreateHullShape(hullBody, hullShapeDef, customHull)));

            b3BodyId boxBody = dynamicBody(world, 6.0f, 5.0f, 0.0f);
            b3ShapeDef boxShapeDef = b3DefaultShapeDef();
            boxShapeDef.density = 2.0f;
            b3ShapeId boxShape = b3CreateHullShape(boxBody, boxShapeDef,
                    b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
            assertTrue(b3Shape_IsValid(boxShape));

            b3BodyId transformedBody = dynamicBody(world, 12.0f, 5.0f, 0.0f);
            b3ShapeDef transformedShapeDef = b3DefaultShapeDef();
            transformedShapeDef.density = 1.0f;
            b3Transform hullTransform = new b3Transform(
                    new b3Vec3(0.1f, 0.2f, -0.1f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.4f));
            assertTrue(b3Shape_IsValid(b3CreateTransformedHullShape(
                    transformedBody, transformedShapeDef, customHull, hullTransform,
                    new b3Vec3(1.25f, 0.75f, 1.5f))));

            b3BodyId meshBody = staticBody(world, 20.0f, 0.0f, 0.0f);
            meshData = b3CreateGridMesh(3, 3, 2.0f, 0, false);
            assertNotNull(meshData);
            swapMeshData = b3CreateGridMesh(4, 4, 1.5f, 0, false);
            assertNotNull(swapMeshData);
            b3ShapeId meshShape = b3CreateMeshShape(meshBody, b3DefaultShapeDef(), meshData, b3Vec3_one);
            assertTrue(b3Shape_IsValid(meshShape));

            b3BodyId heightBody = staticBody(world, -20.0f, 0.0f, 0.0f);
            heightField = b3CreateGrid(4, 4, new b3Vec3(2.0f, 1.0f, 2.0f), false);
            assertNotNull(heightField);
            assertTrue(b3Shape_IsValid(b3CreateHeightFieldShape(heightBody,
                    b3DefaultShapeDef(), heightField)));

            b3BodyId compoundBody = staticBody(world, 30.0f, 0.0f, 0.0f);
            b3CompoundSphereDef compoundSphere = new b3CompoundSphereDef();
            compoundSphere.sphere = new b3Sphere(new b3Vec3(), 1.0f);
            compoundSphere.material = b3DefaultSurfaceMaterial();
            compoundMeshData = b3CreateGridMesh(1, 5, 1, 5, false);
            assertNotNull(compoundMeshData);
            assertEquals(5, compoundMeshData.materialCount);
            b3CompoundMeshDef compoundMesh = new b3CompoundMeshDef();
            compoundMesh.meshData = compoundMeshData;
            compoundMesh.transform = b3Transform_identity.copy();
            compoundMesh.scale = b3Vec3_one.copy();
            compoundMesh.materials = new b3SurfaceMaterial[5];
            for (int i = 0; i < 5; ++i) {
                compoundMesh.materials[i] = b3DefaultSurfaceMaterial();
            }
            compoundMesh.materialCount = 5;
            b3CompoundDef compoundDef = new b3CompoundDef();
            compoundDef.spheres = new b3CompoundSphereDef[] { compoundSphere };
            compoundDef.sphereCount = 1;
            compoundDef.meshes = new b3CompoundMeshDef[] { compoundMesh };
            compoundDef.meshCount = 1;
            compound = b3CreateCompound(compoundDef);
            assertNotNull(compound);
            assertTrue(b3Shape_IsValid(b3CreateCompoundShape(compoundBody,
                    b3DefaultShapeDef(), compound)));

            b3ShapeId throwawayShape = b3CreateSphereShape(capsuleBody,
                    capsuleShapeDef, new b3Sphere(new b3Vec3(), 0.1f));
            b3DestroyShape(throwawayShape, true);
            assertFalse(b3Shape_IsValid(throwawayShape));

            b3Shape_SetFriction(boxShape, 0.3f);
            b3Shape_SetRestitution(capsuleShape, 0.5f);
            b3Shape_SetDensity(boxShape, 3.0f, true);
            b3SurfaceMaterial surfaceMaterial = b3DefaultSurfaceMaterial();
            surfaceMaterial.friction = 0.7f;
            surfaceMaterial.restitution = 0.1f;
            b3Shape_SetSurfaceMaterial(capsuleShape, surfaceMaterial);
            b3Filter shapeFilter = b3DefaultFilter();
            shapeFilter.categoryBits = 0x2;
            b3Shape_SetFilter(boxShape, shapeFilter, false);
            b3Shape_EnableSensorEvents(capsuleShape, true);
            b3Shape_EnableContactEvents(capsuleShape, true);
            b3Shape_EnableHitEvents(boxShape, true);
            b3Shape_EnablePreSolveEvents(boxShape, true);
            b3Shape_SetSphere(sphereShape, new b3Sphere(new b3Vec3(), 0.45f));
            b3Shape_SetCapsule(capsuleShape,
                    new b3Capsule(new b3Vec3(0.0f, -0.3f, 0.0f),
                            new b3Vec3(0.0f, 0.3f, 0.0f), 0.3f));
            b3Shape_SetName(boxShape, "box");
            b3HullData swapHull = b3MakeBoxHull(.3f, .7f, .4f).base;
            b3Shape_SetHull(boxShape, swapHull);
            b3Shape_SetHull(boxShape, swapHull);
            b3Shape_SetMesh(meshShape, swapMeshData, b3Vec3_one);
            b3Shape_SetMeshMaterial(meshShape, surfaceMaterial, 0);

            b3Body_SetTransform(body, new b3Pos(1.0f, 6.0f, 0.0f), b3Quat_identity);
            b3Body_SetLinearVelocity(body, new b3Vec3(0.5f, 0.0f, 0.0f));
            b3Body_SetAngularVelocity(body, new b3Vec3(0.0f, 0.25f, 0.0f));
            b3Body_SetName(body, "renamedBody");
            b3Body_SetLinearDamping(body, 0.1f);
            b3Body_SetAngularDamping(body, 0.05f);
            b3Body_SetGravityScale(body, 0.9f);
            b3Body_SetSleepThreshold(body, 0.02f);
            b3Body_EnableSleep(body, false);
            b3Body_SetBullet(body, true);
            b3Body_EnableContactRecycling(body, false);
            b3Body_EnableHitEvents(body, true);
            b3Body_SetFixedRotation(body, true);
            b3MassData massData = new b3MassData();
            massData.mass = 2.0f;
            massData.center = new b3Vec3();
            massData.inertia = b3Mat3_identity.copy();
            b3Body_SetMassData(body, massData);
            b3Body_ApplyMassFromShapes(body);
            b3Body_SetType(capsuleBody, b3_kinematicBody);
            b3Body_SetType(capsuleBody, b3_dynamicBody);
            b3Body_SetAwake(body, true);

            b3BodyDef kinematicDef = b3DefaultBodyDef();
            kinematicDef.type = b3_kinematicBody;
            kinematicDef.position = new b3Pos(-6.0f, 5.0f, 0.0f);
            b3BodyId kinematicBody = b3CreateBody(world, kinematicDef);
            b3CreateHullShape(kinematicBody, b3DefaultShapeDef(),
                    b3MakeBoxHull(0.4f, 0.4f, 0.4f).base);
            b3Body_SetTargetTransform(kinematicBody,
                    new b3WorldTransform(new b3Pos(-5.0f, 5.0f, 0.0f), b3Quat_identity),
                    1.0f / 60.0f, true);

            b3BodyDef disableDef = b3DefaultBodyDef();
            disableDef.type = b3_dynamicBody;
            disableDef.position = new b3Pos(9, 5, 0);
            disableDef.name = "dropBody";
            b3BodyId disableBody = b3CreateBody(world, disableDef);
            b3CreateSphereShape(disableBody, sphereShapeDef,
                    new b3Sphere(new b3Vec3(), 0.3f));
            b3Body_Disable(disableBody);
            b3Body_Enable(disableBody);
            b3Body_SetSafetyFactor(disableBody, .25f);
            b3BodyDef fastDef = b3DefaultBodyDef();
            fastDef.type = b3_dynamicBody;
            fastDef.position = new b3Pos(-14, 30, 0);
            fastDef.linearVelocity = new b3Vec3(0, -8, 0);
            fastDef.safetyFactor = .1f;
            fastDef.name = "fastBody";
            b3BodyId fastBody = b3CreateBody(world, fastDef);
            assertEquals(.1f, b3Body_GetSafetyFactor(fastBody));
            b3CreateHullShape(fastBody, sphereShapeDef, b3MakeBoxHull(.5f, .5f, .5f).base);

            b3Body_ApplyForce(body, new b3Vec3(0.0f, 50.0f, 0.0f),
                    new b3Pos(1.0f, 6.0f, 0.0f), true);
            b3Body_ApplyForceToCenter(body, new b3Vec3(5.0f, 0.0f, 0.0f), true);
            b3Body_ApplyTorque(body, new b3Vec3(0.0f, 1.0f, 0.0f), true);
            b3Body_ApplyLinearImpulse(body, new b3Vec3(0.1f, 0.0f, 0.0f),
                    new b3Pos(1.0f, 6.0f, 0.0f), true);
            b3Body_ApplyLinearImpulseToCenter(body, new b3Vec3(0.0f, 0.1f, 0.0f), true);
            b3Body_ApplyAngularImpulse(body, new b3Vec3(0.0f, 0.05f, 0.0f), true);

            b3BodyId[] jointBodies = new b3BodyId[9];
            for (int i = 0; i < jointBodies.length; ++i) {
                jointBodies[i] = dynamicBody(world, -8.0f + i * 2.0f, 10.0f, 0.0f);
                b3ShapeDef jointShapeDef = b3DefaultShapeDef();
                jointShapeDef.density = 1.0f;
                b3CreateSphereShape(jointBodies[i], jointShapeDef,
                        new b3Sphere(new b3Vec3(), 0.25f));
            }

            b3RevoluteJointDef revoluteDef = b3DefaultRevoluteJointDef();
            revoluteDef.base.bodyIdA = jointBodies[0];
            revoluteDef.base.bodyIdB = jointBodies[1];
            revoluteDef.base.localFrameA.p = new b3Vec3(1.0f, 0.0f, 0.0f);
            revoluteDef.base.localFrameB.p = new b3Vec3(-1.0f, 0.0f, 0.0f);
            revoluteDef.maxSpringTorque = 20.0f;
            b3JointId revolute = b3CreateRevoluteJoint(world, revoluteDef);
            assertTrue(b3Joint_IsValid(revolute));
            b3RevoluteJoint_EnableLimit(revolute, true);
            b3RevoluteJoint_SetLimits(revolute, -1.0f, 1.0f);
            b3RevoluteJoint_EnableMotor(revolute, true);
            b3RevoluteJoint_SetMotorSpeed(revolute, 0.5f);
            b3RevoluteJoint_SetMaxMotorTorque(revolute, 10.0f);
            b3RevoluteJoint_EnableSpring(revolute, true);
            b3RevoluteJoint_SetSpringHertz(revolute, 2.0f);
            b3RevoluteJoint_SetSpringDampingRatio(revolute, 0.5f);
            b3RevoluteJoint_SetTargetAngle(revolute, 0.25f);
            b3RevoluteJoint_SetMaxSpringTorque(revolute, 5.0f);
            b3Joint_SetLocalFrameA(revolute,
                    new b3Transform(new b3Vec3(1.0f, 0.0f, 0.0f), b3Quat_identity));
            b3Joint_SetLocalFrameB(revolute,
                    new b3Transform(new b3Vec3(-1.0f, 0.0f, 0.0f), b3Quat_identity));
            b3Joint_SetConstraintTuning(revolute, 60.0f, 2.0f);
            b3Joint_SetForceThreshold(revolute, 100.0f);
            b3Joint_SetTorqueThreshold(revolute, 50.0f);
            b3Joint_SetCollideConnected(revolute, false);
            b3Joint_WakeBodies(revolute);

            b3DistanceJointDef distanceDef = b3DefaultDistanceJointDef();
            distanceDef.base.bodyIdA = jointBodies[1];
            distanceDef.base.bodyIdB = jointBodies[2];
            distanceDef.length = 2.0f;
            b3JointId distance = b3CreateDistanceJoint(world, distanceDef);
            b3DistanceJoint_SetLength(distance, 2.2f);
            b3DistanceJoint_EnableSpring(distance, true);
            b3DistanceJoint_SetSpringHertz(distance, 3.0f);
            b3DistanceJoint_SetSpringDampingRatio(distance, 0.4f);
            b3DistanceJoint_SetSpringForceRange(distance, -50.0f, 50.0f);
            b3DistanceJoint_EnableLimit(distance, true);
            b3DistanceJoint_SetLengthRange(distance, 1.0f, 4.0f);
            b3DistanceJoint_EnableMotor(distance, true);
            b3DistanceJoint_SetMotorSpeed(distance, 0.3f);
            b3DistanceJoint_SetMaxMotorForce(distance, 5.0f);

            b3FilterJointDef filterDef = b3DefaultFilterJointDef();
            filterDef.base.bodyIdA = jointBodies[2];
            filterDef.base.bodyIdB = jointBodies[3];
            assertTrue(b3Joint_IsValid(b3CreateFilterJoint(world, filterDef)));
            b3DistanceJointDef throwawayJointDef = b3DefaultDistanceJointDef();
            throwawayJointDef.base.bodyIdA = jointBodies[0];
            throwawayJointDef.base.bodyIdB = jointBodies[8];
            throwawayJointDef.length = 5.0f;
            b3JointId throwawayJoint = b3CreateDistanceJoint(world, throwawayJointDef);
            b3DestroyJoint(throwawayJoint, true);
            assertFalse(b3Joint_IsValid(throwawayJoint));

            b3MotorJointDef motorDef = b3DefaultMotorJointDef();
            motorDef.base.bodyIdA = jointBodies[3];
            motorDef.base.bodyIdB = jointBodies[4];
            b3JointId motor = b3CreateMotorJoint(world, motorDef);
            b3MotorJoint_SetLinearVelocity(motor, new b3Vec3(0.1f, 0.0f, 0.0f));
            b3MotorJoint_SetAngularVelocity(motor, new b3Vec3(0.0f, 0.2f, 0.0f));
            b3MotorJoint_SetMaxVelocityForce(motor, 10.0f);
            b3MotorJoint_SetMaxVelocityTorque(motor, 10.0f);
            b3MotorJoint_SetLinearHertz(motor, 2.0f);
            b3MotorJoint_SetLinearDampingRatio(motor, 0.5f);
            b3MotorJoint_SetAngularHertz(motor, 2.0f);
            b3MotorJoint_SetAngularDampingRatio(motor, 0.5f);
            b3MotorJoint_SetMaxSpringForce(motor, 20.0f);
            b3MotorJoint_SetMaxSpringTorque(motor, 20.0f);

            b3PrismaticJointDef prismaticDef = b3DefaultPrismaticJointDef();
            prismaticDef.base.bodyIdA = jointBodies[4];
            prismaticDef.base.bodyIdB = jointBodies[5];
            b3JointId prismatic = b3CreatePrismaticJoint(world, prismaticDef);
            b3PrismaticJoint_EnableSpring(prismatic, true);
            b3PrismaticJoint_SetSpringHertz(prismatic, 2.0f);
            b3PrismaticJoint_SetSpringDampingRatio(prismatic, 0.5f);
            b3PrismaticJoint_SetTargetTranslation(prismatic, 0.1f);
            b3PrismaticJoint_EnableLimit(prismatic, true);
            b3PrismaticJoint_SetLimits(prismatic, -1.0f, 1.0f);
            b3PrismaticJoint_EnableMotor(prismatic, true);
            b3PrismaticJoint_SetMotorSpeed(prismatic, 0.2f);
            b3PrismaticJoint_SetMaxMotorForce(prismatic, 8.0f);

            b3SphericalJointDef sphericalDef = b3DefaultSphericalJointDef();
            sphericalDef.base.bodyIdA = jointBodies[5];
            sphericalDef.base.bodyIdB = jointBodies[6];
            b3JointId spherical = b3CreateSphericalJoint(world, sphericalDef);
            b3SphericalJoint_EnableConeLimit(spherical, true);
            b3SphericalJoint_SetConeLimit(spherical, 0.5f);
            b3SphericalJoint_EnableTwistLimit(spherical, true);
            b3SphericalJoint_SetTwistLimits(spherical, -0.3f, 0.3f);
            b3SphericalJoint_EnableSpring(spherical, true);
            b3SphericalJoint_SetSpringHertz(spherical, 3.0f);
            b3SphericalJoint_SetSpringDampingRatio(spherical, 0.5f);
            b3SphericalJoint_SetTargetRotation(spherical, b3Quat_identity);
            b3SphericalJoint_EnableMotor(spherical, true);
            b3SphericalJoint_SetMotorVelocity(spherical, new b3Vec3(0.0f, 0.1f, 0.0f));
            b3SphericalJoint_SetMaxMotorTorque(spherical, 5.0f);

            b3WeldJointDef weldDef = b3DefaultWeldJointDef();
            weldDef.base.bodyIdA = jointBodies[6];
            weldDef.base.bodyIdB = jointBodies[7];
            b3JointId weld = b3CreateWeldJoint(world, weldDef);
            b3WeldJoint_SetLinearHertz(weld, 5.0f);
            b3WeldJoint_SetLinearDampingRatio(weld, 0.6f);
            b3WeldJoint_SetAngularHertz(weld, 5.0f);
            b3WeldJoint_SetAngularDampingRatio(weld, 0.6f);

            b3WheelJointDef wheelDef = b3DefaultWheelJointDef();
            wheelDef.base.bodyIdA = jointBodies[7];
            wheelDef.base.bodyIdB = jointBodies[8];
            b3JointId wheel = b3CreateWheelJoint(world, wheelDef);
            b3WheelJoint_EnableSuspension(wheel, true);
            b3WheelJoint_SetSuspensionHertz(wheel, 4.0f);
            b3WheelJoint_SetSuspensionDampingRatio(wheel, 0.7f);
            b3WheelJoint_EnableSuspensionLimit(wheel, true);
            b3WheelJoint_SetSuspensionLimits(wheel, -0.5f, 0.5f);
            b3WheelJoint_EnableSpinMotor(wheel, true);
            b3WheelJoint_SetSpinMotorSpeed(wheel, 1.0f);
            b3WheelJoint_SetMaxSpinTorque(wheel, 6.0f);
            b3WheelJoint_EnableSteering(wheel, true);
            b3WheelJoint_SetSteeringHertz(wheel, 2.0f);
            b3WheelJoint_SetSteeringDampingRatio(wheel, 0.5f);
            b3WheelJoint_SetMaxSteeringTorque(wheel, 3.0f);
            b3WheelJoint_EnableSteeringLimit(wheel, true);
            b3WheelJoint_SetSteeringLimits(wheel, -0.5f, 0.5f);
            b3WheelJoint_SetTargetSteeringAngle(wheel, 0.1f);

            b3ParallelJointDef parallelDef = b3DefaultParallelJointDef();
            parallelDef.base.bodyIdA = ground;
            parallelDef.base.bodyIdB = body;
            b3JointId parallel = b3CreateParallelJoint(world, parallelDef);
            b3ParallelJoint_SetSpringHertz(parallel, 2.0f);
            b3ParallelJoint_SetSpringDampingRatio(parallel, 0.5f);
            b3ParallelJoint_SetMaxTorque(parallel, 20.0f);
            b3MotionLockJointDef motionLockDef = b3DefaultMotionLockJointDef();
            motionLockDef.base.bodyIdA = ground;
            motionLockDef.base.bodyIdB = jointBodies[0];
            motionLockDef.lockLinearZ = true;
            motionLockDef.lockAngularXY = true;
            b3JointId motionLockId = b3CreateMotionLockJoint(world, motionLockDef);
            b3MotionLockJoint_EnableLinearLock(motionLockId, 0, true);
            b3MotionLockJoint_EnableAngularLock(motionLockId, false);
            b3MotionLockJoint_EnableAngularLock(motionLockId, true);

            // Dynamic mover: a rotation locked capsule driven by a mover joint and held up by a pogo joint
            b3BodyDef moverBodyDef = b3DefaultBodyDef();
            moverBodyDef.type = b3_dynamicBody;
            moverBodyDef.position = new b3Pos(-20.0f, 3.0f, 0.0f);
            moverBodyDef.fixedRotation = true;
            b3BodyId moverBodyId = b3CreateBody(world, moverBodyDef);
            b3ShapeDef moverShapeDef = b3DefaultShapeDef();
            moverShapeDef.density = 1.0f;
            moverShapeDef.baseMaterial.friction = 0.0f;
            b3Capsule moverCapsule = new b3Capsule(new b3Vec3(0.0f, -0.5f, 0.0f),
                    new b3Vec3(0.0f, 0.5f, 0.0f), 0.3f);
            b3CreateCapsuleShape(moverBodyId, moverShapeDef, moverCapsule);

            b3MoverJointDef moverDef = b3DefaultMoverJointDef();
            moverDef.base.bodyIdA = ground;
            moverDef.base.bodyIdB = moverBodyId;
            moverDef.base.collideConnected = true;
            moverDef.linearVelocity = new b3Vec3(1.0f, 0.0f, 0.5f);
            moverDef.maxForce = 0.5f;
            b3JointId moverJointId = b3CreateMoverJoint(world, moverDef);

            b3PogoJointDef pogoDef = b3DefaultPogoJointDef();
            pogoDef.base.bodyIdA = ground;
            pogoDef.base.bodyIdB = moverBodyId;
            pogoDef.base.localFrameA.p = new b3Vec3(-20.0f, 1.0f, 0.0f);
            pogoDef.base.localFrameB.p = moverCapsule.center1;
            pogoDef.base.collideConnected = true;
            pogoDef.restLength = 1.0f;
            pogoDef.hertz = 5.0f;
            pogoDef.dampingRatio = 0.8f;
            pogoDef.maxCompressionForce = 1000.0f;
            pogoDef.maxTensionForce = 1000.0f;
            b3JointId pogoJointId = b3CreatePogoJoint(world, pogoDef);
            b3PogoJoint_SetRestLength(pogoJointId, 0.9f);
            b3PogoJoint_SetSpringHertz(pogoJointId, 4.0f);
            b3PogoJoint_SetSpringDampingRatio(pogoJointId, 0.7f);
            b3PogoJoint_SetNormal(pogoJointId, b3Normalize(new b3Vec3(0.2f, 1.0f, 0.0f)));
            b3PogoJoint_SetMaxTensionForce(pogoJointId, 800.0f);
            b3PogoJoint_SetMaxCompressionForce(pogoJointId, 900.0f);

            b3World_SetGravity(world, new b3Vec3(0.0f, -9.8f, 0.0f));
            b3World_EnableSleeping(world, true);
            b3World_EnableContinuous(world, false);
            b3World_EnableWarmStarting(world, true);
            b3World_EnableSpeculative(world, true);
            b3World_SetRestitutionThreshold(world, 1.5f);
            b3World_SetRestitutionIterations(world, 3);
            b3World_EnableRestitutionPropagation(world, true);
            b3World_SetHitEventThreshold(world, 2.0f);
            b3World_SetContactTuning(world, 30.0f, 10.0f, 3.0f);
            b3World_SetContactRecycleDistance(world, 0.05f);
            b3World_SetMaximumLinearSpeed(world, 100.0f);
            b3World_RebuildStaticTree(world);
            b3World_SetIsotropicInertiaTolerance(world, 1);
            b3BodyDef rodDef = b3DefaultBodyDef();
            rodDef.type = b3_dynamicBody;
            rodDef.position = new b3Pos(40, 10, 0);
            rodDef.gravityScale = 0;
            rodDef.angularVelocity = new b3Vec3(1, 5, .5f);
            b3BodyId rodBody = b3CreateBody(world, rodDef);
            b3CreateHullShape(rodBody, b3DefaultShapeDef(), b3MakeBoxHull(.1f, 1, .1f).base);
            b3ExplosionDef explosion = b3DefaultExplosionDef();
            explosion.position = new b3Pos(0.0f, 5.0f, 0.0f);
            explosion.radius = 3.0f;
            explosion.falloff = 1.0f;
            explosion.impulsePerArea = 2.0f;
            b3World_Explode(world, explosion);

            b3QueryFilter queryFilter = b3DefaultQueryFilter();
            b3AABB queryAabb = new b3AABB(
                    new b3Vec3(-10.0f, -5.0f, -10.0f),
                    new b3Vec3(10.0f, 15.0f, 10.0f));
            b3Pos queryOrigin = new b3Pos(0.0f, 15.0f, 0.0f);
            b3ShapeProxy proxy = new b3ShapeProxy(
                    new b3Vec3[] { new b3Vec3() }, 1, 0.5f);
            b3Vec3 queryTranslation = new b3Vec3(0.0f, -20.0f, 0.0f);
            b3Capsule mover = new b3Capsule(new b3Vec3(),
                    new b3Vec3(0.0f, 1.0f, 0.0f), 0.3f);
            issueAllQueries(world, queryAabb, queryOrigin, proxy,
                    queryTranslation, mover, queryFilter);

            for (int i = 0; i < 12; ++i) {
                if (i == 6) {
                    b3Body_ApplyLinearImpulseToCenter(capsuleBody,
                            new b3Vec3(2.0f, 0.0f, 0.0f), true);
                    b3Body_SetGravityScale(body, 1.0f);
                    b3Body_SetSafetyFactor(fastBody, .4f);
                    b3MoverJoint_SetMaxVelocityForce(moverJointId, 60.0f);
                    b3Shape_ApplyWind(capsuleShape, new b3Vec3(1, 0, 0), 0.1f, 0, true);
                    b3Shape_ApplyBuoyancy(capsuleShape, new b3Vec3(0, 1, 0), new b3Pos(0, 100, 0), 2,
                            new b3Vec3(0.5f, 0, 0), 1, 0.5f, true);
                }
                if (i >= 6) {
                    pogoDef.impulse = b3PogoJoint_GetImpulse(pogoJointId);
                    pogoDef.velocity = b3PogoJoint_GetCurrentSpeed(pogoJointId);
                    pogoDef.base.localFrameA.p = b3Body_GetLocalPoint(ground,
                            b3Body_GetPosition(moverBodyId));
                    pogoDef.base.localFrameA.p.y = 1.0f;
                    b3DestroyJoint(pogoJointId, false);
                    pogoJointId = b3CreatePogoJoint(world, pogoDef);
                    b3MoverJoint_SetLinearVelocity(moverJointId, new b3Vec3(-0.5f, 0, 1));
                }
                if (i == 3) {
                    b3World_OverlapAABB(world, queryAabb, queryFilter,
                            (b3ShapeId shapeId, Object context) -> true, null);
                    b3World_CastRay(world, queryOrigin, queryTranslation, queryFilter,
                            (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long material,
                                    int triangleIndex, int childIndex, Object context) -> fraction,
                            null);
                }
                b3World_Step(world, 1.0f / 60.0f, 4);
            }

            b3World_StopRecording(world);
            b3DestroyWorld(world);
            world = new b3WorldId();

            b3DestroyHull(customHull);
            customHull = null;
            b3DestroyMesh(meshData);
            meshData = null;
            b3DestroyHeightField(heightField);
            heightField = null;
            b3DestroyCompound(compound);
            compound = null;

            byte[] data = b3Recording_GetData(recording);
            assertTrue(data.length > 0);
            assertTrue(b3ValidateReplay(data, data.length, 1));
            assertTrue(b3ValidateReplay(data, data.length, 4));

            assertTrue(b3SaveRecordingToFile(recording, file.toString()));
            assertNativeReplayValid(file, data, nativeWorldIndex, nativeWorldGeneration);
            loaded = b3LoadRecordingFromFile(file.toString());
            assertNotNull(loaded);
            byte[] loadedData = b3Recording_GetData(loaded);
            assertTrue(b3ValidateReplay(loadedData, loadedData.length, 1));

            player = b3RecPlayer_Create(data, data.length, 1);
            assertNotNull(player);
            b3RecPlayerInfo info = b3RecPlayer_GetInfo(player);
            b3Vec3 extents = b3Sub(info.bounds.upperBound, info.bounds.lowerBound);
            assertTrue(extents.x > 0.0f && extents.y > 0.0f);
            b3DebugDraw draw = b3DefaultDebugDraw();
            draw.DrawShapeFcn = (Object shape, b3WorldTransform transform, int color, Object context) -> true;
            draw.drawShapes = true;
            draw.drawingBounds = new b3AABB(
                    new b3Vec3(-1.0e6f, -1.0e6f, -1.0e6f),
                    new b3Vec3(1.0e6f, 1.0e6f, 1.0e6f));

            int frames = 0;
            while (b3RecPlayer_StepFrame(player)) {
                if ((frames & 1) == 0) {
                    b3RecPlayer_DrawFrameQueries(player, draw, -1, -1);
                }
                frames += 1;
            }
            assertEquals(12, frames);
            assertEquals(12, b3RecPlayer_GetFrame(player));
            assertTrue(b3RecPlayer_IsAtEnd(player));
            assertFalse(b3RecPlayer_HasDiverged(player));
            assertTrue(b3World_IsValid(b3RecPlayer_GetWorldId(player)));

            b3RecPlayer_Restart(player);
            assertEquals(0, b3RecPlayer_GetFrame(player));
            assertFalse(b3RecPlayer_IsAtEnd(player));
            int restartedFrames = 0;
            while (b3RecPlayer_StepFrame(player)) {
                restartedFrames += 1;
            }
            assertEquals(12, restartedFrames);
            assertFalse(b3RecPlayer_HasDiverged(player));
        } finally {
            if (player != null) {
                b3RecPlayer_Destroy(player);
            }
            if (loaded != null) {
                b3DestroyRecording(loaded);
            }
            if (b3World_IsValid(world)) {
                b3DestroyWorld(world);
            }
            if (customHull != null) {
                b3DestroyHull(customHull);
            }
            if (meshData != null) {
                b3DestroyMesh(meshData);
            }
            if (swapMeshData != null) {
                b3DestroyMesh(swapMeshData);
            }
            if (compoundMeshData != null) {
                b3DestroyMesh(compoundMeshData);
            }
            if (heightField != null) {
                b3DestroyHeightField(heightField);
            }
            if (compound != null) {
                b3DestroyCompound(compound);
            }
            b3DestroyRecording(recording);
        }
    }

    private static b3BodyId dynamicBody(b3WorldId world, float x, float y, float z) {
        b3BodyDef def = b3DefaultBodyDef();
        def.type = b3_dynamicBody;
        def.position = new b3Pos(x, y, z);
        return b3CreateBody(world, def);
    }

    private static b3BodyId staticBody(b3WorldId world, float x, float y, float z) {
        b3BodyDef def = b3DefaultBodyDef();
        def.type = b3_staticBody;
        def.position = new b3Pos(x, y, z);
        return b3CreateBody(world, def);
    }

    private static void issueAllQueries(b3WorldId world, b3AABB aabb, b3Pos origin,
            b3ShapeProxy proxy, b3Vec3 translation,
            b3Capsule mover, b3QueryFilter filter) {
        b3World_OverlapAABB(world, aabb, filter, (b3ShapeId shapeId, Object context) -> true, null);
        b3World_OverlapShape(world, origin, proxy, filter,
                (b3ShapeId shapeId, Object context) -> true, null);
        b3World_CastRay(world, origin, translation, filter,
                (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long material,
                        int triangleIndex, int childIndex, Object context) -> fraction,
                null);
        b3World_CastRayClosest(world, origin, translation, filter);
        b3World_CastShape(world, origin, proxy, translation, filter,
                (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long material,
                        int triangleIndex, int childIndex, Object context) -> fraction,
                null);
        b3World_CastMover(world, origin, mover, translation, filter,
                (b3ShapeId shapeId, Object context) -> true, null);
        b3World_CollideMover(world, origin, mover, filter,
                (b3ShapeId shapeId, b3PlaneResult[] planes, int planeCount, Object context) -> true, null);
    }

    private static void assertNativeReplayValid(Path recordingFile, byte[] expected,
            int worldIndex, int worldGeneration) throws Exception {
        Path root = new File(".").getCanonicalFile().toPath();
        Path output = root.resolve("build/parity");
        Files.createDirectories(output);
        Path executable = output.resolve("box3d_all_ops_replay_validator");
        NativeProbe.compile(root, "box3d_all_ops_probe.c", executable);

        Path nativeRecording = output.resolve("all-ops-native.b3r");
        Files.deleteIfExists(nativeRecording);
        Process process = new ProcessBuilder(executable.toString(), nativeRecording.toString(),
                Integer.toString(worldIndex), Integer.toString(worldGeneration))
                .directory(root.toFile()).redirectErrorStream(true).start();
        String outputText = new String(process.getInputStream().readAllBytes(),
                StandardCharsets.UTF_8);
        assertEquals(0, process.waitFor(), outputText);
        assertArrayEquals(expected, Files.readAllBytes(nativeRecording));
        Files.deleteIfExists(nativeRecording);

        process = new ProcessBuilder(executable.toString(), "validate",
                recordingFile.toString()).directory(root.toFile()).redirectErrorStream(true).start();
        outputText = new String(process.getInputStream().readAllBytes(),
                StandardCharsets.UTF_8).trim();
        assertEquals(0, process.waitFor(), outputText);
        assertEquals("1", outputText);
    }

}
