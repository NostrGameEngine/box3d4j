package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetTransform;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenterOfMass;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_GetTranslation;
import static org.ngengine.box3d4j.B3.b3PrismaticJoint_SetMotorSpeed;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_GetSensorData;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3World_GetSensorEvents;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3PrismaticJointDef;
import org.ngengine.box3d4j.b3SensorEvents;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct moving-sensor and bullet-launch port of Events / Sensor Hits.
 */
public final class SensorHits {
    private SensorHits() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 10.0f);

        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.name = "ground";
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3BoxHull wall = b3MakeTransformedBoxHull(0.1f, 5.0f, 5.0f,
                new b3Transform(new b3Vec3(10.0f, 5.0f, 0.0f), b3Quat_identity));
        b3CreateHullShape(ground, b3DefaultShapeDef(), wall.base);

        b3MeshData grid = b3CreateGridMesh(2, 2, 5.0f, 0, true);
        b3BodyDef staticDef = b3DefaultBodyDef();
        staticDef.name = "static sensor";
        staticDef.position = new b3Pos(-4.0f, 6.0f, 0.0f);
        staticDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
        b3BodyId staticBody = b3CreateBody(world, staticDef);
        b3ShapeDef sensorDef = b3DefaultShapeDef();
        sensorDef.isSensor = true;
        sensorDef.enableSensorEvents = true;
        b3CreateMeshShape(staticBody, sensorDef, grid, b3Vec3_one);

        b3BodyDef kinematicDef = b3DefaultBodyDef();
        kinematicDef.name = "kinematic sensor";
        kinematicDef.type = b3_kinematicBody;
        kinematicDef.position = new b3Pos(0.0f, 6.0f, 0.0f);
        kinematicDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI);
        kinematicDef.linearVelocity = new b3Vec3(0.5f, 0.0f, 0.0f);
        b3BodyId kinematicBody = b3CreateBody(world, kinematicDef);
        b3CreateMeshShape(kinematicBody, sensorDef, grid, b3Vec3_one);
        b3DestroyMesh(grid);

        b3BodyDef dynamicDef = b3DefaultBodyDef();
        dynamicDef.name = "dynamic sensor";
        dynamicDef.type = b3_dynamicBody;
        dynamicDef.position = new b3Pos(4.0f, 1.0f, 0.0f);
        b3BodyId dynamicBody = b3CreateBody(world, dynamicDef);
        b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, 1.0f, 0.0f),
                new b3Vec3(0.0f, 9.0f, 0.0f), 0.1f);
        b3CreateCapsuleShape(dynamicBody, sensorDef, capsule);
        b3Pos pivot = new b3Pos(4.0f, 7.0f, 0.0f);
        b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.bodyIdB = dynamicBody;
        jointDef.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
        jointDef.base.localFrameB.p = b3Body_GetLocalPoint(dynamicBody, pivot);
        jointDef.enableMotor = true;
        jointDef.maxMotorForce = 1000.0f;
        jointDef.motorSpeed = 0.5f;
        b3JointId joint = b3CreatePrismaticJoint(world, jointDef);

        LaunchState state = new LaunchState();
        state.isBullet = true;
        Runnable launch = () -> launch(world, state);
        launch.run();
        List<SampleControl> controls = List.of(
                SampleControl.toggle("bullet", "Bullet", () -> state.isBullet,
                        (Boolean value) -> state.isBullet = value),
                SampleControl.action("launch", "Launch", launch));

        SampleScene.StepHook beforeStep = (float timeStep) -> {
            float x = (float) b3Body_GetPosition(kinematicBody).x;
            if (x > 1.0f) {
                b3Body_SetLinearVelocity(kinematicBody,
                        new b3Vec3(-0.5f, 0.0f, 0.0f));
            } else if (x < -1.0f) {
                b3Body_SetLinearVelocity(kinematicBody,
                        new b3Vec3(0.5f, 0.0f, 0.0f));
            }
            float translation = b3PrismaticJoint_GetTranslation(joint);
            if (translation > 1.0f) {
                b3PrismaticJoint_SetMotorSpeed(joint, -0.5f);
            } else if (translation < -1.0f) {
                b3PrismaticJoint_SetMotorSpeed(joint, 0.5f);
            }
        };
        SampleScene.StepHook afterStep = (float timeStep) -> {
            b3SensorEvents events = b3World_GetSensorEvents(world);
            state.beginCount += events.beginCount;
            state.endCount += events.endCount;
            for (int i = 0; i < events.beginCount && state.transformCount < 20; ++i) {
                b3ShapeId sensorShape = events.beginEvents[i].sensorShapeId;
                b3ShapeId[] visitors = new b3ShapeId[5];
                int count = b3Shape_GetSensorData(sensorShape, visitors, visitors.length);
                for (int j = 0; j < count && state.transformCount < state.transforms.length; ++j) {
                    b3BodyId sensorBody = b3Shape_GetBody(sensorShape);
                    b3WorldTransform transform = b3Body_GetTransform(sensorBody);
                    transform.p = b3Body_GetWorldCenterOfMass(sensorBody);
                    state.transforms[state.transformCount++] = transform;
                }
            }
        };
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            for (int i = 0; i < state.transformCount; ++i) {
                b3WorldTransform transform = state.transforms[i];
                b3Pos origin = transform.p;
                sink.line(origin, b3OffsetPos(origin,
                        b3RotateVector(transform.q, new b3Vec3(0.1f, 0.0f, 0.0f))), b3_colorRed);
                sink.line(origin, b3OffsetPos(origin,
                        b3RotateVector(transform.q, new b3Vec3(0.0f, 0.1f, 0.0f))), b3_colorGreen);
                sink.line(origin, b3OffsetPos(origin,
                        b3RotateVector(transform.q, new b3Vec3(0.0f, 0.0f, 0.1f))), b3_colorBlue);
            }
        };
        return new SampleScene("sensor-hits", world, state.focus, beforeStep, afterStep,
                controls, true, null, overlay);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void launch(b3WorldId world, LaunchState state) {
        if (state.body != null && b3Body_IsValid(state.body)) {
            b3DestroyBody(state.body);
        }
        state.transformCount = 0;
        state.beginCount = 0;
        state.endCount = 0;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(-26.7f, 6.0f, 0.0f);
        bodyDef.linearVelocity = new b3Vec3(state.randomRange(200.0f, 300.0f), 0.0f, 0.0f);
        bodyDef.isBullet = state.isBullet;
        state.body = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.enableSensorEvents = true;
        shapeDef.baseMaterial.friction = 0.8f;
        shapeDef.baseMaterial.rollingResistance = 0.01f;
        b3CreateSphereShape(state.body, shapeDef, new b3Sphere(new b3Vec3(), 0.25f));
        copyId(state.focus, state.body);
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }

    private static final class LaunchState {
        final b3BodyId focus = new b3BodyId();
        b3BodyId body;
        boolean isBullet;
        int beginCount;
        int endCount;
        int transformCount;
        final b3WorldTransform[] transforms = new b3WorldTransform[20];
        int seed = 12345;

        private int next() {
            int x = seed;
            x ^= x << 13;
            x ^= x >>> 17;
            x ^= x << 5;
            seed = x;
            return (int) (Integer.toUnsignedLong(x) % 32768L);
        }

        float randomRange(float lower, float upper) {
            float r = (float) (next() & 32767) / 32767.0f;
            return (upper - lower) * r + lower;
        }
    }
}
