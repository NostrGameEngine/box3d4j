package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_GetShapes;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3GetLengthAndNormalize;
import static org.ngengine.box3d4j.B3.b3Lerp;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyWind;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SphericalJointDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct recreatable chain and per-frame force port of Shapes / Wind.
 */
public final class Wind {
    private static final int MAX_COUNT = 60;

    private Wind() {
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
        addGround(world, 20.0f);
        b3BodyId jointGround = b3CreateBody(world, b3DefaultBodyDef());
        int[] shapeType = { 2 };
        b3Vec3 wind = new b3Vec3(6.0f, 0.0f, 0.0f);
        float[] drag = { 1.0f };
        float[] lift = { 0.75f };
        int[] count = { 10 };
        b3Vec3[] noise = { new b3Vec3() };
        b3BodyId[] bodies = new b3BodyId[MAX_COUNT];
        b3BodyId focus = new b3BodyId();
        Runnable rebuild = () -> createBodies(world, jointGround, bodies, focus, count[0], shapeType[0]);
        rebuild.run();

        List<SampleControl> controls = List.of(
                SampleControl.choice("shape", "Shape", new String[] { "Circle", "Capsule", "Box" },
                        () -> shapeType[0], (int value) -> {
                            shapeType[0] = value;
                            rebuild.run();
                        }),
                SampleControl.decimal("wind", "Wind", () -> wind.x, (Float value) -> wind.x = value,
                        -50.0f, 50.0f, 1.0f, 1),
                SampleControl.decimal("drag", "Drag", () -> drag[0], (Float value) -> drag[0] = value,
                        0.0f, 1.0f, 0.05f, 2),
                SampleControl.decimal("lift", "Lift", () -> lift[0], (Float value) -> lift[0] = value,
                        0.0f, 4.0f, 0.25f, 2),
                SampleControl.decimal("count", "Count", () -> (float) count[0], (Float value) -> {
                    count[0] = Math.max(1, Math.min(MAX_COUNT, Math.round(value)));
                    rebuild.run();
                }, 1.0f, MAX_COUNT, 1.0f));
        SampleRandom random = new SampleRandom();
        SampleScene.StepHook afterStep = (float timeStep) -> {
            float[] speed = new float[1];
            b3Vec3 direction = b3GetLengthAndNormalize(speed, wind);
            b3Vec3 actualWind = b3MulSV(speed[0], b3Add(direction, noise[0]));
            for (int i = 0; i < count[0]; ++i) {
                b3ShapeId[] shapes = new b3ShapeId[1];
                int shapeCount = b3Body_GetShapes(bodies[i], shapes, 1);
                for (int j = 0; j < shapeCount; ++j) {
                    b3Shape_ApplyWind(shapes[j], actualWind, drag[0], lift[0], true);
                }
            }
            b3Vec3 target = new b3Vec3(random.range(-0.3f, 0.3f),
                    random.range(-0.3f, 0.3f), random.range(-0.3f, 0.3f));
            noise[0] = b3Lerp(noise[0], target, 0.05f);
        };
        return new SampleScene("wind", world, focus, null, afterStep, controls);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void createBodies(b3WorldId world, b3BodyId ground, b3BodyId[] bodies,
            b3BodyId focus, int count, int shapeType) {
        for (int i = 0; i < bodies.length; ++i) {
            if (bodies[i] != null && b3Body_IsValid(bodies[i])) {
                b3DestroyBody(bodies[i]);
            }
            bodies[i] = b3_nullBodyId;
        }
        float radius = 0.1f;
        float verticalOffset = 2.0f;
        b3Sphere sphere = new b3Sphere(new b3Vec3(), radius);
        b3Capsule capsule = new b3Capsule(new b3Vec3(-radius, 0.0f, 0.0f),
                new b3Vec3(radius, 0.0f, 0.0f), 0.5f * radius);
        b3BoxHull box = b3MakeBoxHull(1.25f * radius, 0.75f * radius, 0.125f * radius);
        b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.localFrameA.p = new b3Vec3(0.0f, verticalOffset, 0.0f);
        jointDef.base.drawScale = 0.1f;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 20.0f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.gravityScale = 0.5f;
        bodyDef.enableSleep = false;
        for (int i = 0; i < count; ++i) {
            bodyDef.position = new b3Pos((2.0f * i + 1.0f) * radius, verticalOffset, 0.0f);
            bodies[i] = b3CreateBody(world, bodyDef);
            if (shapeType == 0) {
                b3CreateSphereShape(bodies[i], shapeDef, sphere);
            } else if (shapeType == 1) {
                b3CreateCapsuleShape(bodies[i], shapeDef, capsule);
            } else {
                b3CreateHullShape(bodies[i], shapeDef, box.base);
            }
            jointDef.base.bodyIdB = bodies[i];
            jointDef.base.localFrameB.p = new b3Vec3(-radius, 0.0f, 0.0f);
            b3CreateSphericalJoint(world, jointDef);
            jointDef.base.bodyIdA = bodies[i];
            jointDef.base.localFrameA.p = new b3Vec3(radius, 0.0f, 0.0f);
        }
        copyId(focus, bodies[0]);
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }

    private static final class SampleRandom {
        private int seed = 12345;

        private int next() {
            int x = seed;
            x ^= x << 13;
            x ^= x >>> 17;
            x ^= x << 5;
            seed = x;
            return (int) (Integer.toUnsignedLong(x) % 32768L);
        }

        float range(float lower, float upper) {
            float r = (float) (next() & 32767) / 32767.0f;
            return (upper - lower) * r + lower;
        }
    }
}
