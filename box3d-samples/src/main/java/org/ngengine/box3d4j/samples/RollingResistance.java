package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Shapes / Rolling Resistance from {@code sample_shapes.cpp}.
 */
public final class RollingResistance {
    private static final int COUNT = 5;

    private RollingResistance() {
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
        addGround(world, 50.0f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        bodyDef.position = new b3Pos(0.0f, 2.0f, -20.0f);
        bodyDef.rotation = b3MakeQuatFromAxisAngle(new b3Vec3(1.0f, 0.0f, 0.0f), 10.0f * B3_DEG_TO_RAD);
        b3BodyId plane = b3CreateBody(world, bodyDef);
        b3CreateHullShape(plane, shapeDef, b3MakeBoxHull(32.0f, 0.5f, 15.0f).base);

        b3BodyId focus = new b3BodyId();
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, 1.0f);
        bodyDef.type = b3_dynamicBody;
        for (int index = 0; index < COUNT; ++index) {
            bodyDef.position = new b3Pos(-25.0f + 5.0f * index, 8.0f, -24.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            shapeDef.baseMaterial.rollingResistance = 0.05f * index;
            b3CreateSphereShape(body, shapeDef, sphere);
            if (index == 0) {
                focus = body;
            }
        }

        b3Capsule capsule = new b3Capsule(new b3Vec3(-1.0f, 0.0f, 0.0f),
                new b3Vec3(1.0f, 0.0f, 0.0f), 0.5f);
        for (int index = 0; index < COUNT; ++index) {
            bodyDef.position = new b3Pos(2.0f + 5.0f * index, 8.0f, -24.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            shapeDef.baseMaterial.rollingResistance = 0.05f * index;
            b3CreateCapsuleShape(body, shapeDef, capsule);
        }
        return new SampleScene("rolling-resistance", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
