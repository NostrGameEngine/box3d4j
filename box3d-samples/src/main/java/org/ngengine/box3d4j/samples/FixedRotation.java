package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Bodies / Fixed Rotation from {@code sample_bodies.cpp}.
 */
public final class FixedRotation {
    private FixedRotation() {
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
        b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, 0.0f, 0.0f),
                new b3Vec3(0.0f, 1.0f, 0.0f), 0.3f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, 0.5f, 0.0f);
        b3BodyId staticBody = b3CreateBody(world, bodyDef);
        b3CreateCapsuleShape(staticBody, shapeDef, capsule);

        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.3f, 0.5f, 0.0f);
        bodyDef.type = b3_dynamicBody;
        bodyDef.gravityScale = 0.0f;
        bodyDef.enableSleep = false;
        bodyDef.fixedRotation = true;
        capsule.radius = 0.2f;
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateCapsuleShape(body, shapeDef, capsule);
        return new SampleScene("fixed-rotation", world, body);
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
