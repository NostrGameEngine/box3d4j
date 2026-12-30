package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.B3;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Bodies / Lock Mixing from {@code sample_bodies.cpp}.
 */
public final class LockMixing {
    private LockMixing() {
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
        b3BodyId ground = SampleGround.create(world, 20.0f);
        b3BoxHull cube = b3MakeBoxHull(1.0f, 1.0f, 1.0f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.name = "free";
        bodyDef.position = new b3Pos(0.0f, 2.0f, 0.0f);
        b3BodyId focus = createBox(world, bodyDef, shapeDef, cube);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.name = "angular xz";
        bodyDef.position = new b3Pos(2.0f, 2.0f, 0.0f);
        SampleMotionLock.spinY(ground, createBox(world, bodyDef, shapeDef, cube), false);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.name = "linear xyz";
        bodyDef.position = new b3Pos(-2.0f, 2.0f, 0.0f);
        b3BodyId linear = createBox(world, bodyDef, shapeDef, cube);
        SampleMotionLock.create(ground, linear, true, true, true, false, B3.b3Quat_identity);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.name = "full";
        bodyDef.position = new b3Pos(0.0f, 1.0f, 2.0f);
        bodyDef.fixedRotation = true;
        b3BodyId full = createBox(world, bodyDef, shapeDef, cube);
        SampleMotionLock.create(ground, full, true, true, true, false, B3.b3Quat_identity);

        bodyDef = b3DefaultBodyDef();
        bodyDef.name = "static";
        bodyDef.position = new b3Pos(0.0f, 1.0f, -3.0f);
        createBox(world, bodyDef, shapeDef, cube);
        return new SampleScene("lock-mixing", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static b3BodyId createBox(b3WorldId world, b3BodyDef bodyDef, b3ShapeDef shapeDef,
            b3BoxHull cube) {
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, shapeDef, cube.base);
        return body;
    }
}
