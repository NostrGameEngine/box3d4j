package org.box3d4j.samples;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3_dynamicBody;

import org.box3d4j.b3BodyDef;
import org.box3d4j.b3BodyId;
import org.box3d4j.b3BoxHull;
import org.box3d4j.b3Pos;
import org.box3d4j.b3ShapeDef;
import org.box3d4j.b3WorldDef;
import org.box3d4j.b3WorldId;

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
        addGround(world, 20.0f);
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
        bodyDef.motionLocks.angularX = true;
        bodyDef.motionLocks.angularZ = true;
        createBox(world, bodyDef, shapeDef, cube);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.name = "linear xyz";
        bodyDef.position = new b3Pos(-2.0f, 2.0f, 0.0f);
        bodyDef.motionLocks.linearX = true;
        bodyDef.motionLocks.linearY = true;
        bodyDef.motionLocks.linearZ = true;
        createBox(world, bodyDef, shapeDef, cube);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.name = "full";
        bodyDef.position = new b3Pos(0.0f, 1.0f, 2.0f);
        bodyDef.motionLocks.linearX = true;
        bodyDef.motionLocks.linearY = true;
        bodyDef.motionLocks.linearZ = true;
        bodyDef.motionLocks.angularX = true;
        bodyDef.motionLocks.angularY = true;
        bodyDef.motionLocks.angularZ = true;
        createBox(world, bodyDef, shapeDef, cube);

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

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
