package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Continuous / Spinning Stick from {@code sample_continuous.cpp}.
 */
public final class SpinningStick {
    private SpinningStick() {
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

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, 0.5f, 0.0f);
        b3BodyId wall = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateHullShape(wall, shapeDef, b3MakeBoxHull(0.125f, 0.5f, 10.0f).base);

        SampleRandom random = new SampleRandom(12345);
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 20.0f, 0.5f);
        bodyDef.linearVelocity = new b3Vec3(0.0f, -100.0f, 0.0f);
        bodyDef.angularVelocity = random.vector(new b3Vec3(-50.0f, -50.0f, -50.0f),
                new b3Vec3(50.0f, 50.0f, 50.0f));
        b3BodyId stick = b3CreateBody(world, bodyDef);
        shapeDef.baseMaterial.rollingResistance = 0.1f;
        b3CreateHullShape(stick, shapeDef, b3MakeBoxHull(2.0f, 0.1f, 0.1f).base);
        return new SampleScene("spinning-stick", world, stick);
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
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
