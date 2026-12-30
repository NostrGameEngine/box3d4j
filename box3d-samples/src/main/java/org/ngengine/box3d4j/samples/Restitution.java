package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct sphere-mode port of Shapes / Restitution from {@code sample_shapes.cpp}.
 */
public final class Restitution {
    private static final int COUNT = 40;

    private Restitution() {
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

        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.name = "ground";
        groundDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(50.0f, 1.0f, 50.0f).base);

        b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.5f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        float restitutionStep = 1.0f / (COUNT - 1);
        float x = -(COUNT - 1);
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < COUNT; ++i) {
            bodyDef.position = new b3Pos(x, 40.0f, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, shapeDef, sphere);
            if (i == COUNT - 1) {
                focus = body;
            }
            shapeDef.baseMaterial.restitution += restitutionStep;
            x += 2.0f;
        }
        return new SampleScene("restitution", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }
}
