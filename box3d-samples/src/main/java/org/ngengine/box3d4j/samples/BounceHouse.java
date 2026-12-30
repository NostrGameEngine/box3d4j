package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Continuous / Bounce House from {@code sample_continuous.cpp}.
 */
public final class BounceHouse {
    private BounceHouse() {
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
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        addWall(ground, shapeDef, new b3Vec3(10.0f, 5.0f, 0.0f), 0.1f, 5.0f, 10.0f);
        addWall(ground, shapeDef, new b3Vec3(-10.0f, 5.0f, 0.0f), 0.1f, 5.0f, 10.0f);
        addWall(ground, shapeDef, new b3Vec3(0.0f, 5.0f, -10.0f), 10.0f, 5.0f, 0.1f);
        addWall(ground, shapeDef, new b3Vec3(0.0f, 5.0f, 10.0f), 10.0f, 5.0f, 0.1f);

        bodyDef.type = b3_dynamicBody;
        bodyDef.gravityScale = 0.0f;
        bodyDef.position = new b3Pos(-8.0f, 4.0f, 0.0f);
        bodyDef.linearVelocity = new b3Vec3(120.0f, 0.0f, 120.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        shapeDef.baseMaterial.friction = 0.0f;
        shapeDef.baseMaterial.restitution = 1.0f;
        b3CreateSphereShape(body, shapeDef, new b3Sphere(b3Vec3_zero, 0.5f));

        b3DestroyMesh(b3CreateBoxMesh(b3Vec3_zero, new b3Vec3(0.8f, 0.4f, 0.4f), true));
        return new SampleScene("bounce-house", world, body);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void addWall(b3BodyId body, b3ShapeDef shapeDef, b3Vec3 center,
            float x, float y, float z) {
        b3Transform transform = new b3Transform(center, b3Quat_identity);
        b3CreateHullShape(body, shapeDef, b3MakeTransformedBoxHull(x, y, z, transform).base);
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
