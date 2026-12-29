package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Continuous / Thin Wall from {@code sample_continuous.cpp}. */
public final class ThinWall {
    private ThinWall() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 40.0f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        bodyDef.position = new b3Pos(0.0f, 10.0f, 0.0f);
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 90.0f * B3_DEG_TO_RAD);
        b3BodyId wall = b3CreateBody(world, bodyDef);
        b3CreateHullShape(wall, shapeDef, b3MakeBoxHull(10.0f, 0.1f, 10.0f).base);

        bodyDef.type = b3_dynamicBody;
        bodyDef.rotation = b3Quat_identity;
        shapeDef.baseMaterial.rollingResistance = 0.1f;
        bodyDef.position = new b3Pos(-5.0f, 10.0f, 20.0f);
        bodyDef.linearVelocity = new b3Vec3(0.0f, 0.0f, -180.0f);
        bodyDef.angularVelocity = new b3Vec3(20.0f, 0.0f, 0.0f);
        b3BodyId sphereBody = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(sphereBody, shapeDef, new b3Sphere(b3Vec3_zero, 0.1f));

        bodyDef.position = new b3Pos(0.0f, 10.0f, 20.0f);
        bodyDef.linearVelocity = new b3Vec3(0.0f, 0.0f, -180.0f);
        bodyDef.angularVelocity = new b3Vec3(20.0f, -5.0f, 0.0f);
        b3BodyId capsuleBody = b3CreateBody(world, bodyDef);
        b3Capsule capsule = new b3Capsule(new b3Vec3(-0.3f, 0.0f, 0.0f),
            new b3Vec3(0.3f, 0.0f, 0.0f), 0.1f);
        b3CreateCapsuleShape(capsuleBody, shapeDef, capsule);

        bodyDef.position = new b3Pos(5.0f, 10.0f, 20.0f);
        bodyDef.linearVelocity = new b3Vec3(0.0f, 0.0f, -180.0f);
        bodyDef.angularVelocity = new b3Vec3(20.0f, 5.0f, 0.0f);
        b3BodyId boxBody = b3CreateBody(world, bodyDef);
        b3CreateHullShape(boxBody, shapeDef, b3MakeBoxHull(0.4f, 0.1f, 0.1f).base);
        return new SampleScene("thin-wall", world, sphereBody);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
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
