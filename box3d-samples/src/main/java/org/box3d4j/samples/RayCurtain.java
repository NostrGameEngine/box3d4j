package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Collision / Ray Curtain from {@code sample_collision.cpp}. */
public final class RayCurtain {
    private RayCurtain() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);

        b3HullData box = b3MakeBoxHull(0.6f, 0.6f, 0.6f).base;
        b3MeshData mesh = b3CreateTorusMesh(10, 12, 0.65f, 0.35f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_kinematicBody;
        bodyDef.angularVelocity = new b3Vec3(0.8f, 0.4f, 0.8f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();

        bodyDef.position = new b3Pos(-6.0f, 3.0f, 0.0f);
        b3BodyId sphereBody = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(sphereBody, shapeDef, new b3Sphere(b3Vec3_zero, 0.9f));

        bodyDef.position = new b3Pos(-2.0f, 3.0f, 0.0f);
        b3BodyId capsuleBody = b3CreateBody(world, bodyDef);
        b3Capsule capsule = new b3Capsule(new b3Vec3(-0.5f, 0.0f, 0.0f),
            new b3Vec3(0.5f, 0.0f, 0.0f), 0.8f);
        b3CreateCapsuleShape(capsuleBody, shapeDef, capsule);

        bodyDef.position = new b3Pos(2.0f, 3.0f, 0.0f);
        b3BodyId hullBody = b3CreateBody(world, bodyDef);
        b3CreateHullShape(hullBody, shapeDef, box);

        bodyDef.position = new b3Pos(6.0f, 3.0f, 0.0f);
        b3BodyId meshBody = b3CreateBody(world, bodyDef);
        b3CreateMeshShape(meshBody, shapeDef, mesh, b3Vec3_one);
        b3DestroyMesh(mesh);

        return new SampleScene("ray-curtain", world, meshBody);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }
}
