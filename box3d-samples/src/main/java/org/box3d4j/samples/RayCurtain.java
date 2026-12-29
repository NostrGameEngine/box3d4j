package org.box3d4j.samples;

import static org.box3d4j.B3.b3CreateBody;
import static org.box3d4j.B3.b3CreateCapsuleShape;
import static org.box3d4j.B3.b3CreateHullShape;
import static org.box3d4j.B3.b3CreateMeshShape;
import static org.box3d4j.B3.b3CreateSphereShape;
import static org.box3d4j.B3.b3CreateTorusMesh;
import static org.box3d4j.B3.b3CreateWorld;
import static org.box3d4j.B3.b3DefaultBodyDef;
import static org.box3d4j.B3.b3DefaultShapeDef;
import static org.box3d4j.B3.b3DefaultWorldDef;
import static org.box3d4j.B3.b3DestroyMesh;
import static org.box3d4j.B3.b3MakeBoxHull;
import static org.box3d4j.B3.b3Vec3_one;
import static org.box3d4j.B3.b3Vec3_zero;
import static org.box3d4j.B3.b3_kinematicBody;

import org.box3d4j.b3BodyDef;
import org.box3d4j.b3BodyId;
import org.box3d4j.b3Capsule;
import org.box3d4j.b3HullData;
import org.box3d4j.b3MeshData;
import org.box3d4j.b3Pos;
import org.box3d4j.b3ShapeDef;
import org.box3d4j.b3Sphere;
import org.box3d4j.b3Vec3;
import org.box3d4j.b3WorldDef;
import org.box3d4j.b3WorldId;

/**
 * Direct setup port of Collision / Ray Curtain from {@code sample_collision.cpp}.
 */
public final class RayCurtain {
    private RayCurtain() {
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
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }
}
