package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_colorMagenta;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of Issues / Capsule Mesh.
 */
public final class IssueCapsuleMesh {
    private IssueCapsuleMesh() {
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

        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3CreateHullShape(ground, b3DefaultShapeDef(),
                b3MakeBoxHull(50.0f, 0.1f, 50.0f).base);

        b3MeshData building = ObjMeshLoader.createMeshData(
                "data/meshes/building.obj", 1.0f, false, false, true, true);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, 0.1f, 0.0f);
        b3BodyId buildingBody = b3CreateBody(world, bodyDef);
        b3CreateMeshShape(buildingBody, b3DefaultShapeDef(), building, b3Vec3_one);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 4.0f, 10.0f);
        bodyDef.fixedRotation = true;
        bodyDef.enableSleep = false;
        bodyDef.enableContactRecycling = false;
        b3BodyId capsuleBody = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.3f;
        shapeDef.baseMaterial.customColor = b3_colorMagenta;
        b3CreateCapsuleShape(capsuleBody, shapeDef, new b3Capsule(
                new b3Vec3(0.0f, -0.5f, 0.0f),
                new b3Vec3(0.0f, 0.5f, 0.0f), 0.3f));
        return new SampleScene("issue-capsule-mesh", world, capsuleBody, null,
                null, java.util.List.of(), true, () -> b3DestroyMesh(building));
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
