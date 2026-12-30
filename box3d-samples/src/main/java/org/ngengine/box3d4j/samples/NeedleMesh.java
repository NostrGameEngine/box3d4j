package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3CosSin;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Continuous / Needle Mesh from {@code sample_continuous.cpp}.
 */
public final class NeedleMesh {
    private NeedleMesh() {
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

        b3MeshData[] needles = {
                createNeedle(0.99f, 0.1f, new b3Vec3(0.2f, 0.0f, 0.2f), 8),
                createNeedle(1.01f, 0.1f, new b3Vec3(0.2f, 0.0f, -0.2f), 8),
                createNeedle(0.98f, 0.1f, new b3Vec3(-0.2f, 0.0f, -0.2f), 8),
                createNeedle(1.02f, 0.1f, new b3Vec3(-0.2f, 0.0f, 0.2f), 8)
        };
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        for (b3MeshData needle : needles) {
            b3CreateMeshShape(ground, shapeDef, needle, b3Vec3_one);
            b3DestroyMesh(needle);
        }

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 5.0f, 0.0f);
        bodyDef.linearVelocity = new b3Vec3(0.0f, -10.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, shapeDef, b3MakeBoxHull(0.3f, 0.01f, 0.3f).base);
        return new SampleScene("needle-mesh", world, body);
    }

    static b3MeshData createNeedle(float height, float radius, b3Vec3 center, int slices) {
        b3Vec3[] vertices = new b3Vec3[slices + 1];
        vertices[0] = b3Add(new b3Vec3(0.0f, height, 0.0f), center);
        float alpha = 0.0f;
        float deltaAlpha = 2.0f * B3_PI / slices;
        for (int index = 1; index < vertices.length; ++index) {
            b3CosSin cs = b3ComputeCosSin(alpha);
            vertices[index] = b3Add(new b3Vec3(radius * cs.cosine, 0.0f,
                    radius * cs.sine), center);
            alpha += deltaAlpha;
        }

        int[] indices = new int[3 * slices];
        int index1 = vertices.length - 1;
        for (int index = 0; index < slices; ++index) {
            int index2 = index + 1;
            indices[3 * index] = 0;
            indices[3 * index + 1] = index2;
            indices[3 * index + 2] = index1;
            index1 = index2;
        }
        b3MeshDef def = new b3MeshDef();
        def.vertices = vertices;
        def.vertexCount = vertices.length;
        def.indices = indices;
        def.triangleCount = slices;
        def.useMedianSplit = true;
        return b3CreateMesh(def, null, 0);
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
