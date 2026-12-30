package org.ngengine.box3d4j.samples;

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
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Continuous / Hump Mesh from {@code sample_continuous.cpp}.
 */
public final class HumpMesh {
    private HumpMesh() {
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

        b3MeshData hump = createHump(8.0f);
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateMeshShape(ground, shapeDef, hump, b3Vec3_one);
        b3DestroyMesh(hump);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 5.0f, 0.0f);
        bodyDef.linearVelocity = new b3Vec3(0.0f, -50.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, shapeDef, b3MakeBoxHull(0.5f, 0.05f, 1.0f).base);
        return new SampleScene("hump-mesh", world, body);
    }

    static b3MeshData createHump(float cellWidth) {
        b3Vec3[] vertices = new b3Vec3[6];
        int index = 0;
        float x = -0.5f * cellWidth;
        for (int ix = 0; ix <= 1; ++ix) {
            float z = -cellWidth;
            for (int iz = 0; iz <= 2; ++iz) {
                vertices[index] = new b3Vec3(x, iz == 1 ? 0.05f * cellWidth : 0.0f, z);
                z += cellWidth;
                ++index;
            }
            x += cellWidth;
        }

        int[] indices = new int[12];
        index = 0;
        for (int ix = 0; ix < 1; ++ix) {
            for (int iz = 0; iz < 2; ++iz) {
                int index1 = iz + 3 * ix;
                int index2 = index1 + 1;
                int index3 = index2 + 3;
                int index4 = index3 - 1;
                indices[index++] = index1;
                indices[index++] = index2;
                indices[index++] = index3;
                indices[index++] = index3;
                indices[index++] = index4;
                indices[index++] = index1;
            }
        }
        b3MeshDef def = new b3MeshDef();
        def.vertices = vertices;
        def.vertexCount = vertices.length;
        def.indices = indices;
        def.triangleCount = 4;
        def.useMedianSplit = true;
        def.identifyEdges = true;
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

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
