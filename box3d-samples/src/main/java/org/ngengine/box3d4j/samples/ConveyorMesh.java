package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorAqua;
import static org.ngengine.box3d4j.B3.b3_colorBlueViolet;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorGreenYellow;
import static org.ngengine.box3d4j.B3.b3_colorHoneyDew;
import static org.ngengine.box3d4j.B3.b3_colorHotPink;
import static org.ngengine.box3d4j.B3.b3_colorIndianRed;
import static org.ngengine.box3d4j.B3.b3_colorIndigo;
import static org.ngengine.box3d4j.B3.b3_colorIvory;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3MeshTriangle;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct embedded-asset setup port of Shapes / Conveyor Mesh.
 */
public final class ConveyorMesh {
    private static final float[][] VERTICES = {
            { 2.168610f, 1.0f, -8.647873f }, { 2.168610f, -1.0f, -8.647873f }, { 2.076996f, 1.0f, 7.657975f },
            { 2.076996f, -1.0f, 7.657975f },
            { -4.037379f, 1.0f, -13.208730f }, { -4.037379f, -1.0f, -13.208730f },
            { -4.037379f, 1.0f, 13.208730f }, { -4.037379f, -1.0f, 13.208730f },
            { 7.006480f, -1.0f, 16.726564f }, { 7.006480f, 1.0f, 16.726564f }, { 6.719464f, 1.0f, 9.863844f },
            { 6.719464f, -1.0f, 9.863844f },
            { 16.463598f, -1.0f, 12.302612f }, { 16.463598f, 1.0f, 12.302612f },
            { 10.010764f, 1.0f, 7.959058f }, { 10.010764f, -1.0f, 7.959058f },
            { 16.463598f, -1.0f, -11.446518f }, { 16.463598f, 1.0f, -11.446518f },
            { 9.855768f, 1.0f, -7.927011f }, { 9.855768f, -1.0f, -7.927011f },
            { 7.919923f, -1.0f, -16.801933f }, { 7.919923f, 1.0f, -16.801933f },
            { 6.476316f, 1.0f, -9.520320f }, { 6.476316f, -1.0f, -9.520320f }
    };
    private static final int[] INDICES = {
            4, 2, 0, 3, 8, 7, 6, 5, 7, 5, 3, 7, 0, 3, 1, 1, 20, 23, 2, 9, 10, 2, 11, 3,
            7, 9, 6, 8, 15, 12, 14, 17, 18, 10, 15, 11, 9, 14, 10, 8, 13, 9, 19, 20, 16, 12, 17, 13,
            15, 16, 12, 14, 19, 15, 18, 23, 19, 18, 21, 22, 16, 21, 17, 0, 21, 4, 1, 22, 0, 4, 20, 5,
            4, 6, 2, 3, 11, 8, 6, 4, 5, 5, 1, 3, 0, 2, 3, 1, 5, 20, 2, 6, 9, 2, 10, 11,
            7, 8, 9, 8, 11, 15, 14, 13, 17, 10, 14, 15, 9, 13, 14, 8, 12, 13, 19, 23, 20, 12, 16, 17,
            15, 19, 16, 14, 18, 19, 18, 22, 23, 18, 17, 21, 16, 20, 21, 0, 22, 21, 1, 23, 22, 4, 21, 20
    };

    private ConveyorMesh() {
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
        b3Vec3[] vertices = new b3Vec3[VERTICES.length];
        for (int i = 0; i < vertices.length; ++i) {
            vertices[i] = new b3Vec3(VERTICES[i][0], VERTICES[i][1], VERTICES[i][2]);
        }
        byte[] materialIndices = new byte[INDICES.length / 3];
        materialIndices[0] = 1;
        materialIndices[4] = 1;
        materialIndices[9] = 2;
        materialIndices[12] = 2;
        materialIndices[21] = 3;
        materialIndices[38] = 3;
        materialIndices[43] = 4;
        materialIndices[46] = 4;
        materialIndices[30] = 5;
        materialIndices[33] = 5;
        materialIndices[18] = 6;
        materialIndices[24] = 6;
        b3MeshDef meshDef = new b3MeshDef();
        meshDef.vertices = vertices;
        meshDef.vertexCount = vertices.length;
        meshDef.indices = INDICES.clone();
        meshDef.triangleCount = INDICES.length / 3;
        meshDef.materialIndices = materialIndices;
        meshDef.useMedianSplit = true;
        meshDef.identifyEdges = true;
        meshDef.weldVertices = true;
        meshDef.weldTolerance = 0.002f;
        b3MeshData mesh = b3CreateMesh(meshDef, null, 0);

        b3Vec3[] velocities = {
                new b3Vec3(), new b3Vec3(0.7f, 0.0f, -0.2f), new b3Vec3(0.6f, 0.0f, 0.4f),
                new b3Vec3(0.0f, 0.0f, 1.3f), new b3Vec3(-0.6f, 0.0f, 0.4f),
                new b3Vec3(-0.75f, 0.0f, -0.4f), new b3Vec3(0.0f, 0.0f, -1.3f)
        };
        int[] colors = { b3_colorGreen, b3_colorGreenYellow, b3_colorHoneyDew, b3_colorHotPink,
                b3_colorIndianRed, b3_colorIndigo, b3_colorIvory };
        b3SurfaceMaterial[] materials = new b3SurfaceMaterial[7];
        for (int i = 0; i < materials.length; ++i) {
            materials[i] = b3DefaultSurfaceMaterial();
            materials[i].friction = 0.8f;
            materials[i].tangentVelocity = b3MulSV(2.0f, velocities[i]);
            materials[i].customColor = colors[i];
        }
        b3BodyDef meshBodyDef = b3DefaultBodyDef();
        meshBodyDef.position = new b3Pos(0.0f, 0.5f, 6.0f);
        meshBodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI);
        b3WorldTransform meshTransform = new b3WorldTransform(meshBodyDef.position,
                meshBodyDef.rotation);
        b3BodyId meshBody = b3CreateBody(world, meshBodyDef);
        b3ShapeDef meshShapeDef = b3DefaultShapeDef();
        meshShapeDef.materials = materials;
        meshShapeDef.materialCount = materials.length;
        b3CreateMeshShape(meshBody, meshShapeDef, mesh, b3Vec3_one);

        b3HullData cylinder = b3CreateCylinder(0.3f, 0.15f, 0.0f, 32);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = null;
        for (int i = 0; i < 20; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(-8.5f + 0.9f * i, 1.5f, -5.5f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            if (focus == null) {
                focus = body;
            }
            b3CreateHullShape(body, shapeDef, cylinder);
        }

        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            for (int i = 0; i < mesh.triangleCount; ++i) {
                b3MeshTriangle triangle = mesh.triangles[i];
                b3Vec3 v1 = mesh.vertices[triangle.index1];
                b3Vec3 v2 = mesh.vertices[triangle.index2];
                b3Vec3 v3 = mesh.vertices[triangle.index3];
                b3Vec3 normal = b3Normalize(b3Cross(b3Sub(v2, v1), b3Sub(v3, v1)));
                if (normal.y < 0.9f) {
                    continue;
                }

                b3Vec3 centroid = b3MulSV(1.0f / 3.0f, b3Add(v1, b3Add(v2, v3)));
                b3Pos point = b3TransformWorldPoint(meshTransform, centroid);
                sink.text(point, Integer.toString(i), b3_colorAqua);

                int materialIndex = Byte.toUnsignedInt(mesh.materialIndices[i]);
                b3Vec3 velocity = b3RotateVector(meshTransform.q, velocities[materialIndex]);
                sink.line(point, b3OffsetPos(point, velocity), b3_colorBlueViolet);
            }
            SampleOverlaySupport.drawAxes(sink, b3WorldTransform_identity, 0.5f);
        };
        return new SampleScene("conveyor-mesh", world, focus, null, null, List.of(), true,
                () -> {
                    b3DestroyMesh(mesh);
                    b3DestroyHull(cylinder);
                }, overlay);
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
