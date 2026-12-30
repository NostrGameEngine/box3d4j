// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetContactData;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3ToVec3;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3ContactData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Wedged Sphere sample from Box3D.
 */
final class WedgedSphere extends LiveSample {
    private b3MeshData mesh;
    private b3BodyId groundId;
    private b3BodyId bodyId;
    private int subdivisions;
    private int triangleCount;
    private int buildStep;
    private int sleepStep;
    private int maxManifoldCount;
    private float fit;
    private float radius;
    private float inscribedRadius;
    private float maxOffset;
    private float maxSpeed;
    private int stepCount;

    static SampleScene create(WorldDebugHooks hooks) {
        return new WedgedSphere(hooks).scene("wedged-sphere");
    }

    private WedgedSphere(WorldDebugHooks hooks) {
        super(hooks);

        mesh = null;
        groundId = b3_nullBodyId;
        bodyId = b3_nullBodyId;
        subdivisions = 3;
        fit = 5.0f;

        build();
        controls.add(SampleControl.decimal(
                "subdivisions", "Subdivisions", () -> (float) subdivisions, (Float value) -> {
                    subdivisions = value.intValue();
                    build();
                }, 2, 5, 1, 0));
        controls.add(SampleControl.decimal("fit", "Fit (mm)", () -> fit, (Float value) -> {
            fit = value;
            build();
        }, -20, 20, 1, 0));
        controls.add(SampleControl.action("kick", "Kick", () -> {
            b3Body_SetLinearVelocity(bodyId, new b3Vec3(6, 7, 3.9f));
            b3Body_SetAwake(bodyId, true);
            sleepStep = -1;
        }));
    }

    private static void subdivide(List<b3Vec3> vertices, b3Vec3 a, b3Vec3 b, b3Vec3 c, int depth) {
        if (depth == 0) {
            vertices.add(a);
            vertices.add(b);
            vertices.add(c);
            return;
        }

        b3Vec3 ab = b3Normalize(b3Add(a, b));
        b3Vec3 bc = b3Normalize(b3Add(b, c));
        b3Vec3 ca = b3Normalize(b3Add(c, a));
        subdivide(vertices, a, ab, ca, depth - 1);
        subdivide(vertices, ab, b, bc, depth - 1);
        subdivide(vertices, ca, bc, c, depth - 1);
        subdivide(vertices, ab, bc, ca, depth - 1);
    }

    private void build() {
        if (bodyId.index1 != 0) {
            b3DestroyBody(bodyId);
            b3DestroyBody(groundId);
            b3DestroyMesh(mesh);
        }

        // Unit icosphere as a triangle soup, welded by the mesh builder
        float t = 0.5f * (1.0f + (float) Math.sqrt(5.0f));
        b3Vec3[] corners = {
                new b3Vec3(-1.0f, t, 0.0f),
                new b3Vec3(1.0f, t, 0.0f),
                new b3Vec3(-1.0f, -t, 0.0f),
                new b3Vec3(1.0f, -t, 0.0f),
                new b3Vec3(0.0f, -1.0f, t),
                new b3Vec3(0.0f, 1.0f, t),
                new b3Vec3(0.0f, -1.0f, -t),
                new b3Vec3(0.0f, 1.0f, -t),
                new b3Vec3(t, 0.0f, -1.0f),
                new b3Vec3(t, 0.0f, 1.0f),
                new b3Vec3(-t, 0.0f, -1.0f),
                new b3Vec3(-t, 0.0f, 1.0f),
        };

        int[][] faces = {
                {0, 11, 5},
                {0, 5, 1},
                {0, 1, 7},
                {0, 7, 10},
                {0, 10, 11},
                {1, 5, 9},
                {5, 11, 4},
                {11, 10, 2},
                {10, 7, 6},
                {7, 1, 8},
                {3, 9, 4},
                {3, 4, 2},
                {3, 2, 6},
                {3, 6, 8},
                {3, 8, 9},
                {4, 9, 5},
                {2, 4, 11},
                {6, 2, 10},
                {8, 6, 7},
                {9, 8, 1},
        };

        List<b3Vec3> vertices = new ArrayList<>();
        for (int i = 0; i < 20; ++i) {
            subdivide(vertices, b3Normalize(corners[faces[i][0]]), b3Normalize(corners[faces[i][1]]),
                    b3Normalize(corners[faces[i][2]]), subdivisions);
        }

        triangleCount = (int) vertices.size() / 3;

        // The flat faces sit inside the unit sphere. The closest one bounds the largest sphere that fits.
        inscribedRadius = 1.0f;
        int[] indices = new int[vertices.size()];
        for (int i = 0; i < triangleCount; ++i) {
            b3Vec3 a = vertices.get(3 * i + 0);
            b3Vec3 b = vertices.get(3 * i + 1);
            b3Vec3 c = vertices.get(3 * i + 2);
            b3Vec3 normal = b3Normalize(b3Cross(b3Sub(b, a), b3Sub(c, a)));
            inscribedRadius = b3MinFloat(inscribedRadius, b3AbsFloat(b3Dot(normal, a)));

            // Reverse the winding so the triangles face the center
            indices[3 * i + 0] = 3 * i + 0;
            indices[3 * i + 1] = 3 * i + 2;
            indices[3 * i + 2] = 3 * i + 1;
        }

        b3MeshDef meshDef = new b3MeshDef();
        meshDef.vertices = vertices.toArray(new b3Vec3[0]);
        meshDef.indices = indices;
        meshDef.vertexCount = (int) vertices.size();
        meshDef.triangleCount = triangleCount;
        meshDef.weldVertices = true;
        meshDef.weldTolerance = 1.0e-4f;
        meshDef.identifyEdges = true;
        mesh = b3CreateMesh(meshDef, null, 0);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        groundId = b3CreateBody(world, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateMeshShape(groundId, shapeDef, mesh, b3Vec3_one);

        bodyDef.type = b3_dynamicBody;
        bodyId = b3CreateBody(world, bodyDef);

        radius = inscribedRadius + 0.001f * fit;
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, radius);
        b3CreateSphereShape(bodyId, shapeDef, sphere);

        buildStep = stepCount;
        sleepStep = -1;
        maxManifoldCount = 0;
        maxOffset = 0.0f;
        maxSpeed = 0.0f;
        focus(bodyId);
    }

    @Override
    void after(float dt) {
        if (dt <= 0) {
            return;
        }
        stepCount++;
        b3ContactData[] contacts = new b3ContactData[1];
        if (b3Body_GetContactData(bodyId, contacts, 1) > 0) {
            maxManifoldCount = Math.max(maxManifoldCount, contacts[0].manifoldCount);
        }
        float speed = b3Length(b3Body_GetLinearVelocity(bodyId))
                + radius * b3Length(b3Body_GetAngularVelocity(bodyId));
        maxSpeed = Math.max(speed, maxSpeed);
        maxOffset = Math.max(maxOffset, b3Length(b3ToVec3(b3Body_GetPosition(bodyId))));
        if (!b3Body_IsAwake(bodyId) && sleepStep < 0) {
            sleepStep = stepCount - buildStep;
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        sink.text(new b3Pos(0, 1.3f, 0),
                triangleCount + " triangles, max speed " + maxSpeed + ", offset " + maxOffset + ", manifolds "
                        + maxManifoldCount + ", sleep " + sleepStep,
                b3_colorWhite);
    }
}
