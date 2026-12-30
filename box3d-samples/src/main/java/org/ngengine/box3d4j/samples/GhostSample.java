// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Body_GetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetContactCapacity;
import static org.ngengine.box3d4j.B3.b3Body_GetContactData;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalRotationalInertia;
import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3InvRotateVector;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3MulSub;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_GetType;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3ToVec3;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_featureEdge1;
import static org.ngengine.box3d4j.B3.b3_featureEdge2;
import static org.ngengine.box3d4j.B3.b3_featureEdge3;
import static org.ngengine.box3d4j.B3.b3_featureTriangleFace;
import static org.ngengine.box3d4j.B3.b3_featureVertex1;
import static org.ngengine.box3d4j.B3.b3_featureVertex2;
import static org.ngengine.box3d4j.B3.b3_featureVertex3;
import static org.ngengine.box3d4j.B3.b3_meshShape;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import java.util.Arrays;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3ContactData;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Manifold;
import org.ngengine.box3d4j.b3ManifoldPoint;
import org.ngengine.box3d4j.b3Matrix3;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3MeshTriangle;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Builds indexed test courses and checks contact normals against all triangles incident to a feature.
 */
abstract class GhostSample extends LiveSample {
    static final int BOX = 0;
    static final int CYLINDER = 1;
    static final int SPHERE = 2;
    static final int CAPSULE = 3;
    private final b3HullData cylinder = b3CreateCylinder(0.4f, 0.4f, -0.2f, 16);
    private b3BodyId groundId = new b3BodyId();
    private b3MeshData mesh;
    private b3Vec3[] triangleNormals;
    private int[] edgeNeighbors;
    private int[][] vertexTriangles;
    float toleranceDegrees = 5;
    private float cosTolerance;
    private float sinTolerance;
    boolean drawGhosts = true;
    private final b3Pos[] markers = new b3Pos[256];
    private final b3Vec3[] normals = new b3Vec3[256];
    private int manifoldCount;
    private final int[] classes = new int[4];
    private int markerCount;
    private b3ContactData[] contacts = new b3ContactData[4];
    int ghostCount;
    int vertexGhosts;
    int probe;
    b3BodyId probeId = new b3BodyId();
    b3Pos center;
    int runSteps;
    int runCount;
    float speed;
    float yaw;
    float offset;
    float cellSize;
    int diagonal;
    int seed;

    GhostSample(WorldDebugHooks hooks) {
        super(hooks);
    }

    final void diagnostics() {
        controls.add(SampleControl.decimal("toleranceDegrees", "Normal tolerance",
                () -> toleranceDegrees, (Float value) -> { toleranceDegrees = value; }, 0, 20, 0.5f, 2));
        controls.add(SampleControl.toggle(
                "drawGhosts", "Draw ghosts", () -> drawGhosts, (Boolean value) -> drawGhosts = value));
        controls.add(SampleControl.action("resetCounters", "Reset counters", this::clear));
    }

    void clear() {
        runCount = 0;
        ghostCount = 0;
        markerCount = 0;
        manifoldCount = 0;
        Arrays.fill(classes, 0);
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        if (drawGhosts) {
            for (int i = 0; i < Math.min(markerCount, markers.length); i++) {
                sink.point(markers[i], 5, b3_colorRed);
                sink.line(markers[i], b3OffsetPos(markers[i], b3MulSV(0.4f, normals[i])), b3_colorRed);
            }
        }
        b3Pos label = center == null ? new b3Pos(0, 3, 0) : b3OffsetPos(center, b3Vec3_axisY);
        sink.text(label,
                "Ghosts " + ghostCount + " / " + manifoldCount + "  Face " + classes[0] + "  Edge "
                        + classes[1] + "  Vertex " + classes[2],
                b3_colorWhite);
    }

    final float nextUnit() {
        seed = 1664525 * seed + 1013904223;
        return (seed >>> 8) / 16777216f;
    }

    static float[] samples(float low, float high, int count) {
        float[] values = new float[count + 1];
        for (int i = 0; i <= count; i++) {
            values[i] = low + (high - low) * i / count;
        }
        return values;
    }
    interface Height {
        float at(int i, int j);
    }

    final void grid(float[] xs, float[] zs, Height height, int mode) {
        int stride = zs.length;
        b3Vec3[] vertices = new b3Vec3[xs.length * stride];
        int[] indices = new int[(xs.length - 1) * (stride - 1) * 6];
        int cursor = 0;
        for (int i = 0; i < xs.length; i++) {
            for (int j = 0; j < stride; j++) {
                int a = i * stride + j;
                vertices[a] = new b3Vec3(xs[i], height.at(i, j), zs[j]);
                if (i + 1 == xs.length || j + 1 == stride) {
                    continue;
                }
                int b = a + 1;
                int c = b + stride;
                int d = a + stride;
                boolean forward = mode == 0 || (mode == 2 && ((i + j) & 1) == 0);
                indices[cursor++] = a;
                indices[cursor++] = b;
                indices[cursor++] = forward ? c : d;
                indices[cursor++] = forward ? c : b;
                indices[cursor++] = forward ? d : c;
                indices[cursor++] = forward ? a : d;
            }
        }
        createGround(vertices, indices);
    }

    final void createGround(b3Vec3[] vertices, int[] indices) {
        if (groundId.index1 != 0) {
            b3DestroyBody(groundId);
        }
        b3MeshDef def = new b3MeshDef();
        def.vertices = vertices;
        def.vertexCount = vertices.length;
        def.indices = indices;
        def.triangleCount = indices.length / 3;
        def.useMedianSplit = true;
        def.identifyEdges = true;
        b3MeshData data = b3CreateMesh(def, null, 0);
        groundId = body(b3_staticBody, new b3Pos());
        b3CreateMeshShape(groundId, b3DefaultShapeDef(), data, b3Vec3_one);
        track(data);
        clear();
    }

    final void track(b3MeshData data) {
        mesh = data;
        // Store triangle incidence in two passes so the fine mesh needs no per-edge objects.
        vertexTriangles = new int[mesh.vertexCount][];
        int[] counts = new int[mesh.vertexCount];
        for (b3MeshTriangle t : mesh.triangles) {
            counts[t.index1]++;
            counts[t.index2]++;
            counts[t.index3]++;
        }
        for (int i = 0; i < counts.length; i++) {
            vertexTriangles[i] = new int[counts[i]];
        }
        triangleNormals = new b3Vec3[mesh.triangleCount];
        edgeNeighbors = new int[mesh.triangleCount * 3];
        Arrays.fill(edgeNeighbors, -1);
        for (int i = 0; i < mesh.triangleCount; i++) {
            b3MeshTriangle t = mesh.triangles[i];
            vertexTriangles[t.index1][--counts[t.index1]] = i;
            vertexTriangles[t.index2][--counts[t.index2]] = i;
            vertexTriangles[t.index3][--counts[t.index3]] = i;
            triangleNormals[i] =
                    normal(mesh.vertices[t.index1], mesh.vertices[t.index2], mesh.vertices[t.index3]);
        }
        for (int i = 0; i < mesh.triangleCount; i++) {
            b3MeshTriangle t = mesh.triangles[i];
            neighbor(i, 0, t.index1, t.index2);
            neighbor(i, 1, t.index2, t.index3);
            neighbor(i, 2, t.index3, t.index1);
        }
    }

    private void neighbor(int triangle, int edge, int a, int b) {
        int found = -1;
        for (int j : vertexTriangles[a]) {
            b3MeshTriangle t = mesh.triangles[j];
            if (j != triangle && (t.index1 == b || t.index2 == b || t.index3 == b)) {
                if (found != -1) {
                    return;
                }
                found = j;
            }
        }
        edgeNeighbors[3 * triangle + edge] = found;
    }

    static b3Vec3 normal(b3Vec3 a, b3Vec3 b, b3Vec3 c) {
        return b3Normalize(b3Cross(b3Sub(b, a), b3Sub(c, a)));
    }

    static b3Vec3 inward(b3Vec3 a, b3Vec3 axis, b3Vec3 opposite) {
        b3Vec3 d = b3Sub(opposite, a);
        return b3Normalize(b3MulSub(d, b3Dot(d, axis), axis));
    }

    private boolean admitsVertex(b3Vec3 normal, int vertex) {
        for (int t : vertexTriangles[vertex]) {
            if (matchesFace(normal, t)) {
                return true;
            }
        }
        b3Vec3 origin = mesh.vertices[vertex];
        for (int i : vertexTriangles[vertex]) {
            b3MeshTriangle t = mesh.triangles[i];
            for (int j : new int[] {t.index1, t.index2, t.index3}) {
                if (j != vertex
                        && b3Dot(normal, b3Normalize(b3Sub(mesh.vertices[j], origin))) > sinTolerance) {
                    return false;
                }
            }
        }
        return true;
    }

    final void launch(b3Vec3 start, b3Vec3 direction) {
        if (probeId.index1 != 0) {
            b3DestroyBody(probeId);
        }
        probeId = createProbe(probe, new b3Pos(start), direction, yaw, speed);
        focus(probeId);
        runSteps = 0;
        center = new b3Pos(start);
    }

    @Override
    void before(float dt) {
        center = b3Body_GetWorldCenter(probeId);
    }

    static boolean roller(int shape) {
        return shape == SPHERE || shape == CAPSULE;
    }

    static float radius(int shape) {
        return shape == SPHERE ? 0.25f : 0.2f;
    }

    static float getSpecificKinetic(b3BodyId bodyId) {
        b3Vec3 v = b3Body_GetLinearVelocity(bodyId);
        b3Vec3 w = b3InvRotateVector(b3Body_GetRotation(bodyId), b3Body_GetAngularVelocity(bodyId));
        b3Matrix3 inertia = b3Body_GetLocalRotationalInertia(bodyId);
        return 0.5f * b3Dot(v, v) + 0.5f * b3Dot(w, b3MulMV(inertia, w)) / b3Body_GetMass(bodyId);
    }

    static float getSpecificEnergy(b3BodyId bodyId, b3Vec3 gravity) {
        b3Vec3 center = b3ToVec3(b3Body_GetWorldCenter(bodyId));
        return getSpecificKinetic(bodyId) - b3Dot(gravity, center);
    }

    private b3BodyId createProbe(int shape, b3Pos position, b3Vec3 direction, float yawDegrees, float speed) {
        b3Quat heading = b3MakeQuatFromAxisAngle(b3Vec3_axisY, (float) Math.atan2(-direction.z, direction.x));
        b3Quat yaw = b3MakeQuatFromAxisAngle(b3Vec3_axisY, yawDegrees * B3_DEG_TO_RAD);
        boolean roller = roller(shape);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = position;
        bodyDef.rotation = roller ? heading : b3MulQuat(heading, yaw);
        bodyDef.linearVelocity = b3MulSV(speed, direction);
        if (roller) {
            bodyDef.angularVelocity = b3MulSV(speed / radius(shape), b3Cross(b3Vec3_axisY, direction));
        }

        // Recycling reuses a manifold while the body barely moves, which hides the collision under test
        bodyDef.enableContactRecycling = false;
        bodyDef.enableSleep = false;
        bodyDef.name = "probe";
        b3BodyId bodyId = b3CreateBody(world, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = roller ? 0.6f : 0.0f;

        switch (shape) {
            case BOX: {
                b3BoxHull box = b3MakeBoxHull(0.4f, 0.2f, 0.4f);
                b3CreateHullShape(bodyId, shapeDef, box.base);
            } break;

            case CYLINDER:
                b3CreateHullShape(bodyId, shapeDef, cylinder);
                break;

            case SPHERE: {
                b3Sphere sphere = new b3Sphere(b3Vec3_zero, radius(shape));
                b3CreateSphereShape(bodyId, shapeDef, sphere);
            } break;

            default: {
                // Axis across the direction of travel so it rolls
                b3Capsule capsule = new b3Capsule(
                        new b3Vec3(0.0f, 0.0f, -0.4f), new b3Vec3(0.0f, 0.0f, 0.4f), radius(shape));
                b3CreateCapsuleShape(bodyId, shapeDef, capsule);
            } break;
        }

        return bodyId;
    }

    private boolean matchesFace(b3Vec3 normal, int triangleIndex) {
        return b3Dot(normal, triangleNormals[triangleIndex]) >= cosTolerance;
    }

    private boolean admitsEdge(b3Vec3 normal, int triangleIndex, int edgeIndex) {
        int neighbor = edgeNeighbors[3 * triangleIndex + edgeIndex];
        if (matchesFace(normal, triangleIndex)
                || (neighbor != B3_NULL_INDEX && matchesFace(normal, neighbor))) {
            return true;
        }

        b3MeshTriangle[] triangles = mesh.triangles;
        b3Vec3[] vertices = mesh.vertices;
        int[] v = {triangles[triangleIndex].index1, triangles[triangleIndex].index2,
                triangles[triangleIndex].index3};
        int ia = v[edgeIndex];
        int ib = v[edgeIndex < 2 ? edgeIndex + 1 : 0];
        int ic = v[edgeIndex > 0 ? edgeIndex - 1 : 2];

        b3Vec3 a = vertices[ia];
        b3Vec3 axis = b3Normalize(b3Sub(vertices[ib], a));
        if (b3AbsFloat(b3Dot(normal, axis)) > sinTolerance) {
            return false;
        }

        if (b3Dot(normal, inward(a, axis, vertices[ic])) > sinTolerance) {
            return false;
        }

        if (neighbor != B3_NULL_INDEX) {
            int[] w = {triangles[neighbor].index1, triangles[neighbor].index2, triangles[neighbor].index3};
            for (int k = 0; k < 3; ++k) {
                if (w[k] != ia && w[k] != ib
                        && b3Dot(normal, inward(a, axis, vertices[w[k]])) > sinTolerance) {
                    return false;
                }
            }
        }

        return true;
    }

    private boolean admitsPoint(b3Vec3 normal, b3ManifoldPoint point) {
        b3MeshTriangle triangle = mesh.triangles[point.triangleIndex];
        int[] v = {triangle.index1, triangle.index2, triangle.index3};

        switch (point.triangleFeature) {
            case b3_featureTriangleFace:
                return matchesFace(normal, point.triangleIndex);

            case b3_featureEdge1:
            case b3_featureEdge2:
            case b3_featureEdge3:
                return admitsEdge(normal, point.triangleIndex, point.triangleFeature - b3_featureEdge1);

            case b3_featureVertex1:
            case b3_featureVertex2:
            case b3_featureVertex3:
                return admitsVertex(normal, v[point.triangleFeature - b3_featureVertex1]);

            default:
                // No feature was resolved, so any feature of the triangle may own the normal
                if (matchesFace(normal, point.triangleIndex)) {
                    return true;
                }

                for (int k = 0; k < 3; ++k) {
                    if (admitsEdge(normal, point.triangleIndex, k) || admitsVertex(normal, v[k])) {
                        return true;
                    }
                }

                return false;
        }
    }

    private static int classify(b3ManifoldPoint point) {
        switch (point.triangleFeature) {
            case b3_featureTriangleFace:
                return 0;

            case b3_featureEdge1:
            case b3_featureEdge2:
            case b3_featureEdge3:
                return 1;

            case b3_featureVertex1:
            case b3_featureVertex2:
            case b3_featureVertex3:
                return 2;

            default:
                return 3;
        }
    }

    final int countGhosts(b3BodyId bodyId, b3Pos center) {
        // Clustering merges manifolds whose normals agree within its threshold and hands them one normal,
        // so a point may carry a normal that far from its own feature
        float angle = toleranceDegrees * B3_DEG_TO_RAD + (float) Math.acos(0.996f);
        cosTolerance = (float) Math.cos(angle);
        sinTolerance = (float) Math.sin(angle);

        vertexGhosts = 0;
        int ghostCount = 0;

        // A pile box touches many neighbors besides the ground
        int capacity = b3Body_GetContactCapacity(bodyId);
        if (capacity > contacts.length) {
            contacts = new b3ContactData[capacity];
        }
        int contactCount = b3Body_GetContactData(bodyId, contacts, contacts.length);
        for (int i = 0; i < contactCount; ++i) {
            boolean bodyIsA = b3Shape_GetBody(contacts[i].shapeIdA).index1 == bodyId.index1;
            b3ShapeId otherId = bodyIsA ? contacts[i].shapeIdB : contacts[i].shapeIdA;
            if (b3Shape_GetType(otherId) != b3_meshShape) {
                continue;
            }

            for (int j = 0; j < contacts[i].manifoldCount; ++j) {
                b3Manifold manifold = contacts[i].manifolds[j];
                b3Vec3 normal = bodyIsA ? b3Neg(manifold.normal) : manifold.normal;

                // Speculative points that never pushed are harmless. Clustering hands every point the normal
                // of one member, so the manifold is sound if any pushing point owns that normal.
                int pushCount = 0;
                int firstPush = 0;
                boolean admitted = false;
                for (int k = 0; k < manifold.pointCount && admitted == false; ++k) {
                    b3ManifoldPoint point = manifold.points[k];
                    if (point.totalNormalImpulse <= 0.0f) {
                        continue;
                    }

                    firstPush = pushCount == 0 ? k : firstPush;
                    pushCount += 1;
                    admitted = admitsPoint(normal, point);
                }

                if (pushCount == 0) {
                    continue;
                }

                manifoldCount += 1;

                if (admitted) {
                    continue;
                }

                b3ManifoldPoint point = manifold.points[firstPush];
                int ghostClass = classify(point);
                classes[ghostClass] += 1;
                if (ghostClass == 2) {
                    vertexGhosts++;
                }
                this.ghostCount += 1;
                ghostCount += 1;

                b3Vec3 anchor = bodyIsA ? point.anchorA : point.anchorB;
                int index = markerCount++ % markers.length;
                markers[index] = b3OffsetPos(center, anchor);
                normals[index] = normal;
            }
        }

        return ghostCount;
    }
}
