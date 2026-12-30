// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3CollideMeshAndHull;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3ComputeHullAABB;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DistanceSquared;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetHullPoints;
import static org.ngengine.box3d4j.B3.b3GetMeshTriangle;
import static org.ngengine.box3d4j.B3.b3GetMeshTriangles;
import static org.ngengine.box3d4j.B3.b3GetMeshVertices;
import static org.ngengine.box3d4j.B3.b3InvRotateVector;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3QueryMesh;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3ShapeDistance;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorDodgerBlue;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorWhite;

import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3CosSin;
import org.ngengine.box3d4j.b3DistanceInput;
import org.ngengine.box3d4j.b3DistanceOutput;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Manifold;
import org.ngengine.box3d4j.b3ManifoldPoint;
import org.ngengine.box3d4j.b3Mesh;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3MeshTriangle;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3SimplexCache;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Reference triangle distances, contact ownership and culling checks from shared/ghost_oracle.c.
 * Each scan generates the same 500 seeded box poses per surface as the native test.
 */
final class GhostOracle extends LiveSample {
    private static final int ORACLE_MAX_POINTS = 128;
    private static final int ORACLE_MAX_TRIANGLES = 256;
    private static final int ORACLE_MAX_VERTICES = 256;
    private static final int ORACLE_MAX_INDICES = 1536;
    private static final int ORACLE_MAX_MANIFOLDS = 128;
    private static final float GHOST_RAIL_HEIGHT = 0.35f;
    private static final float GHOST_RAIL_THICKNESS = 0.08f;
    private static final float ORACLE_CONTAIN_TOLERANCE = 1.0e-4f;
    private interface Height {
        float get(float x, float z);
    }

    private static final int ORACLE_FLAT = 0;
    private static final int ORACLE_FAN = 1;
    private static final int ORACLE_CREST = 2;
    private static final int ORACLE_VALLEY = 3;
    private static final int ORACLE_RIDGE = 4;
    private static final int ORACLE_SADDLE_RIDGE = 5;
    private static final int ORACLE_RAIL = 6;
    private static final int ORACLE_WAVE = 7;
    private static final int ORACLE_FACE = 0;
    private static final int ORACLE_FEATURE = 1;
    private static final int ORACLE_SHARED = 2;
    private static final int ORACLE_GHOST = 3;
    private static final class OracleBuilder {
        private final b3Vec3[] vertices = new b3Vec3[ORACLE_MAX_VERTICES];
        private final int[] indices = new int[ORACLE_MAX_INDICES];
        private int vertexCount;
        private int indexCount;
    }

    private static final class OracleRandom {
        private int state;
    }

    private static final class OraclePair {
        private int triangleIndex;
        private final b3Vec3[] vertices = new b3Vec3[3];
        private b3Vec3 faceNormal;
        private b3Vec3 meshPoint;
        private b3Vec3 hullPoint;
        private b3Vec3 normal;
        private float distance;
        private boolean owned;
        private int dominatedBy;
    }

    private static final class OraclePoint {
        private b3Vec3 point;
        private b3Vec3 meshPoint;
        private b3Vec3 normal;
        private float separation;
        private int triangleIndex;
        private int verdict;
    }

    private static final class OracleReference {
        private float distance;
        private b3Vec3 closestMeshPoint;
        private b3Vec3 closestHullPoint;
        private final OraclePair[] pairs = new OraclePair[ORACLE_MAX_TRIANGLES];
        private int pairCount;
    }

    private static final class OracleResult {
        private final OraclePoint[] points = new OraclePoint[ORACLE_MAX_POINTS];
        private int pointCount;
        private int ghostCount;
        private boolean missed;
    }

    private static final class OraclePose {
        private b3BoxHull box;
        private b3Transform transform;
        private final OracleReference reference = new OracleReference();
        private final OracleResult raw = new OracleResult();
        private final OracleResult handled = new OracleResult();
    }

    static final class OracleScan {
        int validCount;
        int rawGhostPoses;
        int ghostPoses;
        int missedPoses;
        private int firstGhost;
        private int firstMissed;
    }

    private static int addVertex(OracleBuilder builder, b3Vec3 vertex) {
        assert builder.vertexCount < ORACLE_MAX_VERTICES;
        if (builder.vertexCount == ORACLE_MAX_VERTICES) {
            return 0;
        }

        builder.vertices[builder.vertexCount] = vertex;
        return builder.vertexCount++;
    }

    private static void addTriangle(OracleBuilder builder, int a, int b, int c, b3Vec3 facing) {
        assert builder.indexCount + 3 <= ORACLE_MAX_INDICES;
        if (builder.indexCount + 3 > ORACLE_MAX_INDICES) {
            return;
        }

        b3Vec3 va = builder.vertices[a];
        b3Vec3 normal = b3Cross(b3Sub(builder.vertices[b], va), b3Sub(builder.vertices[c], va));
        if (b3Dot(normal, facing) < 0.0f) {
            int temp = b;
            b = c;
            c = temp;
        }

        builder.indices[builder.indexCount++] = a;
        builder.indices[builder.indexCount++] = b;
        builder.indices[builder.indexCount++] = c;
    }

    private static void buildGrid(
            OracleBuilder builder, int countX, int countZ, float cellSize, Height height) {
        float x0 = -0.5f * cellSize * countX;
        float z0 = -0.5f * cellSize * countZ;
        int base = builder.vertexCount;
        for (int k = 0; k <= countZ; ++k) {
            for (int i = 0; i <= countX; ++i) {
                float x = x0 + cellSize * i;
                float z = z0 + cellSize * k;
                addVertex(builder, new b3Vec3(x, height.get(x, z), z));
            }
        }

        int stride = countX + 1;
        for (int k = 0; k < countZ; ++k) {
            for (int i = 0; i < countX; ++i) {
                int a = base + k * stride + i;
                int b = a + 1;
                int c = a + stride + 1;
                int d = a + stride;
                if (((i + k) & 1) != 0) {
                    addTriangle(builder, a, d, b, b3Vec3_axisY);
                    addTriangle(builder, b, d, c, b3Vec3_axisY);
                } else {
                    addTriangle(builder, a, d, c, b3Vec3_axisY);
                    addTriangle(builder, a, c, b, b3Vec3_axisY);
                }
            }
        }
    }

    private static float flatHeight(float x, float z) {
        return 0.0f;
    }

    private static float crestHeight(float x, float z) {
        return -0.26795f * Math.abs(x);
    }

    private static float valleyHeight(float x, float z) {
        return 0.26795f * Math.abs(x);
    }

    private static float ridgeHeight(float x, float z) {
        return -Math.abs(x);
    }

    private static float waveHeight(float x, float z) {
        float s1 = b3ComputeCosSin(2.3f * x + 0.4f).sine;
        float c1 = b3ComputeCosSin(1.7f * z).cosine;
        float s2 = b3ComputeCosSin(4.1f * z - 1.3f * x).sine;
        return 0.12f * s1 * c1 + 0.05f * s2;
    }

    private static void buildFan(OracleBuilder builder) {
        int center = addVertex(builder, b3Vec3_zero);
        for (int i = 0; i < 6; ++i) {
            b3CosSin cs = b3ComputeCosSin((i + 0.5f) * B3_PI / 3.0f);
            addVertex(builder, new b3Vec3(2.0f * cs.cosine, 0.0f, 2.0f * cs.sine));
        }

        for (int i = 0; i < 6; ++i) {
            addTriangle(builder, center, 1 + i, 1 + (i + 1) % 6, b3Vec3_axisY);
        }
    }

    private static void buildSaddleRidge(OracleBuilder builder) {
        float[] xs = {-2.0f, 0.0f, 1.0f};
        float[] crests = {-0.004f, 0.0f, 0.3f};
        float[] sides = {-0.7f, -0.7f, -0.4f};
        for (int i = 0; i < 3; ++i) {
            addVertex(builder, new b3Vec3(xs[i], sides[i], -1.0f));
            addVertex(builder, new b3Vec3(xs[i], crests[i], 0.0f));
            addVertex(builder, new b3Vec3(xs[i], sides[i], 1.0f));
        }

        for (int i = 0; i < 2; ++i) {
            for (int k = 0; k < 2; ++k) {
                int a = 3 * i + k;
                addTriangle(builder, a, a + 1, a + 3, b3Vec3_axisY);
                addTriangle(builder, a + 3, a + 1, a + 4, b3Vec3_axisY);
            }
        }
    }

    private static void buildRail(OracleBuilder builder) {
        float[] sectionZ = {0.0f, 0.0f, GHOST_RAIL_THICKNESS, GHOST_RAIL_THICKNESS};
        float[] sectionY = {0.0f, GHOST_RAIL_HEIGHT, GHOST_RAIL_HEIGHT, 0.0f};
        int columns = 5;
        for (int row = 0; row < 4; ++row) {
            for (int column = 0; column < columns; ++column) {
                addVertex(builder, new b3Vec3(-0.5f + 0.25f * column, sectionY[row], sectionZ[row]));
            }
        }

        b3Vec3[] facings = {new b3Vec3(0.0f, 0.0f, -1.0f), b3Vec3_axisY, b3Vec3_axisZ};
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < columns - 1; ++column) {
                int a = columns * row + column;
                int b = a + 1;
                int c = a + columns + 1;
                int d = a + columns;
                if (((row + column) & 1) != 0) {
                    addTriangle(builder, a, d, b, facings[row]);
                    addTriangle(builder, d, c, b, facings[row]);
                } else {
                    addTriangle(builder, a, d, c, facings[row]);
                    addTriangle(builder, c, b, a, facings[row]);
                }
            }
        }
    }

    static b3MeshData createOracleMesh(int scene) {
        OracleBuilder builder = new OracleBuilder();
        builder.vertexCount = 0;
        builder.indexCount = 0;

        switch (scene) {
            case ORACLE_FLAT:
                buildGrid(builder, 6, 6, 0.5f, GhostOracle::flatHeight);
                break;
            case ORACLE_FAN:
                buildFan(builder);
                break;
            case ORACLE_CREST:
                buildGrid(builder, 8, 4, 0.5f, GhostOracle::crestHeight);
                break;
            case ORACLE_VALLEY:
                buildGrid(builder, 8, 4, 0.5f, GhostOracle::valleyHeight);
                break;
            case ORACLE_RIDGE:
                buildGrid(builder, 6, 4, 0.5f, GhostOracle::ridgeHeight);
                break;
            case ORACLE_SADDLE_RIDGE:
                buildSaddleRidge(builder);
                break;
            case ORACLE_RAIL:
                buildRail(builder);
                break;
            case ORACLE_WAVE:
                buildGrid(builder, 12, 12, 0.25f, GhostOracle::waveHeight);
                break;
            default:
                return null;
        }

        b3MeshDef def = new b3MeshDef();
        def.vertices = builder.vertices;

        def.vertexCount = builder.vertexCount;
        def.indices = builder.indices;
        def.triangleCount = builder.indexCount / 3;
        def.weldVertices = true;
        def.weldTolerance = 0.001f;
        def.identifyEdges = true;
        return b3CreateMesh(def, null, 0);
    }

    private static float randomUnit(OracleRandom random) {
        int x = random.state;
        x ^= x << 13;
        x ^= x >>> 17;
        x ^= x << 5;
        random.state = x;
        return (float) (x >>> 8) / 16777216.0f;
    }

    private static float randomRange(OracleRandom random, float lower, float upper) {
        return lower + (upper - lower) * randomUnit(random);
    }

    private static b3Vec3 randomDirection(OracleRandom random) {
        for (int i = 0; i < 16; ++i) {
            b3Vec3 v = new b3Vec3(randomRange(random, -1.0f, 1.0f), randomRange(random, -1.0f, 1.0f),
                    randomRange(random, -1.0f, 1.0f));
            float lengthSquared = b3LengthSquared(v);
            if (0.01f < lengthSquared && lengthSquared <= 1.0f) {
                return b3MulSV(1.0f / (float) Math.sqrt(lengthSquared), v);
            }
        }

        return b3Vec3_axisY;
    }

    private static b3Vec3 randomTilt(OracleRandom random, b3Vec3 axis, float maxAngle) {
        b3Vec3 perp = b3Cross(axis, randomDirection(random));
        float length = b3Length(perp);
        if (length < 1.0e-4f) {
            return axis;
        }

        perp = b3MulSV(1.0f / length, perp);
        b3CosSin cs = b3ComputeCosSin(randomRange(random, 0.0f, maxAngle));
        return b3Add(b3MulSV(cs.cosine, axis), b3MulSV(cs.sine, perp));
    }

    private static boolean collectPair(b3Vec3 a, b3Vec3 b, b3Vec3 c, int triangleIndex, Object context) {
        OracleReference reference = (OracleReference) context;

        // A truncated union would misjudge the pose
        assert reference.pairCount < ORACLE_MAX_TRIANGLES;
        if (reference.pairCount == ORACLE_MAX_TRIANGLES) {
            return false;
        }

        OraclePair pair = new OraclePair();
        reference.pairs[reference.pairCount] = pair;
        pair.triangleIndex = triangleIndex;
        pair.vertices[0] = a;
        pair.vertices[1] = b;
        pair.vertices[2] = c;
        pair.faceNormal = b3Normalize(b3Cross(b3Sub(b, a), b3Sub(c, a)));
        pair.owned = true;
        pair.dominatedBy = -1;
        reference.pairCount += 1;
        return true;
    }

    private static b3Vec3 closestPointOnTriangle(b3Vec3 p, b3Vec3 a, b3Vec3 b, b3Vec3 c) {
        b3Vec3 ab = b3Sub(b, a);
        b3Vec3 ac = b3Sub(c, a);
        b3Vec3 ap = b3Sub(p, a);
        float d1 = b3Dot(ab, ap);
        float d2 = b3Dot(ac, ap);
        if (d1 <= 0.0f && d2 <= 0.0f) {
            return a;
        }

        b3Vec3 bp = b3Sub(p, b);
        float d3 = b3Dot(ab, bp);
        float d4 = b3Dot(ac, bp);
        if (d3 >= 0.0f && d4 <= d3) {
            return b;
        }

        float vc = d1 * d4 - d3 * d2;
        if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
            return b3MulAdd(a, d1 / (d1 - d3), ab);
        }

        b3Vec3 cp = b3Sub(p, c);
        float d5 = b3Dot(ab, cp);
        float d6 = b3Dot(ac, cp);
        if (d6 >= 0.0f && d5 <= d6) {
            return c;
        }

        float vb = d5 * d2 - d1 * d6;
        if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
            return b3MulAdd(a, d2 / (d2 - d6), ac);
        }

        float va = d3 * d6 - d5 * d4;
        if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
            float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            return b3MulAdd(b, w, b3Sub(c, b));
        }

        float denom = 1.0f / (va + vb + vc);
        float v = vb * denom;
        float w = vc * denom;
        return b3Add(a, b3Add(b3MulSV(v, ab), b3MulSV(w, ac)));
    }

    private static float computePairs(
            OracleReference reference, b3MeshData mesh, b3HullData hull, b3Transform transform) {
        reference.pairCount = 0;

        b3AABB bounds = b3ComputeHullAABB(hull, transform);
        // Collided points can be well past the speculative distance and the proximal test looks around them
        float margin = 0.25f;
        bounds.lowerBound = b3Sub(bounds.lowerBound, new b3Vec3(margin, margin, margin));
        bounds.upperBound = b3Add(bounds.upperBound, new b3Vec3(margin, margin, margin));

        b3Mesh meshShape = new b3Mesh(mesh, b3Vec3_one);
        b3QueryMesh(meshShape, bounds, GhostOracle::collectPair, reference);

        float minDistance = Float.MAX_VALUE;
        for (int i = 0; i < reference.pairCount; ++i) {
            OraclePair pair = reference.pairs[i];
            b3DistanceInput input = new b3DistanceInput();
            input.proxyA = new b3ShapeProxy(pair.vertices, 3, 0.0f);
            input.proxyB = new b3ShapeProxy(b3GetHullPoints(hull), hull.vertexCount, 0.0f);
            input.transform = transform;
            input.useRadii = false;
            b3SimplexCache cache = new b3SimplexCache();
            b3DistanceOutput output = b3ShapeDistance(input, cache, null, 0);
            pair.meshPoint = output.pointA;
            pair.hullPoint = output.pointB;
            pair.normal = output.normal;
            pair.distance = output.distance;

            if (output.distance < minDistance) {
                minDistance = output.distance;
                reference.closestMeshPoint = output.pointA;
                reference.closestHullPoint = output.pointB;
            }
        }

        reference.distance = minDistance;
        return minDistance;
    }

    private static boolean triangleContains(OraclePair pair, b3Vec3 point) {
        b3Vec3 closest = closestPointOnTriangle(point, pair.vertices[0], pair.vertices[1], pair.vertices[2]);
        return b3DistanceSquared(closest, point) < ORACLE_CONTAIN_TOLERANCE * ORACLE_CONTAIN_TOLERANCE;
    }

    private static void computeOwnership(OracleReference reference) {
        // Ties along shared features differ only by GJK round off
        float tieTolerance = 0.02f * B3_LINEAR_SLOP();

        for (int i = 0; i < reference.pairCount; ++i) {
            OraclePair pair = reference.pairs[i];
            pair.owned = true;
            pair.dominatedBy = -1;
            for (int j = 0; j < reference.pairCount; ++j) {
                OraclePair other = reference.pairs[j];
                if (j == i || other.distance >= pair.distance - tieTolerance) {
                    continue;
                }

                if (triangleContains(other, pair.meshPoint)) {
                    pair.owned = false;
                    pair.dominatedBy = other.triangleIndex;
                    break;
                }
            }
        }
    }

    private static boolean makeOraclePose(
            OracleReference reference, b3MeshData mesh, int scene, int index, OraclePose output) {
        OracleRandom random = new OracleRandom();
        random.state = 0x9E3779B9 ^ (0x9E3779B1 * (index + 1)) ^ (40503 * scene);
        for (int i = 0; i < 4; ++i) {
            randomUnit(random);
        }

        b3Vec3[] vertices = b3GetMeshVertices(mesh);
        b3MeshTriangle[] triangles = b3GetMeshTriangles(mesh);
        int triangleIndex = (int) (randomUnit(random) * mesh.triangleCount);
        triangleIndex = triangleIndex < mesh.triangleCount ? triangleIndex : mesh.triangleCount - 1;
        b3Vec3 a = vertices[triangles[triangleIndex].index1];
        b3Vec3 b = vertices[triangles[triangleIndex].index2];
        b3Vec3 c = vertices[triangles[triangleIndex].index3];
        b3Vec3 faceNormal = b3Normalize(b3Cross(b3Sub(b, a), b3Sub(c, a)));

        float u = randomUnit(random);
        float v = randomUnit(random);
        if (u + v > 1.0f) {
            u = 1.0f - u;
            v = 1.0f - v;
        }

        b3Vec3 target = b3Add(a, b3Add(b3MulSV(u, b3Sub(b, a)), b3MulSV(v, b3Sub(c, a))));

        float hx = randomRange(random, 0.05f, 0.4f);
        float hy = randomRange(random, 0.05f, 0.4f);
        float hz = randomRange(random, 0.05f, 0.4f);
        output.box = b3MakeBoxHull(hx, hy, hz);

        // Half the boxes rest nearly flat on the face, where parallel faces make ties
        b3Quat rotation;
        if (randomUnit(random) < 0.5f) {
            b3Vec3 up = randomTilt(random, faceNormal, 0.2f);
            b3Quat align = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisY, up);
            b3Quat yaw = b3MakeQuatFromAxisAngle(b3Vec3_axisY, randomRange(random, -B3_PI, B3_PI));
            rotation = b3MulQuat(align, yaw);
        } else {
            b3Vec3 axis = randomDirection(random);
            rotation = b3MakeQuatFromAxisAngle(axis, randomRange(random, -B3_PI, B3_PI));
        }

        b3Vec3 approach = randomTilt(random, faceNormal, 1.0f);

        // Put the hull support point against the target
        b3Vec3[] hullPoints = b3GetHullPoints(output.box.base);
        b3Vec3 localDirection = b3InvRotateVector(rotation, b3Neg(approach));
        b3Vec3 support = hullPoints[0];
        for (int i = 1; i < output.box.base.vertexCount; ++i) {
            if (b3Dot(hullPoints[i], localDirection) > b3Dot(support, localDirection)) {
                support = hullPoints[i];
            }
        }

        float linearSlop = B3_LINEAR_SLOP();
        float gap = linearSlop * (0.2f + 3.4f * randomUnit(random) * randomUnit(random));
        b3Transform pose = new b3Transform(b3Sub(target, b3RotateVector(rotation, support)), rotation);
        pose.p = b3MulAdd(pose.p, gap, approach);

        for (int iteration = 0; iteration < 20; ++iteration) {
            output.transform = pose;

            float distance = computePairs(reference, mesh, output.box.base, pose);
            if (reference.pairCount == 0) {
                return false;
            }

            if (distance <= 0.0f) {
                pose.p = b3MulAdd(pose.p, 2.0f * linearSlop, approach);
                continue;
            }

            if (b3AbsFloat(distance - gap) < 0.05f * linearSlop) {
                return true;
            }

            b3Vec3 direction = b3Normalize(b3Sub(reference.closestHullPoint, reference.closestMeshPoint));
            pose.p = b3MulAdd(pose.p, gap - distance, direction);
        }

        output.transform = pose;
        float distance = computePairs(reference, mesh, output.box.base, pose);
        return reference.pairCount > 0 && (0.1f * B3_LINEAR_SLOP()) <= distance
                && distance <= (4 * B3_LINEAR_SLOP());
    }

    private static float facingSineSquared(OracleReference reference, b3Vec3 meshPoint, b3Vec3 normal) {
        float best = Float.MAX_VALUE;
        for (int i = 0; i < reference.pairCount; ++i) {
            OraclePair pair = reference.pairs[i];
            if (b3Dot(pair.faceNormal, normal) <= 0.0f || triangleContains(pair, meshPoint) == false) {
                continue;
            }

            best = b3MinFloat(best, b3LengthSquared(b3Cross(pair.faceNormal, normal)));
        }

        return best;
    }

    private static boolean isProximalNormal(
            OracleReference reference, b3Vec3 meshPoint, b3Vec3 normal, float sinTolerance) {
        float probeDistance = 0.01f;
        b3Vec3 probe = b3MulAdd(meshPoint, probeDistance, normal);
        float bestDistanceSquared = Float.MAX_VALUE;
        b3Vec3 best = meshPoint;
        for (int i = 0; i < reference.pairCount; ++i) {
            OraclePair pair = reference.pairs[i];
            b3Vec3 closest =
                    closestPointOnTriangle(probe, pair.vertices[0], pair.vertices[1], pair.vertices[2]);
            float distanceSquared = b3DistanceSquared(closest, probe);
            if (distanceSquared < bestDistanceSquared) {
                bestDistanceSquared = distanceSquared;
                best = closest;
            }
        }

        float offset = sinTolerance * probeDistance;
        return b3DistanceSquared(best, meshPoint) < offset * offset;
    }

    private static void judgeCollision(OracleResult result, OracleReference reference, b3MeshData mesh,
            b3HullData hull, b3Transform transform, boolean handleGhosts) {
        result.pointCount = 0;
        result.ghostCount = 0;
        result.missed = false;

        b3Manifold[] manifolds = new b3Manifold[ORACLE_MAX_MANIFOLDS];
        b3Mesh meshShape = new b3Mesh(mesh, b3Vec3_one);
        int manifoldCount = b3CollideMeshAndHull(
                manifolds, ORACLE_MAX_MANIFOLDS, meshShape, hull, transform, true, handleGhosts);
        assert manifoldCount < ORACLE_MAX_MANIFOLDS;

        // Clustering merges manifolds whose normals are within about 5 degrees
        float sinTolerance = 0.1f;
        float minSeparation = Float.MAX_VALUE;
        for (int i = 0; i < manifoldCount; ++i) {
            b3Manifold manifold = manifolds[i];
            int firstPoint = result.pointCount;
            for (int j = 0; j < manifold.pointCount; ++j) {
                assert result.pointCount < ORACLE_MAX_POINTS;
                if (result.pointCount == ORACLE_MAX_POINTS) {
                    break;
                }

                b3ManifoldPoint manifoldPoint = manifold.points[j];
                OraclePoint point = new OraclePoint();
                result.points[result.pointCount] = point;
                point.point = manifoldPoint.anchorA;
                point.meshPoint = manifoldPoint.anchorA;
                point.normal = manifold.normal;
                point.separation = manifoldPoint.separation + B3_LINEAR_SLOP();
                point.triangleIndex = manifoldPoint.triangleIndex;
                point.verdict = ORACLE_GHOST;
                result.pointCount += 1;

                minSeparation = b3MinFloat(minSeparation, point.separation);

                OraclePair pair = null;
                for (int k = 0; k < reference.pairCount; ++k) {
                    if (reference.pairs[k].triangleIndex == point.triangleIndex) {
                        pair = reference.pairs[k];
                        break;
                    }
                }

                // The reference bounds contain the collider bounds, so every collided triangle has a pair
                assert pair != null;
                if (pair == null) {
                    continue;
                }

                b3Vec3 meshPoint = closestPointOnTriangle(
                        point.point, pair.vertices[0], pair.vertices[1], pair.vertices[2]);
                point.meshPoint = meshPoint;

                // A proximal normal also has to be in front of a face here, or an inverted face normal would
                // pass
                float sineSquared = facingSineSquared(reference, meshPoint, point.normal);
                if (sineSquared < sinTolerance * sinTolerance) {
                    point.verdict = ORACLE_FACE;
                } else if (sineSquared < Float.MAX_VALUE
                        && isProximalNormal(reference, meshPoint, point.normal, sinTolerance)) {
                    point.verdict = ORACLE_FEATURE;
                }
            }

            float deepest = Float.MAX_VALUE;
            for (int j = firstPoint; j < result.pointCount; ++j) {
                deepest = b3MinFloat(deepest, result.points[j].separation);
            }

            boolean valid = false;
            for (int j = firstPoint; j < result.pointCount; ++j) {
                OraclePoint point = result.points[j];
                if (point.separation <= deepest + B3_LINEAR_SLOP() && point.verdict != ORACLE_GHOST) {
                    valid = true;
                    break;
                }
            }

            for (int j = firstPoint; j < result.pointCount && valid; ++j) {
                OraclePoint point = result.points[j];
                point.verdict = point.verdict == ORACLE_GHOST ? ORACLE_SHARED : point.verdict;
            }

            if (valid == false && result.pointCount > firstPoint) {
                result.ghostCount += 1;
            }
        }

        // The union closest pair has to be represented. SAT separation is a lower bound on distance.
        float linearSlop = B3_LINEAR_SLOP();
        float distance = reference.distance;
        if (distance < (4 * B3_LINEAR_SLOP()) - linearSlop && minSeparation > distance + linearSlop) {
            result.missed = true;
        }
    }

    private static boolean evaluateOraclePose(OraclePose pose, b3MeshData mesh, int scene, int index) {
        if (makeOraclePose(pose.reference, mesh, scene, index, pose) == false) {
            return false;
        }

        assert pose.reference.distance >= (0.1f * B3_LINEAR_SLOP());
        computeOwnership(pose.reference);

        b3HullData hull = pose.box.base;
        judgeCollision(pose.raw, pose.reference, mesh, hull, pose.transform, false);
        judgeCollision(pose.handled, pose.reference, mesh, hull, pose.transform, true);
        return true;
    }

    private static boolean isOracleCullingMiss(OraclePose pose) {
        return pose.handled.missed && pose.raw.missed == false;
    }

    static OracleScan scanGhostOracle(b3MeshData mesh, int scene, int poseCount) {
        OraclePose pose = new OraclePose();
        OracleScan scan = new OracleScan();
        scan.firstGhost = -1;
        scan.firstMissed = -1;

        for (int i = 0; i < poseCount; ++i) {
            if (evaluateOraclePose(pose, mesh, scene, i) == false) {
                continue;
            }

            scan.validCount += 1;
            scan.rawGhostPoses += pose.raw.ghostCount > 0 ? 1 : 0;

            if (pose.handled.ghostCount > 0) {
                scan.ghostPoses += 1;
                scan.firstGhost = scan.firstGhost < 0 ? i : scan.firstGhost;
            }

            if (isOracleCullingMiss(pose)) {
                scan.missedPoses += 1;
                scan.firstMissed = scan.firstMissed < 0 ? i : scan.firstMissed;
            }
        }

        return scan;
    }

    private final OraclePose pose = new OraclePose();
    private int surface;
    private int index;
    private boolean filter = true;
    private boolean valid;
    private b3MeshData data;
    private OracleScan scan;

    static SampleScene create(WorldDebugHooks hooks) {
        return new GhostOracle(hooks).preview("ghost-oracle", 2);
    }

    private GhostOracle(WorldDebugHooks hooks) {
        super(hooks);
        load();
        controls.add(SampleControl.choice("surface", "Surface",
                new String[] {"Flat", "Fan", "Crest", "Valley", "Ridge", "Saddle ridge", "Rail", "Wave"},
                () -> surface, (int value) -> {
                    surface = value;
                    load();
                }));
        controls.add(SampleControl.decimal("index", "Pose", () -> (float) index, (Float value) -> {
            index = value.intValue();
            evaluate();
        }, 0, 499, 1, 0));
        controls.add(SampleControl.toggle(
                "filter", "Handle ghosts", () -> filter, (Boolean value) -> filter = value));
        controls.add(SampleControl.action("scan", "Scan 500 poses", () -> {
            scan = scanGhostOracle(data, surface, 500);
            index = scan.firstGhost >= 0 ? scan.firstGhost : Math.max(0, scan.firstMissed);
            evaluate();
        }));
    }

    private void load() {
        if (data != null) {
            b3DestroyMesh(data);
        }
        data = createOracleMesh(surface);
        scan = null;
        evaluate();
    }

    private void evaluate() {
        valid = evaluateOraclePose(pose, data, surface, index);
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        b3Mesh mesh = new b3Mesh(data, b3Vec3_one);
        for (int i = 0; i < data.triangleCount; i++) {
            sink.triangle(b3WorldTransform_identity, b3GetMeshTriangle(mesh, i), b3_colorGray);
        }
        if (scan != null) {
            sink.text(new b3Pos(0, 1.3f, 0),
                    "Raw " + scan.rawGhostPoses + ", filtered " + scan.ghostPoses + ", missed "
                            + scan.missedPoses,
                    b3_colorWhite);
        }
        if (pose.box == null || pose.transform == null) {
            return;
        }
        sink.hull(new b3WorldTransform(new b3Pos(pose.transform.p), pose.transform.q), pose.box.base,
                b3_colorDodgerBlue);
        if (!valid) {
            sink.text(new b3Pos(0, 1, 0), "Outside scan range", b3_colorOrange);
            return;
        }
        OracleResult result = filter ? pose.handled : pose.raw;
        for (int i = 0; i < result.pointCount; i++) {
            OraclePoint p = result.points[i];
            int color = p.verdict == ORACLE_GHOST ? b3_colorRed : b3_colorGreen;
            sink.point(new b3Pos(p.meshPoint), 5, color);
            sink.line(new b3Pos(p.meshPoint), new b3Pos(b3MulAdd(p.meshPoint, 0.3f, p.normal)), color);
        }
        sink.text(new b3Pos(0, 1, 0), "Ghosts " + result.ghostCount + ", distance " + pose.reference.distance,
                b3_colorWhite);
    }
}
