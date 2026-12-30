// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_BOUNDARY_EDGE_ANGLE;
import static org.ngengine.box3d4j.B3.B3_HEIGHT_FIELD_HOLE;
import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Abs;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHeightField;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateTorusMesh;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3Distance;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldMaterial;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldTriangle;
import static org.ngengine.box3d4j.B3.b3GetMeshEdgeAngles;
import static org.ngengine.box3d4j.B3.b3GetMeshTriangle;
import static org.ngengine.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * Check compressed adjacency against a direct scan of triangles and scaled vertex fans.
 */
final class SurfaceTopologyTest {
    private static final int BUMPY_COUNT_X = 9;
    private static final int BUMPY_COUNT_Z = 7;

    private static float randomFloat(int[] state) {
        state[0] = state[0] * 1664525 + 1013904223;
        return (state[0] >>> 8) / (float) (1 << 24) * 2 - 1;
    }

    private static b3MeshDef valley() {
        b3MeshDef d = new b3MeshDef();
        d.vertices = new b3Vec3[] {new b3Vec3(-1, 1, -1), new b3Vec3(0, 0, -1), new b3Vec3(1, 1, -1),
                new b3Vec3(-1, 1, 1), new b3Vec3(0, 0, 1), new b3Vec3(1, 1, 1)};
        d.indices = new int[] {0, 3, 1, 3, 4, 1, 1, 4, 2, 4, 5, 2};
        d.triangleCount = 4;
        d.vertexCount = 6;
        d.identifyEdges = true;
        return d;
    }

    @Test
    void neighborNormalDispatch() {
        b3HeightFieldData hf = makeBumpyField(false);
        compareNeighbor(null, hf, 1);
        b3MeshData wave = b3CreateWaveMesh(4, 4, 1, 0.5f, 0.2f, 0.15f);
        compareNeighbor(new b3Mesh(wave, new b3Vec3(2, 0.5f, -1)), null, 5);
        b3DestroyMesh(wave);
        b3DestroyHeightField(hf);
    }

    private static void compareNeighbor(b3Mesh mesh, b3HeightFieldData hf, int index) {
        b3Triangle triangle =
                mesh == null ? b3GetHeightFieldTriangle(hf, index) : b3GetMeshTriangle(mesh, index);
        b3LocalManifold manifold = new b3LocalManifold();
        manifold.triangleIndex = index;
        b3Vec3 expected = mesh == null ? B3MeshNeighbors.neighbor(hf, index, 1)
                                       : B3MeshNeighbors.neighbor(mesh, index, 1);
        b3Vec3 actual =
                new B3MeshGhostFilter(mesh, hf, triangle, b3MakeMatrixFromQuat(b3Quat_identity), manifold)
                        .neighbor(1);
        assertNotNull(expected);
        assertEquals(0, b3Distance(expected, actual));
    }

    private static b3HeightFieldData makeBumpyField(boolean clockwise) {
        float[] heights = new float[BUMPY_COUNT_X * BUMPY_COUNT_Z];
        for (int i = 0; i < BUMPY_COUNT_Z; ++i) {
            for (int j = 0; j < BUMPY_COUNT_X; ++j) {
                heights[i * BUMPY_COUNT_X + j] =
                        (float) Math.sin(0.9f * (float) i) * (float) Math.cos(0.7f * (float) j)
                        + 0.1f * (float) ((i * j) % 3);
            }
        }

        byte[] materials = new byte[(BUMPY_COUNT_X - 1) * (BUMPY_COUNT_Z - 1)];
        materials[9] = (byte) B3_HEIGHT_FIELD_HOLE;
        materials[20] = (byte) B3_HEIGHT_FIELD_HOLE;
        materials[47] = (byte) B3_HEIGHT_FIELD_HOLE;

        b3HeightFieldDef def = new b3HeightFieldDef();
        def.heights = heights;
        def.materialIndices = materials;
        def.scale = new b3Vec3(1.5f, 0.8f, 0.5f);
        def.countX = BUMPY_COUNT_X;
        def.countZ = BUMPY_COUNT_Z;
        def.globalMinimumHeight = -2.0f;
        def.globalMaximumHeight = 2.0f;
        def.clockwiseWinding = clockwise;
        return b3CreateHeightField(def);
    }

    private static boolean isHole(b3HeightFieldData hf, int triangleIndex) {
        return b3GetHeightFieldMaterial(hf, triangleIndex) == B3_HEIGHT_FIELD_HOLE;
    }

    private static b3Vec3 triangleNormal(b3Triangle triangle) {
        b3Vec3 e1 = b3Sub(triangle.vertices[1], triangle.vertices[0]);
        b3Vec3 e2 = b3Sub(triangle.vertices[2], triangle.vertices[0]);
        return b3Normalize(b3Cross(e1, e2));
    }

    @Test
    void heightFieldNeighborNormals() {
        for (int pass = 0; pass < 2; ++pass) {
            b3HeightFieldData hf = makeBumpyField(pass == 1);
            int triangleCount = 2 * (hf.columnCount - 1) * (hf.rowCount - 1);
            int interiorCount = 0;
            int[] boundaryCount = {0};

            for (int i = 0; i < triangleCount; ++i) {
                if (isHole(hf, i)) {
                    continue;
                }

                b3Triangle triangle = b3GetHeightFieldTriangle(hf, i);
                int[] indices = {triangle.i1, triangle.i2, triangle.i3};

                for (int k = 0; k < 3; ++k) {
                    int a = indices[k];
                    int b = indices[(k + 1) % 3];

                    int neighbor = B3_NULL_INDEX;
                    for (int j = 0; j < triangleCount && neighbor == B3_NULL_INDEX; ++j) {
                        if (j == i || isHole(hf, j)) {
                            continue;
                        }

                        b3Triangle other = b3GetHeightFieldTriangle(hf, j);
                        int[] otherIndices = {other.i1, other.i2, other.i3};
                        for (int m = 0; m < 3; ++m) {
                            if (otherIndices[m] == b && otherIndices[(m + 1) % 3] == a) {
                                neighbor = j;
                            }
                        }
                    }

                    b3Vec3 normal = B3MeshNeighbors.neighbor(hf, i, k);
                    boolean found = normal != null;
                    assertTrue(found == (neighbor != B3_NULL_INDEX));

                    if (found == false) {
                        boundaryCount[0] += 1;
                        continue;
                    }

                    interiorCount += 1;
                    b3Vec3 expected = triangleNormal(b3GetHeightFieldTriangle(hf, neighbor));
                    assertTrue(b3Dot(normal, expected) > 0.99999f);
                }
            }

            assertTrue(interiorCount > 0);
            assertTrue(boundaryCount[0] > 0);
            b3DestroyHeightField(hf);
        }
    }

    private static int findNeighbor(b3Mesh mesh, int triangleIndex, int a, int b, int[] edgeIndex) {
        for (int i = 0; i < mesh.data.triangleCount; ++i) {
            if (i == triangleIndex) {
                continue;
            }

            b3Triangle triangle = b3GetMeshTriangle(mesh, i);
            int[] indices = {triangle.i1, triangle.i2, triangle.i3};
            for (int j = 0; j < 3; ++j) {
                if (indices[j] == b && indices[(j + 1) % 3] == a) {
                    edgeIndex[0] = j;
                    return i;
                }
            }
        }

        return B3_NULL_INDEX;
    }

    private static boolean edgeAnglesAreSymmetric(b3MeshData data, int[] boundaryCount) {
        b3Mesh mesh = new b3Mesh(data, b3Vec3_one);
        byte[] edgeAngles = b3GetMeshEdgeAngles(data);
        boundaryCount[0] = 0;

        for (int i = 0; i < data.triangleCount; ++i) {
            b3Triangle triangle = b3GetMeshTriangle(mesh, i);
            int[] indices = {triangle.i1, triangle.i2, triangle.i3};

            for (int k = 0; k < 3; ++k) {
                byte angle = edgeAngles[3 * i + k];
                if (angle == B3_BOUNDARY_EDGE_ANGLE) {
                    boundaryCount[0] += 1;
                    continue;
                }

                int[] edgeIndex = {-1};
                int neighbor = findNeighbor(mesh, i, indices[k], indices[(k + 1) % 3], edgeIndex);
                if (neighbor == B3_NULL_INDEX || edgeAngles[3 * neighbor + edgeIndex[0]] != angle) {
                    return false;
                }
            }
        }

        return true;
    }

    private static boolean neighborNormalsMatch(b3MeshData data, b3Vec3 scale) {
        b3Mesh mesh = new b3Mesh(data, scale);

        b3Vec3 s = b3Abs(scale);
        float spread = b3MaxFloat(s.x, b3MaxFloat(s.y, s.z)) / b3MinFloat(s.x, b3MinFloat(s.y, s.z));
        float tolerance = 0.8f * spread * B3_PI / 180.0f;
        float cosTolerance = (float) Math.cos(tolerance);

        for (int i = 0; i < data.triangleCount; ++i) {
            b3Triangle triangle = b3GetMeshTriangle(mesh, i);
            int[] indices = {triangle.i1, triangle.i2, triangle.i3};

            for (int k = 0; k < 3; ++k) {
                int[] edgeIndex = {-1};
                int neighbor = findNeighbor(mesh, i, indices[k], indices[(k + 1) % 3], edgeIndex);

                b3Vec3 rebuilt = B3MeshNeighbors.neighbor(mesh, i, k);
                boolean found = rebuilt != null;
                if (found != (neighbor != B3_NULL_INDEX)) {
                    return false;
                }

                if (found == false) {
                    continue;
                }

                b3Triangle other = b3GetMeshTriangle(mesh, neighbor);
                b3Vec3 e1 = b3Sub(other.vertices[1], other.vertices[0]);
                b3Vec3 e2 = b3Sub(other.vertices[2], other.vertices[0]);
                b3Vec3 actual = b3Normalize(b3Cross(e1, e2));
                if (b3Dot(rebuilt, actual) < cosTolerance) {
                    return false;
                }
            }
        }

        return true;
    }

    private static boolean hasRightAngle(b3MeshData data, int sign) {
        byte[] edgeAngles = b3GetMeshEdgeAngles(data);
        for (int i = 0; i < 3 * data.triangleCount; ++i) {
            int angle = sign * edgeAngles[i];
            if (angle == 63 || angle == 64) {
                return true;
            }
        }

        return false;
    }

    private static float exactVertexLean(b3Mesh mesh, int vertex, b3Vec3 normal) {
        float lean = -Float.MAX_VALUE;
        for (int i = 0; i < mesh.data.triangleCount; ++i) {
            b3Triangle triangle = b3GetMeshTriangle(mesh, i);
            int[] indices = {triangle.i1, triangle.i2, triangle.i3};
            int k = indices[0] == vertex ? 0 : (indices[1] == vertex ? 1 : (indices[2] == vertex ? 2 : -1));
            if (k < 0) {
                continue;
            }

            int next = (k + 1) % 3;
            int previous = (k + 2) % 3;
            b3Vec3[] edges = {b3Sub(triangle.vertices[next], triangle.vertices[k]),
                    b3Sub(triangle.vertices[previous], triangle.vertices[k])};
            int[] edgeIndices = {k, previous};
            b3Vec3 faceNormal = B3MeshNeighbors.normal(triangle.vertices);

            for (int j = 0; j < 2; ++j) {
                lean = b3MaxFloat(lean, b3Dot(normal, b3Normalize(edges[j])));

                if (B3MeshNeighbors.neighbor(mesh, i, edgeIndices[j]) == null) {
                    lean = b3MaxFloat(lean, -b3Dot(normal, faceNormal));
                }
            }
        }

        return lean;
    }

    private static boolean vertexRingMatches(
            b3MeshData data, b3Vec3 scale, int[] insideCount, int[] outsideCount) {
        b3Mesh mesh = new b3Mesh(data, scale);

        b3Vec3 s = b3Abs(scale);
        float spread = b3MaxFloat(s.x, b3MaxFloat(s.y, s.z)) / b3MinFloat(s.x, b3MinFloat(s.y, s.z));
        float tolerance = 0.0175f;
        float margin = 0.025f * spread;
        int[] state = {12345};

        for (int i = 0; i < data.triangleCount; ++i) {
            b3Triangle triangle = b3GetMeshTriangle(mesh, i);
            int[] indices = {triangle.i1, triangle.i2, triangle.i3};
            b3Vec3 faceNormal = B3MeshNeighbors.normal(triangle.vertices);

            for (int k = 0; k < 3; ++k) {
                b3Vec3[] samples = new b3Vec3[24];
                int sampleCount = 0;
                samples[sampleCount++] = faceNormal;

                // Fan normals and their blends land near the cone
                for (int j = 0; j < data.triangleCount && sampleCount < 12; ++j) {
                    b3Triangle other = b3GetMeshTriangle(mesh, j);
                    if (j == i
                            || (other.i1 != indices[k] && other.i2 != indices[k] && other.i3 != indices[k])) {
                        continue;
                    }

                    b3Vec3 otherNormal = B3MeshNeighbors.normal(other.vertices);
                    samples[sampleCount++] = otherNormal;
                    samples[sampleCount++] = b3Normalize(b3Add(faceNormal, otherNormal));
                }

                while (sampleCount < 24) {
                    b3Vec3 tilt = new b3Vec3(randomFloat(state), randomFloat(state), randomFloat(state));
                    float amount = sampleCount % 2 == 0 ? 0.1f : 1.0f;
                    samples[sampleCount++] = b3Normalize(b3MulAdd(faceNormal, amount, tilt));
                }

                for (int j = 0; j < sampleCount; ++j) {
                    b3Vec3 normal = samples[j];
                    float lean = exactVertexLean(mesh, indices[k], normal);
                    boolean admit = B3MeshNeighbors.inCone(mesh, i, indices[k], normal);

                    if (lean <= tolerance - margin) {
                        insideCount[0] += 1;
                        if (admit == false) {
                            return false;
                        }
                    } else if (lean > tolerance + margin) {
                        outsideCount[0] += 1;
                        if (admit) {
                            return false;
                        }
                    }
                }
            }
        }

        return true;
    }

    @Test
    void meshEdgeAngles() {
        {
            b3MeshData grid = b3CreateGridMesh(4, 4, 1.0f, 0, true);
            assertTrue(b3GetMeshEdgeAngles(grid) != null);

            int[] boundaryCount = {0};
            assertTrue(edgeAnglesAreSymmetric(grid, boundaryCount));
            assertTrue(boundaryCount[0] == 16);

            byte[] edgeAngles = b3GetMeshEdgeAngles(grid);
            for (int i = 0; i < 3 * grid.triangleCount; ++i) {
                assertTrue(edgeAngles[i] == 0 || edgeAngles[i] == B3_BOUNDARY_EDGE_ANGLE);
            }

            b3DestroyMesh(grid);
        }

        {
            b3MeshData grid = b3CreateGridMesh(4, 4, 1.0f, 0, false);
            assertTrue(b3GetMeshEdgeAngles(grid) == null);
            b3DestroyMesh(grid);
        }

        b3MeshDef def = valley();

        b3MeshData[] meshes = {
                b3CreateMesh(def, null, 0),
                b3CreateBoxMesh(b3Vec3_zero, new b3Vec3(1.0f, 2.0f, 3.0f), true),
                b3CreateWaveMesh(8, 8, 1.0f, 0.5f, 0.2f, 0.15f),
                b3CreateTorusMesh(8, 6, 2.0f, 0.5f),
        };

        b3MeshData valley = meshes[0];
        b3MeshData box = meshes[1];
        assertTrue(hasRightAngle(valley, -1));
        assertTrue(hasRightAngle(box, 1));

        int[] boundaryCount = {0};
        assertTrue(edgeAnglesAreSymmetric(box, boundaryCount));
        assertTrue(boundaryCount[0] == 0);

        b3Vec3[] scales = {
                new b3Vec3(1.0f, 1.0f, 1.0f),
                new b3Vec3(3.0f, 3.0f, 3.0f),
                new b3Vec3(-1.0f, 1.0f, 1.0f),
                new b3Vec3(2.0f, 0.5f, 1.5f),
                new b3Vec3(0.5f, -2.0f, 1.0f),
                new b3Vec3(-1.0f, -1.0f, -1.0f),
        };

        for (int i = 0; i < meshes.length; ++i) {
            assertTrue(meshes[i] != null);
            assertTrue(edgeAnglesAreSymmetric(meshes[i], boundaryCount));

            for (int j = 0; j < scales.length; ++j) {
                assertTrue(neighborNormalsMatch(meshes[i], scales[j]));
            }

            b3DestroyMesh(meshes[i]);
        }

        {
            // Three triangles on edge 0-1 are non-manifold. The last two share edge 5-6 walked the
            // same way, which is inconsistent winding. Neither gets an angle.
            b3Vec3[] finVertices = {
                    new b3Vec3(0.0f, 0.0f, 0.0f),
                    new b3Vec3(1.0f, 0.0f, 0.0f),
                    new b3Vec3(0.0f, 0.0f, 1.0f),
                    new b3Vec3(0.0f, 0.0f, -1.0f),
                    new b3Vec3(0.0f, 1.0f, 0.0f),
                    new b3Vec3(5.0f, 0.0f, 0.0f),
                    new b3Vec3(5.0f, 0.0f, 1.0f),
                    new b3Vec3(5.0f, 1.0f, 0.0f),
            };

            int[] finIndices = {
                    0,
                    1,
                    2,
                    1,
                    0,
                    3,
                    0,
                    1,
                    4,
                    5,
                    6,
                    7,
                    5,
                    6,
                    2,
            };

            b3MeshDef finDef = new b3MeshDef();
            finDef.vertices = finVertices;
            finDef.vertexCount = finVertices.length;
            finDef.indices = finIndices;
            finDef.triangleCount = finIndices.length / 3;
            finDef.identifyEdges = true;
            b3MeshData fin = b3CreateMesh(finDef, null, 0);
            assertTrue(fin != null);

            assertTrue(edgeAnglesAreSymmetric(fin, boundaryCount));
            assertTrue(boundaryCount[0] == 15);
            b3DestroyMesh(fin);
        }
    }

    @Test
    void meshVertexRing() {
        b3MeshDef def = valley();

        b3MeshData[] meshes = {
                b3CreateMesh(def, null, 0),
                b3CreateBoxMesh(b3Vec3_zero, new b3Vec3(1.0f, 2.0f, 3.0f), true),
                b3CreateWaveMesh(8, 8, 1.0f, 0.5f, 0.2f, 0.15f),
                b3CreateTorusMesh(8, 6, 2.0f, 0.5f),
                b3CreateGridMesh(4, 4, 1.0f, 0, true),
        };

        b3Vec3[] scales = {
                new b3Vec3(1.0f, 1.0f, 1.0f),
                new b3Vec3(3.0f, 3.0f, 3.0f),
                new b3Vec3(-1.0f, 1.0f, 1.0f),
                new b3Vec3(2.0f, 0.5f, 1.5f),
                new b3Vec3(0.5f, -2.0f, 1.0f),
                new b3Vec3(-1.0f, -1.0f, -1.0f),
        };

        for (int i = 0; i < meshes.length; ++i) {
            assertTrue(meshes[i] != null);

            for (int j = 0; j < scales.length; ++j) {
                int[] insideCount = {0};
                int[] outsideCount = {0};
                assertTrue(vertexRingMatches(meshes[i], scales[j], insideCount, outsideCount));
                assertTrue(insideCount[0] > 0 && outsideCount[0] > 0);
            }

            b3DestroyMesh(meshes[i]);
        }

        // Without edge data every normal passes
        b3MeshData bare = b3CreateGridMesh(4, 4, 1.0f, 0, false);
        b3Mesh mesh = new b3Mesh(bare, b3Vec3_one);
        assertTrue(B3MeshNeighbors.inCone(mesh, 0, 0, b3Vec3_axisX));
        b3DestroyMesh(bare);
    }
}
