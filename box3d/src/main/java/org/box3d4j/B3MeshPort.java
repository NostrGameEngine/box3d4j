package org.box3d4j;

import static org.box3d4j.B3.B3_HASH_INIT;
import static org.box3d4j.B3.B3_LINEAR_SLOP;
import static org.box3d4j.B3.B3_MAX_SHAPE_CAST_POINTS;
import static org.box3d4j.B3.B3_MESH_VERSION;
import static org.box3d4j.B3.B3_NULL_INDEX;
import static org.box3d4j.B3.B3_PI;
import static org.box3d4j.B3.b3AABB_Area;
import static org.box3d4j.B3.b3AABB_Center;
import static org.box3d4j.B3.b3AABB_Extents;
import static org.box3d4j.B3.b3AABB_Union;
import static org.box3d4j.B3.b3Abs;
import static org.box3d4j.B3.b3AbsFloat;
import static org.box3d4j.B3.b3Add;
import static org.box3d4j.B3.b3ComputeCosSin;
import static org.box3d4j.B3.b3Cos;
import static org.box3d4j.B3.b3Cross;
import static org.box3d4j.B3.b3Dot;
import static org.box3d4j.B3.b3Hash;
import static org.box3d4j.B3.b3Hash64NonZero;
import static org.box3d4j.B3.b3InvertTransform;
import static org.box3d4j.B3.b3IsSaneAABB;
import static org.box3d4j.B3.b3IsValidRay;
import static org.box3d4j.B3.b3Length;
import static org.box3d4j.B3.b3Lerp;
import static org.box3d4j.B3.b3MakeAABB;
import static org.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.box3d4j.B3.b3Max;
import static org.box3d4j.B3.b3MaxInt;
import static org.box3d4j.B3.b3Min;
import static org.box3d4j.B3.b3MinFloat;
import static org.box3d4j.B3.b3MinInt;
import static org.box3d4j.B3.b3Mul;
import static org.box3d4j.B3.b3MulAdd;
import static org.box3d4j.B3.b3MulMV;
import static org.box3d4j.B3.b3MulSV;
import static org.box3d4j.B3.b3Neg;
import static org.box3d4j.B3.b3Normalize;
import static org.box3d4j.B3.b3Quat_identity;
import static org.box3d4j.B3.b3ShapeCast;
import static org.box3d4j.B3.b3ShapeDistance;
import static org.box3d4j.B3.b3Sin;
import static org.box3d4j.B3.b3Sub;
import static org.box3d4j.B3.b3Transform_identity;
import static org.box3d4j.B3.b3_concaveEdge1;
import static org.box3d4j.B3.b3_concaveEdge2;
import static org.box3d4j.B3.b3_concaveEdge3;
import static org.box3d4j.B3.b3_inverseConcaveEdge1;
import static org.box3d4j.B3.b3_inverseConcaveEdge2;
import static org.box3d4j.B3.b3_inverseConcaveEdge3;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Direct translation of mesh welding, BVH construction, sorting, and edge identification.
 */
final class B3MeshPort {
    private static final int BIN_COUNT = 8;
    private static final int DESIRED_TRIANGLES_PER_LEAF = 4;
    private static final int MAXIMUM_TRIANGLES_PER_LEAF = 8;

    private B3MeshPort() {
    }

    private static final class VertexNode {
        int vertexIndex;
        int nextNodeIndex;

        VertexNode(int vertexIndex, int nextNodeIndex) {
            this.vertexIndex = vertexIndex;
            this.nextNodeIndex = nextNodeIndex;
        }
    }

    private static final class Primitive {
        b3AABB aabb;
        b3Vec3 center;
        int triangleIndex;
    }

    private static final class Bucket {
        int count;
        b3AABB bounds = emptyBounds();
    }

    private static final class Split {
        b3AABB leftBounds;
        b3AABB rightBounds;
        int axis = -1;
        int index = -1;
    }

    private static final class MeshEdge {
        int vertex1;
        int vertex2;
        int triangle1;
        int triangle2 = -1;
        int triangleCount = 1;
        int triangleEdgeIndex1;
        int triangleEdgeIndex2 = 0xFF;
    }

    static b3MeshData createMesh(b3MeshDef def, int[] degenerateTriangleIndices, int degenerateCapacity) {
        if (def == null || def.vertexCount < 3 || def.triangleCount <= 0
                || def.indices == null
                || 3L * def.triangleCount > def.indices.length) {
            return null;
        }
        b3Vec3[] sourceVertices = readVertices(def);
        if (sourceVertices == null) {
            return null;
        }
        for (int i = 0; i < 3 * def.triangleCount; i++) {
            if (def.indices[i] < 0 || def.indices[i] >= def.vertexCount) {
                return null;
            }
        }
        int sourceTriangleCount = def.triangleCount;
        int vertexCount = def.vertexCount;
        int[] indices;
        b3Vec3[] vertices;
        if (def.weldVertices && def.weldTolerance > 0.0f) {
            WeldResult result = weldVertices(sourceVertices, vertexCount, def.indices,
                    3 * sourceTriangleCount, def.weldTolerance);
            vertices = result.vertices;
            indices = result.indices;
            vertexCount = vertices.length;
        } else {
            vertices = sourceVertices;
            indices = java.util.Arrays.copyOf(def.indices, 3 * sourceTriangleCount);
        }

        List<Primitive> primitiveList = new ArrayList<>(sourceTriangleCount);
        int degenerateCount = 0;
        float minArea = 0.01f * B3_LINEAR_SLOP() * B3_LINEAR_SLOP();
        float surfaceArea = 0.0f;
        int materialCount = 1;
        b3AABB meshBounds = emptyBounds();
        for (int index = 0; index < sourceTriangleCount; ++index) {
            int index1 = indices[3 * index];
            int index2 = indices[3 * index + 1];
            int index3 = indices[3 * index + 2];
            if (index1 < 0 || index1 >= vertexCount || index2 < 0 || index2 >= vertexCount
                    || index3 < 0 || index3 >= vertexCount) {
                return null;
            }
            b3Vec3 vertex1 = vertices[index1];
            b3Vec3 vertex2 = vertices[index2];
            b3Vec3 vertex3 = vertices[index3];
            float area = 0.5f * b3Length(b3Cross(b3Sub(vertex2, vertex1), b3Sub(vertex3, vertex1)));
            if (area < minArea) {
                if (index1 != index2 && index1 != index3 && index2 != index3) {
                    if (degenerateTriangleIndices != null && degenerateCount < degenerateCapacity
                            && degenerateCount < degenerateTriangleIndices.length) {
                        degenerateTriangleIndices[degenerateCount] = index;
                    }
                    ++degenerateCount;
                }
                continue;
            }
            surfaceArea += area;
            b3AABB box = new b3AABB(b3Min(vertex1, b3Min(vertex2, vertex3)),
                    b3Max(vertex1, b3Max(vertex2, vertex3)));
            Primitive primitive = new Primitive();
            primitive.aabb = box;
            primitive.center = b3AABB_Center(box);
            primitive.triangleIndex = index;
            primitiveList.add(primitive);
            if (def.materialIndices != null && index < def.materialIndices.length) {
                materialCount = b3MaxInt(materialCount, (def.materialIndices[index] & 0xFF) + 1);
            }
            meshBounds = b3AABB_Union(meshBounds, box);
        }
        int triangleCount = primitiveList.size();
        if (triangleCount == 0 || !b3IsSaneAABB(meshBounds)) {
            return null;
        }
        Primitive[] primitives = primitiveList.toArray(new Primitive[0]);
        List<b3MeshNode> nodes = new ArrayList<>(2 * triangleCount - 1);
        int[] height = new int[1];
        buildRecursive(nodes, primitives, 0, triangleCount, def.useMedianSplit, height);

        b3MeshData mesh = new b3MeshData();
        mesh.version = B3_MESH_VERSION;
        mesh.bounds = meshBounds;
        mesh.surfaceArea = surfaceArea;
        mesh.nodeCount = nodes.size();
        mesh.treeHeight = height[0];
        mesh.vertexCount = vertexCount;
        mesh.triangleCount = triangleCount;
        mesh.degenerateCount = degenerateCount;
        mesh.materialCount = materialCount;
        int byteCount = align8(96);
        mesh.nodeOffset = byteCount;
        byteCount += align8(mesh.nodeCount * 32);
        mesh.vertexOffset = byteCount;
        byteCount += align8(vertexCount * 12);
        mesh.triangleOffset = byteCount;
        byteCount += align8(triangleCount * 12);
        mesh.materialOffset = byteCount;
        byteCount += align8(triangleCount);
        mesh.flagsOffset = byteCount;
        byteCount += align8(triangleCount);
        mesh.byteCount = byteCount;
        mesh.nodes = nodes.toArray(new b3MeshNode[0]);
        mesh.vertices = vertices;
        mesh.triangles = new b3MeshTriangle[triangleCount];
        mesh.materialIndices = new byte[triangleCount];
        mesh.flags = new byte[triangleCount];
        for (int i = 0; i < triangleCount; ++i) {
            Primitive primitive = primitives[i];
            int sourceIndex = primitive.triangleIndex;
            mesh.triangles[i] = new b3MeshTriangle(indices[3 * sourceIndex],
                    indices[3 * sourceIndex + (def.clockWiseWinding ? 2 : 1)],
                    indices[3 * sourceIndex + (def.clockWiseWinding ? 1 : 2)]);
            if (def.materialIndices != null && sourceIndex < def.materialIndices.length) {
                mesh.materialIndices[i] = def.materialIndices[sourceIndex];
            }
        }
        if (!sortMeshTriangles(mesh)) {
            return null;
        }
        if (def.identifyEdges) {
            identifyEdges(mesh);
        }
        mesh.hash = computeHash(mesh);
        return mesh;
    }

    private static b3Vec3[] readVertices(b3MeshDef def) {
        long stride = def.stride == 0 ? 12 : def.stride;
        if (stride < 12 || stride > 4096 || (stride & 3) != 0) {
            return null;
        }
        long required = (def.vertexCount - 1L) * stride + 12;
        if (def.vertexData != null) {
            if (required > def.vertexData.remaining()) {
                return null;
            }
        } else if (stride != 12 || def.vertices == null || def.vertices.length < def.vertexCount) {
            return null;
        }
        b3Vec3[] vertices = new b3Vec3[def.vertexCount];
        if (def.vertexData != null) {
            ByteBuffer source = def.vertexData.duplicate().order(def.vertexData.order());
            int start = source.position();
            for (int i = 0; i < vertices.length; i++) {
                int offset = start + (int) (i * stride);
                vertices[i] = new b3Vec3(source.getFloat(offset), source.getFloat(offset + 4),
                        source.getFloat(offset + 8));
            }
        } else {
            for (int i = 0; i < vertices.length; i++) {
                if (def.vertices[i] == null) {
                    return null;
                }
                vertices[i] = def.vertices[i].copy();
            }
        }
        return vertices;
    }

    static b3MeshData createGridMesh(int xCount, int zCount, float cellWidth,
            int materialCount, boolean identifyEdges) {
        if (materialCount < 0 || materialCount > 255) {
            throw new IllegalArgumentException("materialCount must fit uint8");
        }
        int vertexCount = (xCount + 1) * (zCount + 1);
        b3Vec3[] vertices = new b3Vec3[vertexCount];
        int index = 0;
        float xWidth = cellWidth * xCount;
        float zWidth = cellWidth * zCount;
        float x = -0.5f * xWidth;
        for (int ix = 0; ix <= xCount; ++ix) {
            float z = -0.5f * zWidth;
            for (int iz = 0; iz <= zCount; ++iz) {
                vertices[index++] = new b3Vec3(x, 0.0f, z);
                z += cellWidth;
            }
            x += cellWidth;
        }
        int triangleCount = 2 * xCount * zCount;
        int[] indices = new int[3 * triangleCount];
        byte[] materials = new byte[triangleCount];
        int materialIndex = 0;
        index = 0;
        for (int ix = 0; ix < xCount; ++ix) {
            for (int iz = 0; iz < zCount; ++iz) {
                int index1 = iz + (zCount + 1) * ix;
                int index2 = index1 + 1;
                int index3 = index2 + zCount + 1;
                int index4 = index3 - 1;
                indices[index] = index1;
                indices[index + 1] = index2;
                indices[index + 2] = index3;
                indices[index + 3] = index3;
                indices[index + 4] = index4;
                indices[index + 5] = index1;
                if (materialCount > 0) {
                    materials[2 * materialIndex] = (byte) (materialIndex % materialCount);
                    materials[2 * materialIndex + 1] = (byte) (materialIndex % materialCount);
                }
                ++materialIndex;
                index += 6;
            }
        }
        return createMesh(def(vertices, indices, materialCount > 0 ? materials : null,
                true, identifyEdges), null, 0);
    }

    static b3MeshData createWaveMesh(int xCount, int zCount, float cellWidth, float amplitude,
            float rowFrequency, float columnFrequency) {
        int vertexCount = (xCount + 1) * (zCount + 1);
        b3Vec3[] vertices = new b3Vec3[vertexCount];
        int index = 0;
        float xWidth = cellWidth * xCount;
        float zWidth = cellWidth * zCount;
        float omegaZ = 2.0f * B3_PI * rowFrequency * cellWidth;
        float omegaX = 2.0f * B3_PI * columnFrequency * cellWidth;
        float x = -0.5f * xWidth;
        for (int ix = 0; ix <= xCount; ++ix) {
            float rowHeight = b3ComputeCosSin(omegaX * ix).sine;
            float z = -0.5f * zWidth;
            for (int iz = 0; iz <= zCount; ++iz) {
                float columnHeight = b3ComputeCosSin(omegaZ * iz).sine;
                vertices[index++] = new b3Vec3(x, amplitude * rowHeight * columnHeight, z);
                z += cellWidth;
            }
            x += cellWidth;
        }
        int[] indices = gridIndices(xCount, zCount);
        return createMesh(def(vertices, indices, null, true, true), null, 0);
    }

    static b3MeshData createTorusMesh(int radialResolution, int tubularResolution, float radius,
            float thickness) {
        b3Vec3[] vertices = new b3Vec3[radialResolution * tubularResolution];
        int vertexIndex = 0;
        for (int radial = 0; radial < radialResolution; ++radial) {
            for (int tubular = 0; tubular < tubularResolution; ++tubular) {
                float u = (float) tubular / tubularResolution * (2.0f * B3_PI);
                float v = (float) radial / radialResolution * (2.0f * B3_PI);
                float ring = radius + thickness * b3Cos(v);
                vertices[vertexIndex++] = new b3Vec3(ring * b3Cos(u), ring * b3Sin(u), thickness * b3Sin(v));
            }
        }
        int[] indices = new int[6 * radialResolution * tubularResolution];
        int index = 0;
        for (int radial1 = 0; radial1 < radialResolution; ++radial1) {
            int radial2 = (radial1 + 1) % radialResolution;
            for (int tubular1 = 0; tubular1 < tubularResolution; ++tubular1) {
                int tubular2 = (tubular1 + 1) % tubularResolution;
                int i1 = radial1 * tubularResolution + tubular1;
                int i2 = radial1 * tubularResolution + tubular2;
                int i3 = radial2 * tubularResolution + tubular2;
                int i4 = radial2 * tubularResolution + tubular1;
                indices[index++] = i1;
                indices[index++] = i2;
                indices[index++] = i3;
                indices[index++] = i3;
                indices[index++] = i4;
                indices[index++] = i1;
            }
        }
        return createMesh(def(vertices, indices, null, false, true), null, 0);
    }

    static b3MeshData createBoxMesh(b3Vec3 center, b3Vec3 extent, boolean identifyEdges, boolean hollow) {
        float x = extent.x;
        float y = extent.y;
        float z = extent.z;
        b3Vec3[] vertices = {
                new b3Vec3(x, y, z), new b3Vec3(-x, y, z), new b3Vec3(-x, -y, z), new b3Vec3(x, -y, z),
                new b3Vec3(x, y, -z), new b3Vec3(-x, y, -z), new b3Vec3(-x, -y, -z), new b3Vec3(x, -y, -z)
        };
        for (b3Vec3 vertex : vertices) {
            vertex.set(b3Add(vertex, center));
        }
        int[] solid = {
                0, 1, 3, 1, 2, 3, 0, 4, 1, 1, 4, 5, 0, 3, 7, 4, 0, 7,
                4, 7, 5, 6, 5, 7, 1, 5, 2, 6, 2, 5, 3, 2, 7, 6, 7, 2
        };
        int[] inward = {
                3, 1, 0, 3, 2, 1, 1, 4, 0, 5, 4, 1, 7, 3, 0, 7, 0, 4,
                5, 7, 4, 7, 5, 6, 2, 5, 1, 5, 2, 6, 7, 2, 3, 2, 7, 6
        };
        return createMesh(def(vertices, hollow ? inward : solid, null, false,
                hollow || identifyEdges), null, 0);
    }

    static b3MeshData createPlatformMesh(b3Vec3 center, float height, float topWidth, float bottomWidth) {
        float hb = 0.5f * bottomWidth;
        float ht = 0.5f * topWidth;
        float hy = 0.5f * height;
        b3Vec3[] vertices = {
                new b3Vec3(ht, hy, ht), new b3Vec3(-ht, hy, ht), new b3Vec3(-hb, -hy, hb),
                new b3Vec3(hb, -hy, hb),
                new b3Vec3(ht, hy, -ht), new b3Vec3(-ht, hy, -ht), new b3Vec3(-hb, -hy, -hb),
                new b3Vec3(hb, -hy, -hb)
        };
        for (b3Vec3 vertex : vertices) {
            vertex.set(b3Add(vertex, center));
        }
        int[] indices = {
                0, 1, 3, 1, 2, 3, 0, 4, 1, 1, 4, 5, 0, 3, 7, 4, 0, 7,
                4, 7, 5, 6, 5, 7, 1, 5, 2, 6, 2, 5, 3, 2, 7, 6, 7, 2
        };
        return createMesh(def(vertices, indices, null, true, true), null, 0);
    }

    static boolean overlapMesh(b3Mesh shape, b3Transform shapeTransform, b3ShapeProxy proxy) {
        checkMesh(shape);
        if (shapeTransform == null || proxy == null || proxy.points == null || proxy.count <= 0) {
            throw new IllegalArgumentException("complete mesh overlap input is required");
        }
        int proxyCount = b3MinInt(proxy.count, B3_MAX_SHAPE_CAST_POINTS);
        b3Vec3[] localPoints = new b3Vec3[proxyCount];
        b3Transform inverse = b3InvertTransform(shapeTransform);
        b3Matrix3 rotation = b3MakeMatrixFromQuat(inverse.q);
        for (int i = 0; i < proxyCount; ++i) {
            localPoints[i] = b3Add(b3MulMV(rotation, proxy.points[i]), inverse.p);
        }
        b3ShapeProxy localProxy = new b3ShapeProxy(localPoints, proxyCount, proxy.radius);
        b3AABB bounds = b3MakeAABB(localPoints, proxyCount, proxy.radius);
        b3Vec3 inverseScale = inverseScale(shape.scale);
        b3Vec3 t1 = b3Mul(inverseScale, bounds.lowerBound);
        b3Vec3 t2 = b3Mul(inverseScale, bounds.upperBound);
        b3Vec3 queryMin = b3Min(t1, t2);
        b3Vec3 queryMax = b3Max(t1, t2);
        b3Vec3 queryCenter = b3MulSV(0.5f, b3Add(queryMin, queryMax));
        b3Vec3 queryExtent = b3Sub(queryMax, queryCenter);

        b3DistanceInput input = new b3DistanceInput();
        input.proxyB = localProxy;
        input.transform = b3Transform_identity.copy();
        input.useRadii = true;
        int[] stack = new int[256];
        int stackCount = 0;
        int nodeIndex = 0;
        while (true) {
            b3MeshNode node = shape.data.nodes[nodeIndex];
            if (testBoundsOverlap(node.lowerBound, node.upperBound, queryMin, queryMax)) {
                if (node.isLeaf()) {
                    for (int index = 0; index < node.triangleCount; ++index) {
                        int triangleIndex = node.triangleOffset + index;
                        b3MeshTriangle triangle = shape.data.triangles[triangleIndex];
                        b3Vec3 v1 = shape.data.vertices[triangle.index1];
                        b3Vec3 v2 = shape.data.vertices[triangle.index2];
                        b3Vec3 v3 = shape.data.vertices[triangle.index3];
                        if (testBoundsTriangleOverlap(queryCenter, queryExtent, v1, v2, v3)) {
                            b3Vec3[] triangleVertices = {
                                    b3Mul(shape.scale, v1), b3Mul(shape.scale, v2), b3Mul(shape.scale, v3)
                            };
                            input.proxyA = new b3ShapeProxy(triangleVertices, 3, 0.0f);
                            b3DistanceOutput output = b3ShapeDistance(input, new b3SimplexCache(), null, 0);
                            if (output.distance < 0.1f * B3_LINEAR_SLOP()) {
                                return true;
                            }
                        }
                    }
                } else {
                    stack[stackCount++] = nodeIndex + node.childOffset;
                    nodeIndex += 1;
                    continue;
                }
            }
            if (stackCount == 0) {
                break;
            }
            nodeIndex = stack[--stackCount];
        }
        return false;
    }

    static b3CastOutput rayCastMesh(b3Mesh mesh, b3RayCastInput input) {
        checkMesh(mesh);
        if (input == null || !b3IsValidRay(input)) {
            throw new IllegalArgumentException("invalid mesh ray cast input");
        }
        b3CastOutput best = new b3CastOutput();
        best.fraction = input.maxFraction;
        best.triangleIndex = B3_NULL_INDEX;
        b3Vec3 inverseScale = inverseScale(mesh.scale);
        boolean reflected = mesh.scale.x * mesh.scale.y * mesh.scale.z < 0.0f;
        b3Vec3 rayStart = input.origin;
        b3Vec3 rayDelta = input.translation;
        b3Vec3 unscaledStart = b3Mul(inverseScale, rayStart);
        b3Vec3 unscaledDelta = b3Mul(inverseScale, rayDelta);
        b3Vec3 unscaledEnd = b3MulAdd(unscaledStart, input.maxFraction, unscaledDelta);
        b3Vec3 rayMin = b3Min(unscaledStart, unscaledEnd);
        b3Vec3 rayMax = b3Max(unscaledStart, unscaledEnd);
        int[] stack = new int[256];
        int stackCount = 0;
        int nodeIndex = 0;
        while (true) {
            b3MeshNode node = mesh.data.nodes[nodeIndex];
            if (testBoundsOverlap(node.lowerBound, node.upperBound, rayMin, rayMax)
                    && testBoundsRayOverlap(node.lowerBound, node.upperBound, unscaledStart, unscaledDelta)) {
                if (node.isLeaf()) {
                    for (int index = 0; index < node.triangleCount; ++index) {
                        int triangleIndex = node.triangleOffset + index;
                        b3MeshTriangle triangle = mesh.data.triangles[triangleIndex];
                        b3Vec3 v1 = b3Mul(mesh.scale, mesh.data.vertices[triangle.index1]);
                        b3Vec3 v2 = b3Mul(mesh.scale,
                                mesh.data.vertices[reflected ? triangle.index3 : triangle.index2]);
                        b3Vec3 v3 = b3Mul(mesh.scale,
                                mesh.data.vertices[reflected ? triangle.index2 : triangle.index3]);
                        float alpha = intersectRayTriangle(rayStart, rayDelta, v1, v2, v3);
                        if (alpha < best.fraction) {
                            best.normal = b3Normalize(b3Cross(b3Sub(v2, v1), b3Sub(v3, v1)));
                            best.point = b3MulAdd(input.origin, alpha, input.translation);
                            best.fraction = alpha;
                            best.triangleIndex = triangleIndex;
                            best.materialIndex = mesh.data.materialIndices[triangleIndex] & 0xFF;
                            best.hit = true;
                            unscaledEnd = b3MulAdd(unscaledStart, alpha, unscaledDelta);
                            rayMin = b3Min(unscaledStart, unscaledEnd);
                            rayMax = b3Max(unscaledStart, unscaledEnd);
                        }
                    }
                } else {
                    int left = nodeIndex + 1;
                    int right = nodeIndex + node.childOffset;
                    if (component(unscaledDelta, node.axis) > 0.0f) {
                        stack[stackCount++] = right;
                        nodeIndex = left;
                    } else {
                        stack[stackCount++] = left;
                        nodeIndex = right;
                    }
                    continue;
                }
            }
            if (stackCount == 0) {
                break;
            }
            nodeIndex = stack[--stackCount];
        }
        return best;
    }

    static b3CastOutput shapeCastMesh(b3Mesh mesh, b3ShapeCastInput input) {
        checkMesh(mesh);
        if (input == null || input.proxy == null || input.translation == null) {
            throw new IllegalArgumentException("complete mesh shape cast input is required");
        }
        b3CastOutput best = new b3CastOutput();
        best.fraction = input.maxFraction;
        best.triangleIndex = B3_NULL_INDEX;
        b3AABB shapeBounds = b3MakeAABB(input.proxy.points, input.proxy.count, input.proxy.radius);
        b3Vec3 center = b3AABB_Center(shapeBounds);
        b3Vec3 shapeExtent = b3AABB_Extents(shapeBounds);
        b3Vec3 rayStart = center;
        b3Vec3 rayDelta = input.translation;
        b3Vec3 rayEnd = b3MulAdd(rayStart, input.maxFraction, rayDelta);
        b3Vec3 rayMin = b3Min(rayStart, rayEnd);
        b3Vec3 rayMax = b3Max(rayStart, rayEnd);
        b3Vec3 inverseScale = inverseScale(mesh.scale);
        b3Vec3 unscaledShapeExtent = b3Mul(b3Abs(inverseScale), shapeExtent);
        boolean reflected = mesh.scale.x * mesh.scale.y * mesh.scale.z < 0.0f;
        b3Vec3 unscaledStart = b3Mul(inverseScale, rayStart);
        b3Vec3 unscaledDelta = b3Mul(inverseScale, rayDelta);
        b3Vec3 unscaledEnd = b3MulAdd(unscaledStart, input.maxFraction, unscaledDelta);
        b3Vec3 unscaledRayMin = b3Min(unscaledStart, unscaledEnd);
        b3Vec3 unscaledRayMax = b3Max(unscaledStart, unscaledEnd);
        int[] stack = new int[256];
        int stackCount = 0;
        int nodeIndex = 0;
        while (true) {
            b3MeshNode node = mesh.data.nodes[nodeIndex];
            b3Vec3 nodeMin = b3Sub(node.lowerBound, unscaledShapeExtent);
            b3Vec3 nodeMax = b3Add(node.upperBound, unscaledShapeExtent);
            if (testBoundsOverlap(nodeMin, nodeMax, unscaledRayMin, unscaledRayMax)
                    && testBoundsRayOverlap(nodeMin, nodeMax, unscaledStart, unscaledDelta)) {
                if (node.isLeaf()) {
                    for (int index = 0; index < node.triangleCount; ++index) {
                        int triangleIndex = node.triangleOffset + index;
                        b3MeshTriangle triangle = mesh.data.triangles[triangleIndex];
                        b3Vec3 v1 = b3Mul(mesh.scale, mesh.data.vertices[triangle.index1]);
                        b3Vec3 v2 = b3Mul(mesh.scale,
                                mesh.data.vertices[reflected ? triangle.index3 : triangle.index2]);
                        b3Vec3 v3 = b3Mul(mesh.scale,
                                mesh.data.vertices[reflected ? triangle.index2 : triangle.index3]);
                        b3Vec3 triangleMin = b3Sub(b3Min(v1, b3Min(v2, v3)), shapeExtent);
                        b3Vec3 triangleMax = b3Add(b3Max(v1, b3Max(v2, v3)), shapeExtent);
                        if (testBoundsOverlap(triangleMin, triangleMax, rayMin, rayMax)) {
                            b3Vec3 origin = v1;
                            b3Vec3[] triangleVertices = {
                                    new b3Vec3(), b3Sub(v2, origin), b3Sub(v3, origin)
                            };
                            b3ShapeCastPairInput pairInput = new b3ShapeCastPairInput();
                            pairInput.proxyA = new b3ShapeProxy(triangleVertices, 3, 0.0f);
                            pairInput.proxyB = input.proxy;
                            pairInput.transform = new b3Transform(b3Neg(origin), b3Quat_identity);
                            pairInput.maxFraction = best.fraction;
                            pairInput.translationB = input.translation;
                            pairInput.canEncroach = input.canEncroach;
                            b3CastOutput pairOutput = b3ShapeCast(pairInput);
                            if (pairOutput.hit) {
                                pairOutput.point = b3Add(pairOutput.point, origin);
                                pairOutput.triangleIndex = triangleIndex;
                                pairOutput.materialIndex = mesh.data.materialIndices[triangleIndex] & 0xFF;
                                best = pairOutput;
                                rayEnd = b3MulAdd(rayStart, pairOutput.fraction, rayDelta);
                                rayMin = b3Min(rayStart, rayEnd);
                                rayMax = b3Max(rayStart, rayEnd);
                                unscaledEnd = b3MulAdd(unscaledStart, pairOutput.fraction, unscaledDelta);
                                unscaledRayMin = b3Min(unscaledStart, unscaledEnd);
                                unscaledRayMax = b3Max(unscaledStart, unscaledEnd);
                            }
                        }
                    }
                } else {
                    int left = nodeIndex + 1;
                    int right = nodeIndex + node.childOffset;
                    if (component(unscaledDelta, node.axis) > 0.0f) {
                        stack[stackCount++] = right;
                        nodeIndex = left;
                    } else {
                        stack[stackCount++] = left;
                        nodeIndex = right;
                    }
                    continue;
                }
            }
            if (stackCount == 0) {
                break;
            }
            nodeIndex = stack[--stackCount];
        }
        return best;
    }

    static int collideMoverAndMesh(b3PlaneResult[] planes, int capacity, b3Mesh shape, b3Capsule mover) {
        checkMesh(shape);
        if (capacity <= 0) {
            return 0;
        }
        if (planes == null || capacity > planes.length || mover == null) {
            throw new IllegalArgumentException("invalid mesh mover collision output");
        }
        b3Vec3 center = b3Lerp(mover.center1, mover.center2, .5f);
        boolean ccw = shape.scale.x * shape.scale.y * shape.scale.z > 0;
        b3SimplexCache cache = new b3SimplexCache();
        b3DistanceInput distanceInput = new b3DistanceInput();
        distanceInput.proxyB = new b3ShapeProxy(new b3Vec3[] { mover.center1, mover.center2 }, 2, 0.0f);
        distanceInput.transform = b3Transform_identity.copy();
        distanceInput.useRadii = false;
        b3Vec3 radius = new b3Vec3(mover.radius, mover.radius, mover.radius);
        b3Vec3 boundsMin = b3Sub(b3Min(mover.center1, mover.center2), radius);
        b3Vec3 boundsMax = b3Add(b3Max(mover.center1, mover.center2), radius);
        b3Vec3 inverseScale = inverseScale(shape.scale);
        b3Vec3 t1 = b3Mul(inverseScale, boundsMin);
        b3Vec3 t2 = b3Mul(inverseScale, boundsMax);
        b3Vec3 queryMin = b3Min(t1, t2);
        b3Vec3 queryMax = b3Max(t1, t2);
        b3Vec3 queryCenter = b3MulSV(0.5f, b3Add(queryMin, queryMax));
        b3Vec3 queryExtent = b3Sub(queryMax, queryCenter);
        int[] stack = new int[256];
        int stackCount = 0;
        int nodeIndex = 0;
        int planeCount = 0;
        while (planeCount < capacity) {
            b3MeshNode node = shape.data.nodes[nodeIndex];
            if (testBoundsOverlap(node.lowerBound, node.upperBound, queryMin, queryMax)) {
                if (node.isLeaf()) {
                    for (int index = 0; index < node.triangleCount; ++index) {
                        int triangleIndex = node.triangleOffset + index;
                        b3MeshTriangle triangle = shape.data.triangles[triangleIndex];
                        b3Vec3 v1 = shape.data.vertices[triangle.index1];
                        b3Vec3 v2 = shape.data.vertices[triangle.index2];
                        b3Vec3 v3 = shape.data.vertices[triangle.index3];
                        if (!ccw) {
                            b3Vec3 swap = v2;
                            v2 = v3;
                            v3 = swap;
                        }
                        if (testBoundsTriangleOverlap(queryCenter, queryExtent, v1, v2, v3)) {
                            b3Vec3[] vertices = {
                                    b3Mul(shape.scale, v1), b3Mul(shape.scale, v2), b3Mul(shape.scale, v3)
                            };
                            if (signedVolume(vertices[0], vertices[1], vertices[2], center) < 0) {
                                continue;
                            }
                            cache.count = 0;
                            distanceInput.proxyA = new b3ShapeProxy(vertices, 3, 0.0f);
                            b3DistanceOutput output = b3ShapeDistance(
                                    distanceInput, cache, null, 0);
                            if (output.distance != 0.0f && output.distance <= mover.radius) {
                                b3PlaneResult result = new b3PlaneResult();
                                result.plane = new b3Plane(output.normal, mover.radius - output.distance);
                                result.point = output.pointA.copy();
                                result.triangleIndex = triangleIndex;
                                result.materialIndex = shape.data.materialIndices[triangleIndex] & 255;
                                planes[planeCount++] = result;
                                if (planeCount == capacity) {
                                    return planeCount;
                                }
                            }
                        }
                    }
                } else {
                    stack[stackCount++] = nodeIndex + node.childOffset;
                    nodeIndex += 1;
                    continue;
                }
            }
            if (stackCount == 0) {
                break;
            }
            nodeIndex = stack[--stackCount];
        }
        return planeCount;
    }

    static float signedVolume(b3Vec3 a, b3Vec3 b, b3Vec3 c, b3Vec3 point) {
        float e1x = b.x - a.x;
        float e1y = b.y - a.y;
        float e1z = b.z - a.z;
        float e2x = c.x - a.x;
        float e2y = c.y - a.y;
        float e2z = c.z - a.z;
        float nx = e1y * e2z - e1z * e2y;
        float ny = e1z * e2x - e1x * e2z;
        float nz = e1x * e2y - e1y * e2x;
        return nx * (point.x - a.x) + ny * (point.y - a.y) + nz * (point.z - a.z);
    }

    static void queryMesh(b3Mesh mesh, b3AABB bounds, b3MeshQueryFcn fcn, Object context) {
        checkMesh(mesh);
        if (bounds == null || fcn == null) {
            throw new IllegalArgumentException("complete mesh query input is required");
        }
        boolean clockwise = mesh.scale.x * mesh.scale.y * mesh.scale.z > 0.0f;
        b3Vec3 inverseScale = inverseScale(mesh.scale);
        b3Vec3 t1 = b3Mul(inverseScale, bounds.lowerBound);
        b3Vec3 t2 = b3Mul(inverseScale, bounds.upperBound);
        b3Vec3 queryMin = b3Min(t1, t2);
        b3Vec3 queryMax = b3Max(t1, t2);
        b3Vec3 queryCenter = b3MulSV(0.5f, b3Add(queryMin, queryMax));
        b3Vec3 queryExtent = b3Sub(queryMax, queryCenter);
        int[] stack = new int[256];
        int stackCount = 0;
        int nodeIndex = 0;
        while (true) {
            b3MeshNode node = mesh.data.nodes[nodeIndex];
            if (testBoundsOverlap(node.lowerBound, node.upperBound, queryMin, queryMax)) {
                if (node.isLeaf()) {
                    for (int index = 0; index < node.triangleCount; ++index) {
                        int triangleIndex = node.triangleOffset + index;
                        b3MeshTriangle triangle = mesh.data.triangles[triangleIndex];
                        b3Vec3 v1 = mesh.data.vertices[triangle.index1];
                        b3Vec3 v2 = mesh.data.vertices[triangle.index2];
                        b3Vec3 v3 = mesh.data.vertices[triangle.index3];
                        if (testBoundsTriangleOverlap(queryCenter, queryExtent, v1, v2, v3)) {
                            b3Vec3 a = b3Mul(mesh.scale, v1);
                            b3Vec3 b = b3Mul(mesh.scale, clockwise ? v2 : v3);
                            b3Vec3 c = b3Mul(mesh.scale, clockwise ? v3 : v2);
                            if (!fcn.invoke(a, b, c, triangleIndex, context)) {
                                return;
                            }
                        }
                    }
                } else {
                    stack[stackCount++] = nodeIndex + node.childOffset;
                    nodeIndex += 1;
                    continue;
                }
            }
            if (stackCount == 0) {
                break;
            }
            nodeIndex = stack[--stackCount];
        }
    }

    private static void checkMesh(b3Mesh mesh) {
        if (mesh == null || mesh.data == null || mesh.scale == null || mesh.data.nodes.length == 0
                || mesh.scale.x == 0.0f || mesh.scale.y == 0.0f || mesh.scale.z == 0.0f) {
            throw new IllegalArgumentException("valid mesh and non-zero scale are required");
        }
    }

    private static b3Vec3 inverseScale(b3Vec3 scale) {
        return new b3Vec3(1.0f / scale.x, 1.0f / scale.y, 1.0f / scale.z);
    }

    private static boolean testBoundsOverlap(b3Vec3 min1, b3Vec3 max1, b3Vec3 min2, b3Vec3 max2) {
        b3Vec3 separation = b3Max(b3Sub(min2, max1), b3Sub(min1, max2));
        return separation.x <= 0.0f && separation.y <= 0.0f && separation.z <= 0.0f;
    }

    static boolean testBoundsRayOverlap(b3Vec3 nodeMin, b3Vec3 nodeMax,
            b3Vec3 rayStart, b3Vec3 rayDelta) {
        b3Vec3 center = b3MulSV(0.5f, b3Add(nodeMin, nodeMax));
        b3Vec3 extent = b3Sub(nodeMax, center);
        b3Vec3 shiftedStart = b3Sub(rayStart, center);
        b3Vec3 separation = b3Sub(b3Abs(b3Cross(rayDelta, shiftedStart)),
                modifiedCross(b3Abs(rayDelta), extent));
        return separation.x <= 0.0f && separation.y <= 0.0f && separation.z <= 0.0f;
    }

    static boolean testBoundsTriangleOverlap(b3Vec3 nodeCenter, b3Vec3 nodeExtent,
            b3Vec3 vertex1, b3Vec3 vertex2, b3Vec3 vertex3) {
        b3Vec3 v1 = b3Sub(vertex1, nodeCenter);
        b3Vec3 v2 = b3Sub(vertex2, nodeCenter);
        b3Vec3 v3 = b3Sub(vertex3, nodeCenter);
        b3Vec3 triangleMin = b3Min(v1, b3Min(v2, v3));
        b3Vec3 triangleMax = b3Max(v1, b3Max(v2, v3));
        b3Vec3 faceSeparation = b3Max(b3Sub(triangleMin, nodeExtent),
                b3Neg(b3Add(triangleMax, nodeExtent)));
        if (anyGreaterZero(faceSeparation)) {
            return false;
        }
        b3Vec3 edge1 = b3Sub(v2, v1);
        b3Vec3 edge2 = b3Sub(v3, v2);
        b3Vec3 edge3 = b3Sub(v1, v3);
        b3Vec3 normal = b3Cross(edge1, edge2);
        if (b3AbsFloat(b3Dot(normal, v1)) - b3Dot(b3Abs(normal), nodeExtent) > 0.0f) {
            return false;
        }
        b3Vec3 separation1 = b3Sub(b3Sub(b3Abs(b3Cross(edge1, b3Add(v1, v3))),
                b3Abs(b3Cross(edge1, edge3))), b3MulSV(2.0f, modifiedCross(b3Abs(edge1), nodeExtent)));
        if (anyGreaterZero(separation1)) {
            return false;
        }
        b3Vec3 separation2 = b3Sub(b3Sub(b3Abs(b3Cross(edge2, b3Add(v1, v2))),
                b3Abs(b3Cross(edge2, edge1))), b3MulSV(2.0f, modifiedCross(b3Abs(edge2), nodeExtent)));
        if (anyGreaterZero(separation2)) {
            return false;
        }
        b3Vec3 separation3 = b3Sub(b3Sub(b3Abs(b3Cross(edge3, b3Add(v2, v3))),
                b3Abs(b3Cross(edge3, edge2))), b3MulSV(2.0f, modifiedCross(b3Abs(edge3), nodeExtent)));
        return !anyGreaterZero(separation3);
    }

    static float intersectRayTriangle(b3Vec3 rayStart, b3Vec3 rayDelta,
            b3Vec3 vertex1, b3Vec3 vertex2, b3Vec3 vertex3) {
        b3Vec3 edge1 = b3Sub(vertex3, vertex2);
        b3Vec3 edge2 = b3Sub(vertex1, vertex3);
        b3Vec3 edge3 = b3Sub(vertex2, vertex1);
        b3Vec3 midpoint1 = b3MulSV(0.5f, b3Add(vertex2, vertex3));
        b3Vec3 midpoint2 = b3MulSV(0.5f, b3Add(vertex3, vertex1));
        b3Vec3 midpoint3 = b3MulSV(0.5f, b3Add(vertex1, vertex2));
        float volume1 = b3Dot(b3Cross(edge1, b3Sub(midpoint1, rayStart)), rayDelta);
        float volume2 = b3Dot(b3Cross(edge2, b3Sub(midpoint2, rayStart)), rayDelta);
        float volume3 = b3Dot(b3Cross(edge3, b3Sub(midpoint3, rayStart)), rayDelta);
        if (volume1 < 0.0f || volume2 < 0.0f || volume3 < 0.0f) {
            return 1.0f;
        }
        edge1 = b3Sub(vertex2, vertex1);
        edge2 = b3Sub(vertex3, vertex1);
        b3Vec3 normal = b3Cross(edge1, edge2);
        float denominator = b3Dot(normal, rayDelta);
        if (denominator >= 0.0f) {
            return 1.0f;
        }
        float fraction = b3Dot(normal, b3Sub(vertex1, rayStart)) / denominator;
        if (fraction <= 0.0f) {
            return 1.0f;
        }
        return b3MinFloat(fraction, 1.0f);
    }

    private static b3Vec3 modifiedCross(b3Vec3 a, b3Vec3 b) {
        return new b3Vec3(a.y * b.z + a.z * b.y, a.z * b.x + a.x * b.z,
                a.x * b.y + a.y * b.x);
    }

    private static boolean anyGreaterZero(b3Vec3 value) {
        return value.x > 0.0f || value.y > 0.0f || value.z > 0.0f;
    }

    private static int[] gridIndices(int xCount, int zCount) {
        int[] indices = new int[6 * xCount * zCount];
        int index = 0;
        for (int ix = 0; ix < xCount; ++ix) {
            for (int iz = 0; iz < zCount; ++iz) {
                int i1 = iz + (zCount + 1) * ix;
                int i2 = i1 + 1;
                int i3 = i2 + zCount + 1;
                int i4 = i3 - 1;
                indices[index++] = i1;
                indices[index++] = i2;
                indices[index++] = i3;
                indices[index++] = i3;
                indices[index++] = i4;
                indices[index++] = i1;
            }
        }
        return indices;
    }

    private static b3MeshDef def(b3Vec3[] vertices, int[] indices, byte[] materials,
            boolean median, boolean identifyEdges) {
        b3MeshDef def = new b3MeshDef();
        def.vertices = vertices;
        def.vertexCount = vertices.length;
        def.indices = indices;
        def.triangleCount = indices.length / 3;
        def.materialIndices = materials;
        def.useMedianSplit = median;
        def.identifyEdges = identifyEdges;
        return def;
    }

    private static final class WeldResult {
        b3Vec3[] vertices;
        int[] indices;
    }

    private static WeldResult weldVertices(b3Vec3[] sourceVertices, int vertexCount,
            int[] sourceIndices, int indexCount, float tolerance) {
        float cellSize = 2.0f * tolerance;
        List<VertexNode> nodes = new ArrayList<>(vertexCount);
        Map<Long, Integer> map = new HashMap<>();
        int[] mapping = new int[vertexCount];
        List<b3Vec3> unique = new ArrayList<>(vertexCount);
        for (int currentIndex = 0; currentIndex < vertexCount; ++currentIndex) {
            b3Vec3 vertex = sourceVertices[currentIndex];
            int baseX = (int) Math.floor(vertex.x / cellSize);
            int baseY = (int) Math.floor(vertex.y / cellSize);
            int baseZ = (int) Math.floor(vertex.z / cellSize);
            int duplicateIndex = -1;
            outer: for (int dx = -1; dx <= 1; ++dx) {
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dz = -1; dz <= 1; ++dz) {
                        long key = cellKey(baseX + dx, baseY + dy, baseZ + dz);
                        Integer nodeIndex = map.get(key);
                        while (nodeIndex != null && nodeIndex != -1) {
                            VertexNode node = nodes.get(nodeIndex);
                            b3Vec3 other = sourceVertices[node.vertexIndex];
                            if (Math.abs(vertex.x - other.x) <= tolerance
                                    && Math.abs(vertex.y - other.y) <= tolerance
                                    && Math.abs(vertex.z - other.z) <= tolerance) {
                                duplicateIndex = node.vertexIndex;
                                break outer;
                            }
                            nodeIndex = node.nextNodeIndex;
                        }
                    }
                }
            }
            if (duplicateIndex == -1) {
                mapping[currentIndex] = unique.size();
                unique.add(vertex.copy());
                long key = cellKey(baseX, baseY, baseZ);
                int previous = map.getOrDefault(key, -1);
                map.put(key, nodes.size());
                nodes.add(new VertexNode(currentIndex, previous));
            } else {
                mapping[currentIndex] = mapping[duplicateIndex];
            }
        }
        WeldResult result = new WeldResult();
        result.vertices = unique.toArray(new b3Vec3[0]);
        result.indices = new int[indexCount];
        for (int i = 0; i < indexCount; ++i) {
            result.indices[i] = mapping[sourceIndices[i]];
        }
        return result;
    }

    private static long cellKey(int x, int y, int z) {
        long key = 0L;
        key ^= (long) x + 0x9e3779b9L + (key << 6) + (key >>> 2);
        key ^= (long) y + 0x9e3779b9L + (key << 6) + (key >>> 2);
        key ^= (long) z + 0x9e3779b9L + (key << 6) + (key >>> 2);
        return key;
    }

    private static int buildRecursive(List<b3MeshNode> nodes, Primitive[] primitives,
            int start, int count, boolean median, int[] height) {
        if (count > DESIRED_TRIANGLES_PER_LEAF) {
            Split split = median ? splitMedian(primitives, start, count) : splitSah(primitives, start, count);
            if (split.axis < 0) {
                if (count > MAXIMUM_TRIANGLES_PER_LEAF) {
                    split = splitHalf(primitives, start, count);
                } else {
                    b3AABB bounds = emptyBounds();
                    for (int i = 0; i < count; ++i) {
                        bounds = b3AABB_Union(bounds, primitives[start + i].aabb);
                    }
                    int index = nodes.size();
                    nodes.add(makeLeaf(bounds, count, start));
                    return index;
                }
            }
            int index = nodes.size();
            nodes.add(new b3MeshNode());
            int[] leftHeight = new int[1];
            int[] rightHeight = new int[1];
            int leftIndex = buildRecursive(nodes, primitives, start, split.index, median, leftHeight);
            int rightIndex = buildRecursive(nodes, primitives, start + split.index, count - split.index,
                    median, rightHeight);
            height[0] = b3MaxInt(leftHeight[0], rightHeight[0]) + 1;
            b3MeshNode node = nodes.get(index);
            node.axis = split.axis;
            node.childOffset = rightIndex - index;
            node.data = node.axis | node.childOffset << 2;
            b3AABB bounds = b3AABB_Union(split.leftBounds, split.rightBounds);
            node.lowerBound = bounds.lowerBound.copy();
            node.upperBound = bounds.upperBound.copy();
            node.triangleOffset = 0;
            if (leftIndex != index + 1) {
                throw new IllegalStateException("mesh BVH preorder invariant failed");
            }
            return index;
        }
        b3AABB bounds = emptyBounds();
        for (int i = 0; i < count; ++i) {
            bounds = b3AABB_Union(bounds, primitives[start + i].aabb);
        }
        int index = nodes.size();
        nodes.add(makeLeaf(bounds, count, start));
        height[0] = 1;
        return index;
    }

    private static b3MeshNode makeLeaf(b3AABB bounds, int triangleCount, int triangleOffset) {
        b3MeshNode node = new b3MeshNode();
        node.type = 3;
        node.triangleCount = triangleCount;
        node.data = 3 | triangleCount << 2;
        node.triangleOffset = triangleOffset;
        node.lowerBound = bounds.lowerBound.copy();
        node.upperBound = bounds.upperBound.copy();
        return node;
    }

    private static Split splitSah(Primitive[] primitives, int start, int count) {
        Split split = new Split();
        b3AABB bounds = new b3AABB(primitives[start].center, primitives[start].center);
        for (int i = 1; i < count; ++i) {
            bounds = addPoint(bounds, primitives[start + i].center);
        }
        int bestBucket = -1;
        float bestCost = Float.MAX_VALUE;
        for (int axis = 0; axis < 3; ++axis) {
            if (component(b3AABB_Extents(bounds), axis) < B3_LINEAR_SLOP()) {
                continue;
            }
            Bucket[] buckets = new Bucket[BIN_COUNT];
            for (int i = 0; i < BIN_COUNT; ++i) {
                buckets[i] = new Bucket();
            }
            float factor = BIN_COUNT * (1.0f - Math.ulp(1.0f))
                    / (component(bounds.upperBound, axis) - component(bounds.lowerBound, axis));
            for (int i = 0; i < count; ++i) {
                Primitive primitive = primitives[start + i];
                int bucket = (int) (factor
                        * (component(primitive.center, axis) - component(bounds.lowerBound, axis)));
                ++buckets[bucket].count;
                buckets[bucket].bounds = b3AABB_Union(buckets[bucket].bounds, primitive.aabb);
            }
            for (int i = 0; i < BIN_COUNT - 1; ++i) {
                int leftCount = 0;
                b3AABB leftBounds = emptyBounds();
                for (int k = 0; k <= i; ++k) {
                    leftCount += buckets[k].count;
                    leftBounds = b3AABB_Union(leftBounds, buckets[k].bounds);
                }
                int rightCount = 0;
                b3AABB rightBounds = emptyBounds();
                for (int k = i + 1; k < BIN_COUNT; ++k) {
                    rightCount += buckets[k].count;
                    rightBounds = b3AABB_Union(rightBounds, buckets[k].bounds);
                }
                if (leftCount > 0 && rightCount > 0) {
                    float cost = leftCount * b3AABB_Area(leftBounds) + rightCount * b3AABB_Area(rightBounds);
                    if (cost < bestCost) {
                        bestBucket = i;
                        bestCost = cost;
                        split.axis = axis;
                        split.index = leftCount;
                        split.leftBounds = leftBounds;
                        split.rightBounds = rightBounds;
                    }
                }
            }
        }
        if (bestBucket >= 0) {
            int axis = split.axis;
            float factor = BIN_COUNT * (1.0f - Math.ulp(1.0f))
                    / (component(bounds.upperBound, axis) - component(bounds.lowerBound, axis));
            int splitIndex = 0;
            for (int i = 0; i < count; ++i) {
                int bucket = (int) (factor * (component(primitives[start + i].center, axis)
                        - component(bounds.lowerBound, axis)));
                if (bucket <= bestBucket) {
                    swap(primitives, start + i, start + splitIndex++);
                }
            }
        }
        return split;
    }

    private static Split splitHalf(Primitive[] primitives, int start, int count) {
        Split split = new Split();
        split.index = count / 2;
        split.leftBounds = emptyBounds();
        for (int i = 0; i < split.index; ++i) {
            split.leftBounds = b3AABB_Union(split.leftBounds, primitives[start + i].aabb);
        }
        split.rightBounds = emptyBounds();
        for (int i = split.index; i < count; ++i) {
            split.rightBounds = b3AABB_Union(split.rightBounds, primitives[start + i].aabb);
        }
        b3Vec3 extent = b3AABB_Extents(b3AABB_Union(split.leftBounds, split.rightBounds));
        split.axis = extent.x < extent.y ? (extent.y < extent.z ? 2 : 1) : (extent.x < extent.z ? 2 : 0);
        return split;
    }

    private static Split splitMedian(Primitive[] primitives, int start, int count) {
        b3Vec3 lower = primitives[start].center.copy();
        b3Vec3 upper = primitives[start].center.copy();
        for (int i = 1; i < count; ++i) {
            lower = b3Min(lower, primitives[start + i].center);
            upper = b3Max(upper, primitives[start + i].center);
        }
        b3Vec3 d = b3Sub(upper, lower);
        b3Vec3 c = b3MulSV(0.5f, b3Add(lower, upper));
        Split split = new Split();
        int axis = d.x >= d.y && d.x >= d.z ? 0 : (d.y >= d.z ? 1 : 2);
        split.axis = axis;
        float pivot = component(c, axis);
        int i1 = 0;
        int i2 = count;
        while (i1 < i2) {
            while (i1 < i2 && component(primitives[start + i1].center, axis) < pivot) {
                ++i1;
            }
            while (i1 < i2 && component(primitives[start + i2 - 1].center, axis) >= pivot) {
                --i2;
            }
            if (i1 < i2) {
                swap(primitives, start + i1, start + i2 - 1);
                ++i1;
                --i2;
            }
        }
        if (i1 == 0 || i1 == count - 1) {
            i1 = count / 2;
        }
        split.index = i1;
        split.leftBounds = emptyBounds();
        for (int i = 0; i < i1; ++i) {
            split.leftBounds = b3AABB_Union(split.leftBounds, primitives[start + i].aabb);
        }
        split.rightBounds = emptyBounds();
        for (int i = i1; i < count; ++i) {
            split.rightBounds = b3AABB_Union(split.rightBounds, primitives[start + i].aabb);
        }
        return split;
    }

    private static boolean sortMeshTriangles(b3MeshData mesh) {
        b3MeshTriangle[] tempTriangles = new b3MeshTriangle[mesh.triangleCount];
        byte[] tempMaterials = new byte[mesh.triangleCount];
        int offset = 0;
        int[] stack = new int[256];
        int count = 0;
        stack[count++] = 0;
        while (count > 0) {
            int nodeIndex = stack[--count];
            b3MeshNode node = mesh.nodes[nodeIndex];
            if (!node.isLeaf()) {
                if (count >= 254) {
                    return false;
                }
                stack[count++] = nodeIndex + node.childOffset;
                stack[count++] = nodeIndex + 1;
            } else {
                for (int triangle = 0; triangle < node.triangleCount; ++triangle) {
                    int index = node.triangleOffset + triangle;
                    tempTriangles[offset + triangle] = mesh.triangles[index];
                    tempMaterials[offset + triangle] = mesh.materialIndices[index];
                }
                node.triangleOffset = offset;
                offset += node.triangleCount;
            }
        }
        mesh.triangles = tempTriangles;
        mesh.materialIndices = tempMaterials;
        return true;
    }

    static void identifyEdges(b3MeshData mesh) {
        int triangleCount = mesh.triangleCount;
        MeshEdge[] edges = new MeshEdge[3 * triangleCount];
        mesh.edgeAngles = new byte[edges.length];
        Arrays.fill(mesh.edgeAngles, B3.B3_BOUNDARY_EDGE_ANGLE);
        mesh.vertexFlags = new byte[mesh.vertexCount];
        Arrays.fill(mesh.vertexFlags, (byte) B3.b3_flatVertex);
        b3Vec3[] normals = new b3Vec3[triangleCount];
        for (int i = 0; i < triangleCount; ++i) {
            b3MeshTriangle triangle = mesh.triangles[i];
            int[] a = { triangle.index1, triangle.index2, triangle.index3 };
            int[] b = { triangle.index2, triangle.index3, triangle.index1 };
            for (int e = 0; e < 3; ++e) {
                MeshEdge edge = new MeshEdge();
                edge.vertex1 = b3MinInt(a[e], b[e]);
                edge.vertex2 = b3MaxInt(a[e], b[e]);
                edge.triangle1 = i;
                edge.triangleEdgeIndex1 = e;
                edges[3 * i + e] = edge;
            }
            b3Vec3 v1 = mesh.vertices[triangle.index1];
            b3Vec3 v2 = mesh.vertices[triangle.index2];
            b3Vec3 v3 = mesh.vertices[triangle.index3];
            normals[i] = b3Normalize(b3Cross(b3Sub(v2, v1), b3Sub(v3, v1)));
        }
        Map<Long, Integer> map = new HashMap<>();
        map.put(edgeKey(edges[0]), 0);
        for (int i = 1; i < edges.length; ++i) {
            MeshEdge edge = edges[i];
            long key = edgeKey(edge);
            Integer otherIndex = map.get(key);
            if (otherIndex == null) {
                map.put(key, i);
            } else {
                MeshEdge base = edges[otherIndex];
                if (base.triangleCount == 1) {
                    base.triangle2 = edge.triangle1;
                    base.triangleEdgeIndex2 = edge.triangleEdgeIndex1;
                }
                ++base.triangleCount;
            }
        }
        int[] concave = { b3_concaveEdge1, b3_concaveEdge2, b3_concaveEdge3 };
        int[] inverse = { b3_inverseConcaveEdge1, b3_inverseConcaveEdge2, b3_inverseConcaveEdge3 };
        for (MeshEdge edge : edges) {
            if (edge.triangleCount != 2) {
                continue;
            }
            b3MeshTriangle triangle1 = mesh.triangles[edge.triangle1];
            b3MeshTriangle triangle2 = mesh.triangles[edge.triangle2];
            int opposite = edge.triangleEdgeIndex2 == 0 ? triangle2.index3
                    : (edge.triangleEdgeIndex2 == 1 ? triangle2.index1 : triangle2.index2);
            b3Vec3 v1 = mesh.vertices[triangle1.index1];
            b3Vec3 v2 = mesh.vertices[triangle1.index2];
            b3Vec3 v3 = mesh.vertices[triangle1.index3];
            b3Vec3 p = mesh.vertices[opposite];
            float signedVolume = b3Dot(b3Cross(b3Sub(v2, v1), b3Sub(v3, v1)), b3Sub(p, v1));
            float cosAngle = b3Dot(normals[edge.triangle1], normals[edge.triangle2]);
            int k1 = edge.triangleEdgeIndex1;
            int k2 = edge.triangleEdgeIndex2;
            int start = vertexIndex(triangle1, k1);
            if (start == vertexIndex(triangle2, (k2 + 1) % 3)) {
                b3Vec3 end = mesh.vertices[vertexIndex(triangle1, (k1 + 1) % 3)];
                b3Vec3 direction = b3Sub(end, mesh.vertices[start]);
                float y = b3Dot(normals[edge.triangle2], b3Cross(direction, normals[edge.triangle1]));
                float x = cosAngle * (float) Math.sqrt(b3Dot(direction, direction));
                float scaled = B3.b3Atan2(y, x) * (127.0f / B3_PI);
                int nearest = scaled >= 0 ? (int) (scaled + 0.5f) : -(int) (0.5f - scaled);
                byte angle = (byte) Math.max(-127, Math.min(127, nearest));
                mesh.edgeAngles[3 * edge.triangle1 + k1] = angle;
                mesh.edgeAngles[3 * edge.triangle2 + k2] = angle;
            }
            if (signedVolume > 0.0f || cosAngle > 0.9962f) {
                mesh.flags[edge.triangle1] |= (byte) concave[edge.triangleEdgeIndex1];
                mesh.flags[edge.triangle2] |= (byte) concave[edge.triangleEdgeIndex2];
            }
            if (signedVolume < 0.0f || cosAngle > 0.9962f) {
                mesh.flags[edge.triangle1] |= (byte) inverse[edge.triangleEdgeIndex1];
                mesh.flags[edge.triangle2] |= (byte) inverse[edge.triangleEdgeIndex2];
            }
        }
        for (int i = 0; i < edges.length; ++i) {
            int angle = mesh.edgeAngles[i];
            if (angle != 0) {
                MeshEdge edge = edges[i];
                mesh.vertexFlags[edge.vertex1] &= ~B3.b3_flatVertex;
                mesh.vertexFlags[edge.vertex2] &= ~B3.b3_flatVertex;
                if (angle < 0 && angle != B3.B3_BOUNDARY_EDGE_ANGLE) {
                    mesh.vertexFlags[edge.vertex1] |= B3.b3_concaveVertex;
                    mesh.vertexFlags[edge.vertex2] |= B3.b3_concaveVertex;
                }
            }
        }
        B3MeshNeighbors.buildRings(mesh, normals);
    }

    private static int vertexIndex(b3MeshTriangle triangle, int k) {
        return k == 0 ? triangle.index1 : k == 1 ? triangle.index2 : triangle.index3;
    }

    private static long edgeKey(MeshEdge edge) {
        return (long) edge.vertex1 << 32 | edge.vertex2 & 0xFFFFFFFFL;
    }

    private static long computeHash(b3MeshData mesh) {
        byte[] data = serialize(mesh, true);
        if (mesh.version == B3MeshFormat.VERSION || mesh.version == B3MeshFormat.CURRENT) {
            return b3Hash64NonZero(data, data.length);
        }
        int hash = b3Hash(B3_HASH_INIT, data, data.length);
        return Integer.toUnsignedLong(hash != 0 ? hash : 1);
    }

    static byte[] serialize(b3MeshData mesh, boolean clearHash) {
        if (mesh.version == B3MeshFormat.VERSION || mesh.version == B3MeshFormat.CURRENT) {
            return B3MeshFormat.write(mesh, clearHash);
        }
        ByteBuffer bytes = ByteBuffer.allocate(mesh.byteCount).order(ByteOrder.LITTLE_ENDIAN);
        bytes.putLong(0, mesh.version);
        bytes.putInt(8, mesh.byteCount);
        bytes.putInt(12, clearHash ? 0 : (int) mesh.hash);
        putVec(bytes, 16, mesh.bounds.lowerBound);
        putVec(bytes, 28, mesh.bounds.upperBound);
        bytes.putFloat(40, mesh.surfaceArea);
        bytes.putInt(44, mesh.treeHeight);
        bytes.putInt(48, mesh.degenerateCount);
        bytes.putInt(52, mesh.nodeOffset);
        bytes.putInt(56, mesh.nodeCount);
        bytes.putInt(60, mesh.vertexOffset);
        bytes.putInt(64, mesh.vertexCount);
        bytes.putInt(68, mesh.triangleOffset);
        bytes.putInt(72, mesh.triangleCount);
        bytes.putInt(76, mesh.materialOffset);
        bytes.putInt(80, mesh.materialCount);
        bytes.putInt(84, mesh.flagsOffset);
        for (int i = 0; i < mesh.nodeCount; ++i) {
            b3MeshNode node = mesh.nodes[i];
            int offset = mesh.nodeOffset + 32 * i;
            putVec(bytes, offset, node.lowerBound);
            int data = node.isLeaf() ? 3 | node.triangleCount << 2 : node.axis | node.childOffset << 2;
            node.data = data;
            bytes.putInt(offset + 12, data);
            putVec(bytes, offset + 16, node.upperBound);
            bytes.putInt(offset + 28, node.triangleOffset);
        }
        for (int i = 0; i < mesh.vertexCount; ++i) {
            putVec(bytes, mesh.vertexOffset + 12 * i, mesh.vertices[i]);
        }
        for (int i = 0; i < mesh.triangleCount; ++i) {
            int offset = mesh.triangleOffset + 12 * i;
            b3MeshTriangle triangle = mesh.triangles[i];
            bytes.putInt(offset, triangle.index1);
            bytes.putInt(offset + 4, triangle.index2);
            bytes.putInt(offset + 8, triangle.index3);
            bytes.put(mesh.materialOffset + i, mesh.materialIndices[i]);
            bytes.put(mesh.flagsOffset + i, mesh.flags[i]);
        }
        return bytes.array();
    }

    private static void putVec(ByteBuffer bytes, int offset, b3Vec3 value) {
        bytes.putFloat(offset, value.x);
        bytes.putFloat(offset + 4, value.y);
        bytes.putFloat(offset + 8, value.z);
    }

    private static b3AABB addPoint(b3AABB bounds, b3Vec3 point) {
        return new b3AABB(b3Min(bounds.lowerBound, point), b3Max(bounds.upperBound, point));
    }

    private static b3AABB emptyBounds() {
        return new b3AABB(new b3Vec3(Float.MAX_VALUE, Float.MAX_VALUE, Float.MAX_VALUE),
                new b3Vec3(-Float.MAX_VALUE, -Float.MAX_VALUE, -Float.MAX_VALUE));
    }

    private static float component(b3Vec3 value, int axis) {
        return axis == 0 ? value.x : (axis == 1 ? value.y : value.z);
    }

    private static void swap(Primitive[] values, int a, int b) {
        Primitive temp = values[a];
        values[a] = values[b];
        values[b] = temp;
    }

    private static int align8(int value) {
        return (value + 7) & ~7;
    }
}
