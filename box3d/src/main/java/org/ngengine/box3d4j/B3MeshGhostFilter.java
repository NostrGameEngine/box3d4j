package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DistanceSquared;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3_featureEdge1;
import static org.ngengine.box3d4j.B3.b3_featureHullFace;
import static org.ngengine.box3d4j.B3.b3_featureNone;
import static org.ngengine.box3d4j.B3.b3_featureShapeA;
import static org.ngengine.box3d4j.B3.b3_featureTriangleFace;
import static org.ngengine.box3d4j.B3.b3_featureVertex1;
import static org.ngengine.box3d4j.B3MeshNeighbors.TOLERANCE;

/**
 * Rejects normals owned by adjacent triangles. When a convex contact crosses a seam,
 * a face contact can replace the original edge or vertex contact.
 */
final class B3MeshGhostFilter {
    private enum Result {
        ADMIT, SKIP, SNAP, DROP
    }

    private final b3Mesh mesh;
    private final b3HeightFieldData field;
    private final b3Triangle triangle;
    private final b3Vec3[] v;
    private final b3Matrix3 rotation;
    private final b3LocalManifold manifold;
    private final int index;
    private final b3Vec3 face;
    private int ownerEdge;
    private int near;
    private int edgeMask;
    private int vertexMask;

    B3MeshGhostFilter(b3Mesh mesh, b3HeightFieldData field, b3Triangle triangle, b3Matrix3 rotation,
            b3LocalManifold manifold) {
        this.mesh = mesh;
        this.field = field;
        this.triangle = triangle;
        this.v = triangle.vertices;
        this.rotation = rotation;
        this.manifold = manifold;
        this.index = manifold.triangleIndex;
        this.face = manifold.triangleNormal;
        this.near = manifold.feature;
    }

    int pointFeature() {
        if (manifold.feature == b3_featureHullFace) {
            return near == b3_featureNone ? b3_featureTriangleFace : near;
        }
        return manifold.feature;
    }

    int apply(b3HullData hull, b3Sphere sphere, b3Capsule capsule, b3SATCache cache, boolean speculative) {
        float depth = B3MeshContacts.deepest(manifold);
        Result result = manifold.feature == b3_featureHullFace ? testHullFace(depth)
                : testNeighbors(manifold.feature, manifold.normal);
        int flags = 0;
        if (result == Result.SKIP && depth < -2 * B3_LINEAR_SLOP()) {
            flags |= B3.b3_meshContactDeep;
            if (sphere == null) {
                result = Result.SNAP;
            } else if (ownerEdge >= 0) {
                b3Vec3 normal = neighbor(ownerEdge);
                if (normal != null && b3Dot(normal, b3Sub(sphere.center, v[ownerEdge])) < 0) {
                    result = Result.ADMIT;
                }
            }
        }
        if (result != Result.ADMIT) {
            manifold.pointCount = 0;
        }
        if (result != Result.SNAP) {
            return flags;
        }
        if (capsule != null) {
            B3TriangleManifold.buildFaceContact(manifold, v, B3.b3MakePlaneFromPoints(v[0], v[1], v[2]),
                    capsule, true);
        } else if (hull != null) {
            b3SATCache faceCache = new b3SATCache();
            faceCache.type = B3.b3_manualFaceAxisA;
            B3.b3CollideTriangleAndHull(manifold, manifold.points.length, v[0], v[1], v[2], hull,
                    faceCache, speculative);
            if (manifold.pointCount > 0) {
                cache.type = faceCache.type;
                cache.separation = faceCache.separation;
                cache.indexA = faceCache.indexA;
                cache.indexB = faceCache.indexB;
                // The native face rebuild starts with an empty cache.
                cache.hit = 0;
            }
            if (depth > 0) {
                boundaryEdge(hull, (speculative ? 4 : 1) * B3_LINEAR_SLOP());
            }
        }
        return flags | B3.b3_meshContactSnapped;
    }

    b3Vec3 neighbor(int edge) {
        b3Vec3 normal = mesh == null ? B3MeshNeighbors.neighbor(field, index, edge)
                : B3MeshNeighbors.neighbor(mesh, index, edge);
        return normal == null ? null : b3MulMV(rotation, normal);
    }

    private int vertex(int k) {
        return k == 0 ? triangle.i1 : k == 1 ? triangle.i2 : triangle.i3;
    }

    private boolean convex(int k) {
        int id = vertex(k);
        if (mesh != null) {
            return mesh.data.vertexFlags != null && mesh.data.vertexFlags[id] == 0;
        }
        return field.vertexFlags != null && (field.vertexFlags[id >> 3] & (1 << (id & 7))) != 0;
    }

    private boolean inCone(int k, b3Vec3 normal) {
        b3Vec3 local = b3MulMV(B3.b3Transpose(rotation), normal);
        return mesh == null ? B3MeshNeighbors.inCone(field, vertex(k), local)
                : B3MeshNeighbors.inCone(mesh, index, vertex(k), local);
    }

    private boolean inRegion(int k, b3Vec3 normal) {
        return b3Dot(normal, b3Sub(v[(k + 1) % 3], v[k])) <= 0
                && b3Dot(normal, b3Sub(v[(k + 2) % 3], v[k])) <= 0;
    }

    private b3Vec3 edge(int i) {
        return b3Normalize(b3Sub(v[(i + 1) % 3], v[i]));
    }

    private Result testNeighbors(int feature, b3Vec3 normal) {
        ownerEdge = -1;
        if (feature < b3_featureEdge1) {
            return Result.ADMIT;
        }
        int k = feature - b3_featureVertex1;
        int edges = k < 0 ? 1 << (feature - b3_featureEdge1) : (1 << k) | (1 << ((k + 2) % 3));
        boolean admit = true;
        boolean convex = false;
        for (int i = 0; i < 3; ++i) {
            if ((edges & (1 << i)) == 0) {
                continue;
            }
            b3Vec3 neighbor = neighbor(i);
            b3Vec3 tangent = neighbor == null ? B3.b3Neg(face) : b3Cross(edge(i), neighbor);
            if (b3Dot(normal, tangent) > TOLERANCE) {
                admit = false;
                if (neighbor != null && ownerEdge < 0) {
                    ownerEdge = i;
                }
            }
            convex |= b3Dot(face, tangent) < -TOLERANCE;
        }
        if (admit) {
            if (k < 0 || inCone(k, normal)) {
                return Result.ADMIT;
            }
            return inRegion(k, normal) ? Result.SKIP : Result.SNAP;
        }
        if (k >= 0 && inRegion(k, normal) && inCone(k, normal)) {
            return Result.ADMIT;
        }
        if (convex) {
            return ownerEdge < 0 ? Result.DROP : Result.SKIP;
        }
        return Result.SNAP;
    }

    private boolean classify(b3LocalManifoldPoint contact, b3Vec3 normal) {
        b3Vec3 point = B3.b3MulSub(contact.point, contact.separation, normal);
        b3FeaturePair pair = contact.pair;
        int edges = pair.owner1 == b3_featureShapeA ? 1 << pair.index1 : 0;
        if (pair.owner2 == b3_featureShapeA) {
            edges |= 1 << pair.index2;
        }
        float slop = B3_LINEAR_SLOP();
        if (edges == 0) {
            for (int i = 0; i < 3; ++i) {
                if (b3Dot(b3Cross(face, edge(i)), b3Sub(point, v[i])) <= slop) {
                    edges |= 1 << i;
                }
            }
        }
        if (edges == 0 || edges == 7) {
            return false;
        }
        if (Integer.bitCount(edges) == 2) {
            vertexMask |= edges == 3 ? 2 : edges == 6 ? 4 : 1;
            return true;
        }
        int first = Integer.numberOfTrailingZeros(edges);
        int next = (first + 1) % 3;
        if (b3DistanceSquared(point, v[first]) <= slop * slop) {
            vertexMask |= 1 << first;
        } else if (b3DistanceSquared(point, v[next]) <= slop * slop) {
            vertexMask |= 1 << next;
        } else {
            edgeMask |= 1 << first;
        }
        return true;
    }

    private Result testHullFace(float depth) {
        near = b3_featureNone;
        b3Vec3 normal = manifold.normal;
        float cosine = b3Dot(normal, face);
        if (cosine > 0 && cosine * cosine >= B3MeshNeighbors.COS_SQUARED) {
            return Result.ADMIT;
        }
        boolean onFace = false;
        for (int i = 0; i < manifold.pointCount; ++i) {
            b3LocalManifoldPoint contact = manifold.points[i];
            if (contact.separation <= depth + B3_LINEAR_SLOP()) {
                onFace |= !classify(contact, normal);
            }
        }
        if (depth < 0) {
            for (int i = 0; i < 3; ++i) {
                if ((vertexMask & (1 << i)) != 0 && inRegion(i, normal) && convex(i) && inCone(i, normal)) {
                    near = b3_featureVertex1 + i;
                    return Result.ADMIT;
                }
            }
        }
        if (onFace) {
            return Result.SNAP;
        }
        int edges = 0;
        if (edgeMask == 0 && Integer.bitCount(vertexMask) == 1) {
            int k = Integer.numberOfTrailingZeros(vertexMask);
            near = b3_featureVertex1 + k;
            edges = vertexMask | (1 << ((k + 2) % 3));
        } else {
            for (int i = 0; i < 3; ++i) {
                int vertices = (1 << i) | (1 << ((i + 1) % 3));
                if ((edgeMask & ~(1 << i)) == 0 && (vertexMask & ~vertices) == 0) {
                    near = b3_featureEdge1 + i;
                    edges = 1 << i;
                    break;
                }
            }
        }
        if (edges == 0) {
            return Result.SNAP;
        }
        for (int i = 0; i < 3; ++i) {
            if ((edges & (1 << i)) != 0) {
                b3Vec3 axis = edge(i);
                if (b3Dot(normal, b3Cross(face, axis)) > TOLERANCE
                        || (near < b3_featureVertex1 && Math.abs(b3Dot(normal, axis)) > TOLERANCE)) {
                    return Result.SNAP;
                }
            }
        }
        return testNeighbors(near, normal) == Result.ADMIT ? Result.ADMIT : Result.SNAP;
    }

    private void boundaryEdge(b3HullData hull, float margin) {
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = new b3ShapeProxy(v, 3, 0);
        input.proxyB = new b3ShapeProxy(hull.points, hull.vertexCount, 0);
        input.useRadii = false;
        b3DistanceOutput output = B3.b3ShapeDistance(input, new b3SimplexCache(), null, 0);
        if (output.distance < 0.1f * B3_LINEAR_SLOP() || output.distance > margin) {
            return;
        }
        float tolerance = 0.01f * B3_LINEAR_SLOP();
        int feature = b3_featureNone;
        boolean boundary = false;
        for (int i = 0; i < 3; ++i) {
            b3Vec3 a = v[i];
            b3Vec3 e = b3Sub(v[(i + 1) % 3], a);
            float t = B3.b3ClampFloat(b3Dot(b3Sub(output.pointA, a), e) / B3.b3LengthSquared(e), 0, 1);
            if (b3DistanceSquared(B3.b3MulAdd(a, t, e), output.pointA) >= tolerance * tolerance) {
                continue;
            }
            boundary |= neighbor(i) == null;
            if (b3DistanceSquared(a, output.pointA) < tolerance * tolerance) {
                feature = b3_featureVertex1 + i;
            } else if (b3DistanceSquared(b3Add(a, e), output.pointA) < tolerance * tolerance) {
                feature = b3_featureVertex1 + (i + 1) % 3;
            } else if (feature == b3_featureNone) {
                feature = b3_featureEdge1 + i;
            }
        }
        if (!boundary || testNeighbors(feature, output.normal) != Result.ADMIT) {
            return;
        }
        b3LocalManifoldPoint point = manifold.points[0];
        point.point = B3.b3Lerp(output.pointA, output.pointB, 0.5f);
        point.separation = output.distance;
        point.pair = B3.b3MakeFeaturePair(b3_featureShapeA, feature, b3_featureShapeA, feature);
        manifold.normal = output.normal;
        manifold.pointCount = 1;
        manifold.feature = feature;
    }
}
