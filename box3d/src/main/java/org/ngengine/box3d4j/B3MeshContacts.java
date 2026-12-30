package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3Sub;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.Map;
import org.ngengine.box3d4j.B3WorldPort.MeshCluster;
import org.ngengine.box3d4j.B3WorldPort.TriangleContactCache;

/**
 * Mesh queries and world contacts share the same narrow phase. All triangle tests run
 * in the convex shape's frame, including normal classification and point reduction.
 */
final class B3MeshContacts {
    private B3MeshContacts() {
    }

    static int collide(b3Manifold[] out, int capacity, b3Mesh mesh, b3HullData hull, b3Sphere sphere,
            b3Transform transform, boolean speculative, boolean ghosts) {
        if (capacity <= 0) {
            return 0;
        }
        int limit = Math.min(capacity, B3.B3_MAX_MANIFOLDS);
        if (out.length < limit) {
            throw new IllegalArgumentException("Insufficient manifold capacity");
        }
        b3AABB local = hull == null ? B3.b3ComputeSphereAABB(sphere, B3.b3Transform_identity) : hull.aabb;
        b3AABB bounds = B3.b3AABB_Transform(transform, local);
        float margin = 4 * B3_LINEAR_SLOP();
        b3Vec3 extension = new b3Vec3(margin, margin, margin);
        bounds.lowerBound = b3Sub(bounds.lowerBound, extension);
        bounds.upperBound = b3Add(bounds.upperBound, extension);
        Map<Integer, TriangleContactCache> triangles = new LinkedHashMap<>();
        B3.b3QueryMesh(mesh, bounds, (b3Vec3 a, b3Vec3 b, b3Vec3 c, int index, Object context) -> {
            triangles.put(index, new TriangleContactCache());
            return true;
        }, null);
        ArrayList<MeshCluster> clusters = collect(mesh, null, hull, sphere, null,
                B3.b3InvertTransform(transform), triangles, speculative, ghosts, false, limit, null);
        b3Matrix3 rotation = B3.b3MakeMatrixFromQuat(transform.q);
        for (int i = 0; i < clusters.size(); i++) {
            MeshCluster cluster = clusters.get(i);
            b3Manifold manifold = new b3Manifold();
            manifold.normal = b3MulMV(rotation, cluster.manifoldNormal);
            manifold.pointCount = cluster.points.size();
            for (int j = 0; j < manifold.pointCount; ++j) {
                b3LocalManifoldPoint source = cluster.points.get(j);
                b3ManifoldPoint point = manifold.points[j];
                point.anchorB = b3MulMV(rotation, source.point);
                point.anchorA = b3Add(point.anchorB, transform.p);
                point.separation = source.separation - B3_LINEAR_SLOP();
                point.featureId = B3.b3MakeFeatureId(source.pair);
                point.triangleIndex = source.triangleIndex;
                point.triangleFeature = source.triangleFeature;
                point.meshFlags = source.meshFlags;
            }
            out[i] = manifold;
        }
        return clusters.size();
    }

    static ArrayList<MeshCluster> collect(b3Mesh mesh, b3HeightFieldData field, b3HullData hull,
            b3Sphere sphere, b3Capsule capsule, b3Transform transform, Map<Integer, TriangleContactCache> caches,
            boolean speculative, boolean ghosts, boolean fast, int capacity,
            B3WorldPort.ContactUpdateResult stats) {
        b3Matrix3 rotation = B3.b3MakeMatrixFromQuat(transform.q);
        float margin = (speculative ? 4 : 1) * B3_LINEAR_SLOP();
        ArrayList<b3LocalManifold> accepted = new ArrayList<>();
        ArrayList<b3Vec3[]> surfaces = new ArrayList<>();
        for (Map.Entry<Integer, TriangleContactCache> entry : caches.entrySet()) {
            int index = entry.getKey();
            TriangleContactCache cache = entry.getValue();
            b3Triangle triangle = mesh != null ? B3.b3GetMeshTriangle(mesh, index)
                    : B3.b3GetHeightFieldTriangle(field, index);
            b3Vec3[] v = triangle.vertices;
            for (int i = 0; i < 3; ++i) {
                v[i] = b3Add(b3MulMV(rotation, v[i]), transform.p);
            }
            if (hull != null && !B3WorldPort.triangleBoundsOverlap(v, hull.aabb, margin)) {
                cache.sat.clear();
                continue;
            }
            b3LocalManifold manifold = new b3LocalManifold(hull != null ? 64 : 2);
            if (hull != null) {
                if (fast && cache.sat.type == B3.b3_edgePairAxis) {
                    cache.sat.clear();
                }
                B3.b3CollideTriangleAndHull(manifold, manifold.points.length, v[0], v[1], v[2],
                        hull, cache.sat, speculative);
                if (stats != null) {
                    stats.countAxisTest(cache.sat);
                }
            } else if (capsule != null) {
                B3.b3CollideTriangleAndCapsule(manifold, 2, v, capsule, cache.simplex);
            } else {
                B3.b3CollideTriangleAndSphere(manifold, 2, v, sphere);
            }
            if (manifold.pointCount == 0) {
                continue;
            }
            manifold.triangleIndex = index;
            manifold.triangleNormal = B3MeshNeighbors.normal(v);
            int feature = manifold.feature;
            int flags = feature == B3.b3_featureHullFace ? B3.b3_meshContactHullFace : 0;
            if (ghosts && feature != B3.b3_featureTriangleFace) {
                B3MeshGhostFilter filter = new B3MeshGhostFilter(mesh, field, triangle, rotation, manifold);
                flags |= filter.apply(hull, sphere, capsule, cache.sat, speculative);
                feature = filter.pointFeature();
            }
            if (manifold.pointCount == 0) {
                continue;
            }
            for (int i = 0; i < manifold.pointCount; ++i) {
                b3LocalManifoldPoint point = manifold.points[i];
                point.triangleFeature = feature;
                point.meshFlags = flags;
                point.triangleIndex = index;
            }
            accepted.add(manifold);
            surfaces.add(v);
        }
        if (hull != null && ghosts) {
            removeBelowSupport(hull, accepted, surfaces);
        }
        ArrayList<MeshCluster> clusters = new ArrayList<>();
        for (b3LocalManifold manifold : accepted) {
            if (manifold.pointCount == 0) {
                continue;
            }
            MeshCluster cluster = null;
            for (MeshCluster other : clusters) {
                if (b3Dot(other.manifoldNormal, manifold.normal) > 0.996f
                        && b3Dot(other.triangleNormal, manifold.triangleNormal) > 0.996f) {
                    cluster = other;
                    break;
                }
            }
            if (cluster == null) {
                cluster = new MeshCluster(manifold.normal, manifold.triangleNormal);
                clusters.add(cluster);
            }
            for (int i = 0; i < manifold.pointCount; ++i) {
                cluster.points.add(manifold.points[i]);
            }
        }
        if (clusters.size() > capacity) {
            limitClusters(clusters, capacity, transform.q);
        }
        for (MeshCluster cluster : clusters) {
            cluster.points = B3WorldPort.reduceMeshPoints(cluster.points, cluster.triangleNormal);
        }
        return clusters;
    }

    static float deepest(b3LocalManifold manifold) {
        float depth = manifold.points[0].separation;
        for (int i = 1; i < manifold.pointCount; i++) {
            depth = Math.min(depth, manifold.points[i].separation);
        }
        return depth;
    }

    private static void removeBelowSupport(b3HullData hull, ArrayList<b3LocalManifold> contacts,
            ArrayList<b3Vec3[]> surfaces) {
        for (b3LocalManifold support : contacts) {
            b3Vec3 normal = support.triangleNormal;
            float cosine = b3Dot(support.normal, normal);
            if (support.feature != B3.b3_featureHullFace || cosine <= 0
                    || cosine * cosine < B3MeshNeighbors.COS_SQUARED) {
                continue;
            }
            float bottom = Float.MAX_VALUE;
            for (int i = 0; i < hull.vertexCount; ++i) {
                bottom = Math.min(bottom, b3Dot(normal, hull.points[i]));
            }
            bottom = Math.min(bottom, bottom - deepest(support) + 0.25f * B3_LINEAR_SLOP());
            for (int i = 0; i < contacts.size(); ++i) {
                b3LocalManifold contact = contacts.get(i);
                b3Vec3[] v = surfaces.get(i);
                float height = Math.max(b3Dot(normal, v[0]), Math.max(b3Dot(normal, v[1]), b3Dot(normal, v[2])));
                float angle = b3Dot(contact.normal, normal);
                if (height < bottom && (angle <= 0 || angle * angle < B3MeshNeighbors.COS_SQUARED)) {
                    contact.pointCount = 0;
                }
            }
            return;
        }
    }

    private static void limitClusters(ArrayList<MeshCluster> clusters, int capacity, b3Quat rotation) {
        int count = clusters.size();
        float[] depth = new float[count];
        int[] octants = new int[8];
        Arrays.fill(octants, -1);
        for (int i = 0; i < count; ++i) {
            MeshCluster cluster = clusters.get(i);
            depth[i] = Float.MAX_VALUE;
            for (b3LocalManifoldPoint point : cluster.points) {
                depth[i] = Math.min(depth[i], point.separation);
            }
            if (capacity >= 8) {
                b3Vec3 n = B3.b3InvRotateVector(rotation, cluster.manifoldNormal);
                int octant = (n.x > 0 ? 1 : 0) | (n.y > 0 ? 2 : 0) | (n.z > 0 ? 4 : 0);
                if (octants[octant] < 0 || depth[i] < depth[octants[octant]]) {
                    octants[octant] = i;
                }
            }
        }
        boolean[] keep = new boolean[count];
        int kept = 0;
        for (int index : octants) {
            if (index >= 0) {
                keep[index] = true;
                ++kept;
            }
        }
        while (kept < capacity) {
            int best = -1;
            for (int i = 0; i < count; ++i) {
                if (!keep[i] && (best < 0 || depth[i] < depth[best])) {
                    best = i;
                }
            }
            keep[best] = true;
            ++kept;
        }
        int target = 0;
        for (int i = 0; i < count; ++i) {
            if (keep[i]) {
                clusters.set(target++, clusters.get(i));
            }
        }
        clusters.subList(target, count).clear();
    }
}
