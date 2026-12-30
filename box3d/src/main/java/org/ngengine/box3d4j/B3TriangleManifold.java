package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.B3_PARALLEL_EDGE_TOL;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3ClosestPointOnTriangle;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DistanceSquared;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3FindHullSupportVertex;
import static org.ngengine.box3d4j.B3.b3FlipPair;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3Lerp;
import static org.ngengine.box3d4j.B3.b3LineDistance;
import static org.ngengine.box3d4j.B3.b3MakeFeaturePair;
import static org.ngengine.box3d4j.B3.b3MakePlaneFromNormalAndPoint;
import static org.ngengine.box3d4j.B3.b3MakePlaneFromPoints;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MinInt;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3MulSub;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3PlaneSeparation;
import static org.ngengine.box3d4j.B3.b3ShapeDistance;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Transform_identity;
import static org.ngengine.box3d4j.B3.b3_backsideAxis;
import static org.ngengine.box3d4j.B3.b3_edgePairAxis;
import static org.ngengine.box3d4j.B3.b3_faceAxisA;
import static org.ngengine.box3d4j.B3.b3_faceAxisB;
import static org.ngengine.box3d4j.B3.b3_featureEdge1;
import static org.ngengine.box3d4j.B3.b3_featureEdge2;
import static org.ngengine.box3d4j.B3.b3_featureEdge3;
import static org.ngengine.box3d4j.B3.b3_featureHullFace;
import static org.ngengine.box3d4j.B3.b3_featureNone;
import static org.ngengine.box3d4j.B3.b3_featureShapeA;
import static org.ngengine.box3d4j.B3.b3_featureShapeB;
import static org.ngengine.box3d4j.B3.b3_featureTriangleFace;
import static org.ngengine.box3d4j.B3.b3_featureVertex1;
import static org.ngengine.box3d4j.B3.b3_featureVertex2;
import static org.ngengine.box3d4j.B3.b3_featureVertex3;
import static org.ngengine.box3d4j.B3.b3_invalidAxis;
import static org.ngengine.box3d4j.B3.b3_manualEdgePairAxis;
import static org.ngengine.box3d4j.B3.b3_manualFaceAxisA;
import static org.ngengine.box3d4j.B3.b3_manualFaceAxisB;

/**
 * Sphere, capsule and hull versus triangle manifolds from triangle_manifold.c.
 */
final class B3TriangleManifold {
    private static final int[] TRIANGLE_FEATURES = {
            b3_featureNone, b3_featureVertex1, b3_featureVertex2, b3_featureEdge1,
            b3_featureVertex3, b3_featureEdge3, b3_featureEdge2, b3_featureTriangleFace
    };
    private static final int[] EDGE_FEATURES = { b3_featureEdge1, b3_featureEdge2, b3_featureEdge3 };

    private B3TriangleManifold() {
    }

    private static final class ClipVertex {
        b3Vec3 position = new b3Vec3();
        float separation;
        b3FeaturePair pair = new b3FeaturePair();

        ClipVertex() {
        }

        ClipVertex(ClipVertex other) {
            position = other.position.copy();
            separation = other.separation;
            pair = new b3FeaturePair(other.pair);
        }
    }

    private static final class FaceQuery {
        float separation;
        int faceIndex;
        int vertexIndex;
    }

    private static final class EdgeQuery {
        b3Vec3 normal = new b3Vec3();
        float separation;
        int indexA;
        int indexB;
    }

    private static int getTriangleFeature(b3SimplexCache cache) {
        int mask = 0;
        for (int i = 0; i < cache.count; ++i) {
            mask |= 1 << cache.indexA[i];
        }
        return TRIANGLE_FEATURES[mask];
    }

    static void collideSphereAndTriangle(b3LocalManifold manifold, int capacity,
            b3Sphere sphere, b3Vec3[] triangle) {
        manifold.pointCount = 0;
        if (capacity == 0) {
            return;
        }
        requireTriangle(triangle);
        b3Vec3 v1 = triangle[0];
        b3Vec3 v2 = triangle[1];
        b3Vec3 v3 = triangle[2];
        b3Plane plane = b3MakePlaneFromPoints(v1, v2, v3);
        if (b3PlaneSeparation(plane, sphere.center) < 0.0f) {
            return;
        }
        b3TrianglePoint closest = b3ClosestPointOnTriangle(v1, v2, v3, sphere.center);
        float squaredDistance = b3DistanceSquared(closest.point, sphere.center);
        float maxDistance = sphere.radius + 4.0f * B3_LINEAR_SLOP();
        if (squaredDistance > maxDistance * maxDistance) {
            return;
        }
        float distance = (float) Math.sqrt(squaredDistance);
        b3Vec3 normal = distance * distance > 1000.0f * Float.MIN_NORMAL
                ? b3MulSV(1.0f / distance, b3Sub(sphere.center, closest.point))
                : b3Normalize(b3Cross(b3Sub(v2, v1), b3Sub(v3, v1)));
        b3Vec3 contactPoint = b3MulSV(0.5f,
                b3Add(b3Sub(sphere.center, b3MulSV(sphere.radius, normal)), closest.point));
        manifold.normal = normal;
        manifold.pointCount = 1;
        manifold.feature = closest.feature;
        manifold.squaredDistance = squaredDistance;
        manifold.points[0].point = contactPoint;
        manifold.points[0].separation = distance - sphere.radius;
        manifold.points[0].pair = new b3FeaturePair();
    }

    private static boolean clipSegmentToTriangle(ClipVertex[] segment, b3Vec3[] points, b3Plane plane,
            boolean current) {
        b3Vec3 vertex1 = points[2];
        for (int i = 0; i < 3; ++i) {
            b3Vec3 vertex2 = points[i];
            b3Vec3 tangent = b3Normalize(b3Sub(vertex2, vertex1));
            b3Plane clipPlane = b3MakePlaneFromNormalAndPoint(b3Cross(tangent, plane.normal), vertex1);
            int count = 0;
            ClipVertex p1 = new ClipVertex(segment[0]);
            ClipVertex p2 = new ClipVertex(segment[1]);
            float distance1 = b3PlaneSeparation(clipPlane, p1.position);
            float distance2 = b3PlaneSeparation(clipPlane, p2.position);
            if (distance1 <= 0.0f) {
                segment[count++] = p1;
            }
            if (distance2 <= 0.0f) {
                segment[count++] = p2;
            }
            if (current ? (distance1 > 0.0f) != (distance2 > 0.0f) : distance1 * distance2 < 0.0f) {
                float t = distance1 / (distance1 - distance2);
                ClipVertex intersection = new ClipVertex();
                intersection.position = b3Lerp(p1.position, p2.position, t);
                intersection.pair = new b3FeaturePair(distance1 > 0.0f ? p1.pair : p2.pair);
                segment[count++] = intersection;
            }
            if (count != 2) {
                return false;
            }
            vertex1 = vertex2;
        }
        return true;
    }

    private static FaceQuery queryTriangleFaceCapsule(b3Plane plane, b3Capsule capsule) {
        float separation1 = b3PlaneSeparation(plane, capsule.center1);
        float separation2 = b3PlaneSeparation(plane, capsule.center2);
        FaceQuery query = new FaceQuery();
        if (separation1 < separation2) {
            query.separation = separation1;
            query.vertexIndex = 0;
        } else {
            query.separation = separation2;
            query.vertexIndex = 1;
        }
        return query;
    }

    private static EdgeQuery queryEdges(b3Vec3[] vertices, b3Plane plane, b3Capsule capsule) {
        b3Vec3 p1 = capsule.center1;
        b3Vec3 p2 = capsule.center2;
        b3Vec3 capsuleEdge = b3Sub(p2, p1);
        EdgeQuery query = new EdgeQuery();
        query.separation = -Float.MAX_VALUE;
        query.indexA = B3_NULL_INDEX;
        query.indexB = B3_NULL_INDEX;
        float squaredTolerance = B3_PARALLEL_EDGE_TOL * B3_PARALLEL_EDGE_TOL;
        int edgeIndex = 2;
        b3Vec3 v1 = vertices[2];
        for (int index = 0; index < 3; ++index) {
            b3Vec3 v2 = vertices[index];
            b3Vec3 triangleEdge = b3Sub(v2, v1);
            b3Vec3 sideNormal = b3Normalize(b3Cross(triangleEdge, plane.normal));
            float a = b3Dot(capsuleEdge, plane.normal);
            float b = b3Dot(capsuleEdge, sideNormal);
            if (a * a + b * b < squaredTolerance * b3LengthSquared(capsuleEdge)) {
                v1 = v2;
                edgeIndex = index;
                continue;
            }
            b3Vec3 axis;
            if (a * b <= 0.0f) {
                float t = b / (b - a);
                axis = b3Lerp(sideNormal, plane.normal, t);
            } else {
                float t = b / (a + b);
                axis = b3Lerp(sideNormal, b3Neg(plane.normal), t);
            }
            axis = b3Normalize(axis);
            float separation = b3Dot(axis, b3Sub(p1, v1));
            if (separation > query.separation) {
                query.normal = axis;
                query.separation = separation;
                query.indexA = edgeIndex;
                query.indexB = 0;
            }
            v1 = v2;
            edgeIndex = index;
        }
        return query;
    }

    private static float edgeEdgeSeparation(b3Vec3 p1, b3Vec3 e1, b3Vec3 c1,
            b3Vec3 p2, b3Vec3 e2, b3Vec3 c2) {
        b3Vec3 u = b3Cross(e1, e2);
        float length = b3Length(u);
        if (length < 0.005f * (float) Math.sqrt(b3LengthSquared(e1) * b3LengthSquared(e2))
                || length * length < 1000.0f * Float.MIN_NORMAL) {
            return -Float.MAX_VALUE;
        }
        b3Vec3 n = b3MulSV(1.0f / length, u);
        float sign1 = b3Dot(n, b3Sub(p1, c1));
        float sign2 = b3Dot(n, b3Sub(p2, c2));
        if (b3AbsFloat(sign1) > b3AbsFloat(sign2)) {
            if (sign1 < 0.0f) {
                n = b3Neg(n);
            }
        } else if (sign2 > 0.0f) {
            n = b3Neg(n);
        }
        return b3Dot(n, b3Sub(p2, p1));
    }

    static void buildFaceContact(b3LocalManifold manifold, b3Vec3[] triangle,
            b3Plane plane, b3Capsule capsule, boolean current) {
        ClipVertex[] segment = { new ClipVertex(), new ClipVertex() };
        segment[0].position = capsule.center1.copy();
        segment[0].pair = b3MakeFeaturePair(b3_featureShapeA, 0, b3_featureShapeA, 0);
        segment[1].position = capsule.center2.copy();
        segment[1].pair = b3MakeFeaturePair(b3_featureShapeA, 1, b3_featureShapeA, 1);
        if (!clipSegmentToTriangle(segment, triangle, plane, current)) {
            return;
        }
        float distance1 = b3PlaneSeparation(plane, segment[0].position);
        float distance2 = b3PlaneSeparation(plane, segment[1].position);
        if (distance1 > 4.0f * B3_LINEAR_SLOP() + capsule.radius
                && distance2 > 4.0f * B3_LINEAR_SLOP() + capsule.radius) {
            return;
        }
        manifold.normal = plane.normal.copy();
        manifold.feature = b3_featureTriangleFace;
        manifold.pointCount = 2;
        manifold.points[0].point = b3MulSub(segment[0].position,
                0.5f * (distance1 + capsule.radius), plane.normal);
        manifold.points[0].separation = distance1 - capsule.radius;
        manifold.points[0].pair = new b3FeaturePair(segment[0].pair);
        manifold.points[1].point = b3MulSub(segment[1].position,
                0.5f * (distance2 + capsule.radius), plane.normal);
        manifold.points[1].separation = distance2 - capsule.radius;
        manifold.points[1].pair = new b3FeaturePair(segment[1].pair);
    }

    private static void buildEdgeContact(b3LocalManifold manifold, b3Vec3[] triangle,
            b3Plane plane, b3Capsule capsule, EdgeQuery query, boolean current) {
        b3Vec3 capsuleEdge = b3Sub(capsule.center2, capsule.center1);
        b3Vec3 v1 = triangle[query.indexA];
        b3Vec3 triangleEdge = b3Sub(triangle[(query.indexA + 1) % 3], v1);
        b3Vec3 sideNormal = b3Normalize(b3Cross(triangleEdge, plane.normal));
        float a = b3Dot(capsuleEdge, plane.normal);
        float b = b3Dot(capsuleEdge, sideNormal);
        float squaredTolerance = B3_PARALLEL_EDGE_TOL * B3_PARALLEL_EDGE_TOL;
        if (a * a + b * b < squaredTolerance * b3LengthSquared(capsuleEdge)) {
            return;
        }
        b3Vec3 normal = query.normal;
        b3SegmentDistanceResult result = b3LineDistance(v1, triangleEdge, capsule.center1, capsuleEdge);
        if (result.fraction1 < 0.0f || 1.0f < result.fraction1
                || result.fraction2 < 0.0f || 1.0f < result.fraction2) {
            return;
        }
        float separation = b3Dot(normal, b3Sub(capsule.center1, v1));
        manifold.normal = normal;
        manifold.pointCount = 1;
        manifold.feature = EDGE_FEATURES[query.indexA];
        manifold.points[0].point = current
                ? b3Lerp(result.point1, b3MulSub(result.point2, capsule.radius, normal), 0.5f)
                : b3Lerp(b3MulSub(result.point1, capsule.radius, normal), result.point2, 0.5f);
        manifold.points[0].separation = separation - capsule.radius;
        manifold.points[0].pair = b3MakeFeaturePair(b3_featureShapeA, query.indexA, b3_featureShapeB,
                query.indexB);
    }

    static void collideCapsuleAndTriangle(b3LocalManifold manifold, int capacity,
            b3Capsule capsule, b3Vec3[] triangle, b3SimplexCache cache) {
        collideCapsuleAndTriangleImpl(manifold, capacity, capsule, triangle, cache, false);
    }

    static void collideTriangleAndCapsule(b3LocalManifold manifold, int capacity,
            b3Vec3[] triangle, b3Capsule capsule, b3SimplexCache cache) {
        collideCapsuleAndTriangleImpl(manifold, capacity, capsule, triangle, cache, true);
    }

    private static void collideCapsuleAndTriangleImpl(b3LocalManifold manifold, int capacity,
            b3Capsule capsule, b3Vec3[] triangle, b3SimplexCache cache,
            boolean current) {
        manifold.pointCount = 0;
        if (capacity < 2) {
            return;
        }
        requireTriangle(triangle);
        b3Plane plane = b3MakePlaneFromPoints(triangle[0], triangle[1], triangle[2]);
        if (b3PlaneSeparation(plane, b3Lerp(capsule.center1, capsule.center2, 0.5f)) < 0.0f) {
            return;
        }
        b3DistanceInput input = new b3DistanceInput();
        input.proxyA = new b3ShapeProxy(triangle, 3, 0.0f);
        input.proxyB = new b3ShapeProxy(new b3Vec3[] { capsule.center1, capsule.center2 }, 2, 0.0f);
        input.transform = b3Transform_identity.copy();
        input.useRadii = false;
        b3DistanceOutput output = b3ShapeDistance(input, cache, null, 0);
        float radius = capsule.radius;
        if (output.distance > radius + 4.0f * B3_LINEAR_SLOP()) {
            return;
        }
        if (output.distance > 100.0f * Math.ulp(1.0f)) {
            b3Vec3 delta = b3Normalize(b3Sub(output.pointB, output.pointA));
            if (b3AbsFloat(b3Dot(plane.normal, delta)) > 0.2f) {
                ClipVertex[] segment = { new ClipVertex(), new ClipVertex() };
                segment[0].position = capsule.center1.copy();
                segment[0].pair = b3MakeFeaturePair(b3_featureShapeA, 0, b3_featureShapeA, 0);
                segment[1].position = capsule.center2.copy();
                segment[1].pair = b3MakeFeaturePair(b3_featureShapeA, 1, b3_featureShapeA, 1);
                if (clipSegmentToTriangle(segment, triangle, plane, current)) {
                    float distance1 = b3PlaneSeparation(plane, segment[0].position);
                    float distance2 = b3PlaneSeparation(plane, segment[1].position);
                    manifold.normal = plane.normal.copy();
                    manifold.feature = b3_featureTriangleFace;
                    manifold.pointCount = 2;
                    manifold.points[0].point = b3MulSub(segment[0].position,
                            0.5f * (radius + distance1), plane.normal);
                    manifold.points[0].separation = distance1 - radius;
                    manifold.points[0].pair = new b3FeaturePair(segment[0].pair);
                    manifold.points[1].point = b3MulSub(segment[1].position,
                            0.5f * (radius + distance2), plane.normal);
                    manifold.points[1].separation = distance2 - radius;
                    manifold.points[1].pair = new b3FeaturePair(segment[1].pair);
                    return;
                }
            }
            manifold.normal = delta;
            manifold.pointCount = 1;
            manifold.feature = getTriangleFeature(cache);
            manifold.points[0].point = current
                    ? b3Lerp(output.pointA, b3MulSub(output.pointB, radius, delta), 0.5f)
                    : b3MulSV(0.5f, b3Add(b3Sub(output.pointA, b3MulSV(radius, delta)), output.pointB));
            manifold.points[0].separation = output.distance - radius;
            manifold.points[0].pair = new b3FeaturePair();
            return;
        }
        FaceQuery faceQuery = queryTriangleFaceCapsule(plane, capsule);
        if (faceQuery.separation > radius) {
            return;
        }
        EdgeQuery edgeQuery = queryEdges(triangle, plane, capsule);
        if (edgeQuery.separation > radius) {
            return;
        }
        float faceSeparation = faceQuery.separation - radius;
        buildFaceContact(manifold, triangle, plane, capsule, current);
        if (manifold.pointCount == 2) {
            faceSeparation = b3MinFloat(manifold.points[0].separation, manifold.points[1].separation);
        }
        if (current && edgeQuery.indexA == B3_NULL_INDEX) {
            return;
        }
        float edgeSeparation = edgeQuery.separation - radius;
        float threshold = current ? faceSeparation + B3_LINEAR_SLOP()
                : 0.50f * faceSeparation + B3_LINEAR_SLOP();
        if (manifold.pointCount == 0 || edgeSeparation > threshold) {
            buildEdgeContact(manifold, triangle, plane, capsule, edgeQuery, current);
        }
    }

    private static final class TriangleData {
        b3Vec3 v1;
        b3Vec3 v2;
        b3Vec3 v3;
        b3Vec3 e1;
        b3Vec3 e2;
        b3Vec3 e3;
        b3Plane plane;
        float restOffset;

        b3Vec3[] points() {
            return new b3Vec3[] { v1, v2, v3 };
        }

        b3Vec3[] edges() {
            return new b3Vec3[] { e1, e2, e3 };
        }
    }

    private static int triangleSupport(b3Vec3[] points, b3Vec3 direction) {
        int index = 0;
        float distance = b3Dot(points[0], direction);
        float d = b3Dot(points[1], direction);
        if (d > distance) {
            distance = d;
            index = 1;
        }
        d = b3Dot(points[2], direction);
        return d > distance ? 2 : index;
    }

    private static FaceQuery queryTriangleFace(TriangleData triangle, b3HullData hull) {
        FaceQuery query = new FaceQuery();
        query.faceIndex = 0;
        query.vertexIndex = b3FindHullSupportVertex(hull, b3Neg(triangle.plane.normal));
        query.separation = b3PlaneSeparation(triangle.plane, hull.points[query.vertexIndex]);
        return query;
    }

    private static FaceQuery queryHullFace(TriangleData triangle, b3HullData hull, boolean current) {
        b3Vec3[] points = triangle.points();
        FaceQuery query = new FaceQuery();
        query.faceIndex = -1;
        query.vertexIndex = -1;
        query.separation = current ? Float.NEGATIVE_INFINITY : -Float.MAX_VALUE;
        for (int faceIndex = 0; faceIndex < hull.faceCount; ++faceIndex) {
            b3Plane plane = hull.planes[faceIndex];
            int vertexIndex = triangleSupport(points, b3Neg(plane.normal));
            float separation = b3PlaneSeparation(plane, points[vertexIndex]);
            if (separation > query.separation) {
                query.faceIndex = faceIndex;
                query.vertexIndex = vertexIndex;
                query.separation = separation;
            }
        }
        return query;
    }

    private static EdgeQuery queryTriangleAndHullEdges(TriangleData triangle, b3HullData hull,
            boolean current) {
        EdgeQuery result = new EdgeQuery();
        result.separation = current ? Float.NEGATIVE_INFINITY : -Float.MAX_VALUE;
        result.indexA = B3_NULL_INDEX;
        result.indexB = B3_NULL_INDEX;
        b3Vec3[] trianglePoints = triangle.points();
        b3Vec3[] triangleEdges = triangle.edges();
        b3Vec3 triNormal = triangle.plane.normal;
        float squaredTolerance = B3_PARALLEL_EDGE_TOL * B3_PARALLEL_EDGE_TOL;
        for (int i = 0; i < hull.edgeCount; i += 2) {
            b3HullHalfEdge edge = hull.edges[i];
            b3HullHalfEdge twin = hull.edges[i + 1];
            b3Vec3 hullPoint = hull.points[edge.origin];
            b3Vec3 hullEdge = b3Sub(hull.points[twin.origin], hullPoint);
            b3Vec3 hullNormal1 = hull.planes[edge.face].normal;
            b3Vec3 hullNormal2 = hull.planes[twin.face].normal;
            for (int j = 0; j < 3; ++j) {
                b3Vec3 triEdge = triangleEdges[j];
                float cab = b3Dot(hullNormal1, triEdge);
                float dab = b3Dot(hullNormal2, triEdge);
                float bcd = b3Dot(triNormal, hullEdge);
                if (cab * dab >= 0.0f || cab * bcd <= 0.0f) {
                    continue;
                }
                if (b3MaxFloat(cab * cab, dab * dab) < squaredTolerance * b3LengthSquared(triEdge)) {
                    continue;
                }
                float t = cab / (cab - dab);
                b3Vec3 axis = b3Normalize(b3Lerp(hullNormal1, hullNormal2, t));
                float separation = b3Dot(axis, b3Sub(trianglePoints[j], hullPoint));
                if (separation > result.separation) {
                    result.normal = b3Neg(axis);
                    result.separation = separation;
                    result.indexA = j;
                    result.indexB = i;
                }
            }
        }
        return result;
    }

    private static int clipPolygon(ClipVertex[] out, ClipVertex[] polygon, int count,
            b3Plane clipPlane, int edge, b3Plane refPlane) {
        ClipVertex vertex1 = new ClipVertex(polygon[count - 1]);
        float distance1 = b3PlaneSeparation(clipPlane, vertex1.position);
        int outCount = 0;
        for (int index = 0; index < count; ++index) {
            ClipVertex vertex2 = new ClipVertex(polygon[index]);
            float distance2 = b3PlaneSeparation(clipPlane, vertex2.position);
            if (distance1 <= 0.0f && distance2 <= 0.0f) {
                out[outCount++] = vertex2;
            } else if (distance1 <= 0.0f && distance2 > 0.0f) {
                float fraction = distance1 / (distance1 - distance2);
                ClipVertex vertex = new ClipVertex();
                vertex.position = b3MulAdd(vertex1.position, fraction,
                        b3Sub(vertex2.position, vertex1.position));
                vertex.separation = b3PlaneSeparation(refPlane, vertex.position);
                vertex.pair = new b3FeaturePair(vertex2.pair);
                vertex.pair.owner2 = b3_featureShapeA;
                vertex.pair.index2 = edge;
                out[outCount++] = vertex;
            } else if (distance2 <= 0.0f && distance1 > 0.0f) {
                float fraction = distance1 / (distance1 - distance2);
                ClipVertex vertex = new ClipVertex();
                vertex.position = b3MulAdd(vertex1.position, fraction,
                        b3Sub(vertex2.position, vertex1.position));
                vertex.separation = b3PlaneSeparation(refPlane, vertex.position);
                vertex.pair = new b3FeaturePair(vertex1.pair);
                vertex.pair.owner1 = b3_featureShapeA;
                vertex.pair.index1 = edge;
                out[outCount++] = vertex;
                out[outCount++] = vertex2;
            }
            vertex1 = vertex2;
            distance1 = distance2;
        }
        return outCount;
    }

    private static int findIncidentFace(b3HullData hull, b3Vec3 refNormal, int vertexIndex) {
        int minEdgeIndex = -1;
        float minProjection = Float.MAX_VALUE;
        int start = hull.vertices[vertexIndex].edge;
        int edgeIndex = start;
        b3Vec3 edgeOrigin = hull.points[hull.edges[edgeIndex].origin];
        do {
            b3HullHalfEdge edge = hull.edges[edgeIndex];
            b3HullHalfEdge twin = hull.edges[edge.twin];
            b3Vec3 axis = b3Normalize(b3Sub(hull.points[twin.origin], edgeOrigin));
            float projection = b3AbsFloat(b3Dot(axis, refNormal));
            if (projection < minProjection) {
                minEdgeIndex = edgeIndex;
                minProjection = projection;
            }
            edgeIndex = twin.next;
        } while (edgeIndex != start);
        b3HullHalfEdge edge = hull.edges[minEdgeIndex];
        int face1 = edge.face;
        int face2 = hull.edges[edge.twin].face;
        return b3Dot(hull.planes[face1].normal, refNormal) < b3Dot(hull.planes[face2].normal, refNormal)
                ? face1
                : face2;
    }

    private static float collideHullFace(b3LocalManifold manifold, int capacity, TriangleData triangle,
            b3HullData hull, FaceQuery query, b3SATCache cache,
            boolean enableSpeculative) {
        manifold.pointCount = 0;
        int refFace = query.faceIndex;
        b3Plane refPlane = hull.planes[refFace];
        ClipVertex[] buffer1 = new ClipVertex[64];
        ClipVertex[] buffer2 = new ClipVertex[64];
        buffer1[0] = new ClipVertex();
        buffer1[0].position = triangle.v1.copy();
        buffer1[0].separation = b3PlaneSeparation(refPlane, triangle.v1);
        buffer1[0].pair = b3MakeFeaturePair(b3_featureShapeB, 2, b3_featureShapeB, 0);
        buffer1[1] = new ClipVertex();
        buffer1[1].position = triangle.v2.copy();
        buffer1[1].separation = b3PlaneSeparation(refPlane, triangle.v2);
        buffer1[1].pair = b3MakeFeaturePair(b3_featureShapeB, 0, b3_featureShapeB, 1);
        buffer1[2] = new ClipVertex();
        buffer1[2].position = triangle.v3.copy();
        buffer1[2].separation = b3PlaneSeparation(refPlane, triangle.v3);
        buffer1[2].pair = b3MakeFeaturePair(b3_featureShapeB, 1, b3_featureShapeB, 2);
        int pointCount = 3;
        ClipVertex[] input = buffer1;
        ClipVertex[] output = buffer2;
        int start = hull.faces[refFace].edge;
        int edgeIndex = start;
        do {
            b3HullHalfEdge edge = hull.edges[edgeIndex];
            int nextEdgeIndex = edge.next;
            b3HullHalfEdge next = hull.edges[nextEdgeIndex];
            b3Vec3 vertex1 = hull.points[edge.origin];
            b3Vec3 vertex2 = hull.points[next.origin];
            b3Vec3 tangent = b3Normalize(b3Sub(vertex2, vertex1));
            b3Plane clipPlane = b3MakePlaneFromNormalAndPoint(b3Cross(tangent, refPlane.normal), vertex1);
            pointCount = clipPolygon(output, input, pointCount, clipPlane, edgeIndex, refPlane);
            if (pointCount < 3) {
                cache.clear();
                return query.separation;
            }
            ClipVertex[] swap = input;
            input = output;
            output = swap;
            edgeIndex = nextEdgeIndex;
        } while (edgeIndex != start);

        pointCount = b3MinInt(pointCount, capacity);
        float minSeparation = Float.MAX_VALUE;
        int finalPointCount = 0;
        for (int i = 0; i < pointCount; ++i) {
            ClipVertex clipPoint = input[i];
            minSeparation = b3MinFloat(minSeparation, clipPoint.separation);
            if (!enableSpeculative && clipPoint.separation > triangle.restOffset) {
                continue;
            }
            manifold.points[finalPointCount].point = b3MulSub(clipPoint.position, clipPoint.separation,
                    refPlane.normal);
            manifold.points[finalPointCount].separation = clipPoint.separation;
            manifold.points[finalPointCount].pair = b3FlipPair(clipPoint.pair);
            finalPointCount += 1;
        }
        float speculativeDistance = enableSpeculative ? 4.0f * B3_LINEAR_SLOP() : triangle.restOffset;
        if (minSeparation > speculativeDistance) {
            manifold.pointCount = 0;
            cache.clear();
            return minSeparation;
        }
        manifold.pointCount = finalPointCount;
        manifold.normal = b3Neg(refPlane.normal);
        manifold.feature = b3_featureHullFace;
        cache.separation = minSeparation;
        cache.type = b3_faceAxisB;
        cache.indexA = query.vertexIndex;
        cache.indexB = query.faceIndex;
        return minSeparation;
    }

    private static float collideTriangleFace(b3LocalManifold manifold, int capacity, TriangleData triangle,
            b3HullData hull, FaceQuery query, b3SATCache cache,
            boolean enableSpeculative) {
        b3Plane refPlane = triangle.plane;
        int incidentFace = findIncidentFace(hull, refPlane.normal, query.vertexIndex);
        ClipVertex[] buffer1 = new ClipVertex[128];
        ClipVertex[] buffer2 = new ClipVertex[128];
        int pointCount = 0;
        int start = hull.faces[incidentFace].edge;
        int edgeIndex = start;
        do {
            b3HullHalfEdge edge = hull.edges[edgeIndex];
            int nextEdgeIndex = edge.next;
            b3HullHalfEdge next = hull.edges[nextEdgeIndex];
            ClipVertex vertex = new ClipVertex();
            vertex.position = hull.points[next.origin].copy();
            vertex.separation = b3PlaneSeparation(refPlane, vertex.position);
            vertex.pair = b3MakeFeaturePair(b3_featureShapeB, edgeIndex, b3_featureShapeB, nextEdgeIndex);
            buffer1[pointCount++] = vertex;
            edgeIndex = nextEdgeIndex;
        } while (edgeIndex != start && pointCount < 128);

        ClipVertex[] input = buffer1;
        ClipVertex[] output = buffer2;
        b3Vec3[] trianglePoints = triangle.points();
        b3Vec3[] triangleEdges = triangle.edges();
        for (int i = 0; i < 3 && pointCount > 0; ++i) {
            b3Vec3 sideNormal = b3Normalize(b3Cross(triangleEdges[i], refPlane.normal));
            b3Plane clipPlane = b3MakePlaneFromNormalAndPoint(sideNormal, trianglePoints[i]);
            pointCount = clipPolygon(output, input, pointCount, clipPlane, i, refPlane);
            ClipVertex[] swap = input;
            input = output;
            output = swap;
        }
        if (pointCount == 0) {
            cache.clear();
            return Float.MAX_VALUE;
        }
        pointCount = b3MinInt(pointCount, capacity);
        float minSeparation = Float.MAX_VALUE;
        int finalPointCount = 0;
        for (int i = 0; i < pointCount; ++i) {
            ClipVertex clipPoint = input[i];
            minSeparation = b3MinFloat(minSeparation, clipPoint.separation);
            if (!enableSpeculative && clipPoint.separation > triangle.restOffset) {
                continue;
            }
            manifold.points[finalPointCount].point = clipPoint.position.copy();
            manifold.points[finalPointCount].separation = clipPoint.separation;
            manifold.points[finalPointCount].pair = new b3FeaturePair(clipPoint.pair);
            finalPointCount += 1;
        }
        float speculativeDistance = enableSpeculative ? 4.0f * B3_LINEAR_SLOP() : triangle.restOffset;
        if (minSeparation >= speculativeDistance) {
            cache.clear();
            return minSeparation;
        }
        manifold.pointCount = finalPointCount;
        manifold.normal = refPlane.normal.copy();
        manifold.feature = b3_featureTriangleFace;
        cache.separation = minSeparation;
        cache.type = b3_faceAxisA;
        cache.indexA = query.faceIndex;
        cache.indexB = query.vertexIndex;
        return minSeparation;
    }

    private static void collideEdges(b3LocalManifold manifold, int capacity,
            b3Vec3 trianglePoint, b3Vec3 triangleEdge,
            b3HullData hull, EdgeQuery query, b3SATCache cache) {
        b3HullHalfEdge edge = hull.edges[query.indexB];
        b3HullHalfEdge twin = hull.edges[edge.twin];
        b3Vec3 hullPoint = hull.points[edge.origin];
        b3Vec3 hullEdge = b3Sub(hull.points[twin.origin], hullPoint);
        b3SegmentDistanceResult result = b3LineDistance(trianglePoint, triangleEdge, hullPoint, hullEdge);
        if (capacity == 0 || result.fraction1 < 0.0f || 1.0f < result.fraction1
                || result.fraction2 < 0.0f || 1.0f < result.fraction2) {
            cache.clear();
            return;
        }
        float separation = b3Dot(query.normal, b3Sub(hullPoint, trianglePoint));
        manifold.points[0].point = b3MulSV(0.5f, b3Add(result.point1, result.point2));
        manifold.points[0].separation = separation;
        manifold.points[0].pair = b3MakeFeaturePair(b3_featureShapeA, query.indexA, b3_featureShapeB,
                query.indexB);
        cache.separation = separation;
        cache.type = b3_edgePairAxis;
        cache.indexA = query.indexA;
        cache.indexB = query.indexB;
        manifold.normal = query.normal.copy();
        manifold.pointCount = 1;
        manifold.feature = EDGE_FEATURES[query.indexA];
    }

    private static boolean isTriangleMinkowskiFace(b3Vec3 triNormal, b3Vec3 triEdge,
            b3Vec3 hullNormal1, b3Vec3 hullNormal2, b3Vec3 hullEdge) {
        float cab = b3Dot(hullNormal1, triEdge);
        float dab = b3Dot(hullNormal2, triEdge);
        float bcd = b3Dot(triNormal, hullEdge);
        return cab * dab < 0.0f && cab * bcd > 0.0f;
    }

    static void collideHullAndTriangle(b3LocalManifold manifold, int capacity, b3HullData hull,
            b3Vec3 v1, b3Vec3 v2, b3Vec3 v3, b3SATCache cache, boolean enableSpeculative) {
        collideHullAndTriangleImpl(manifold, capacity, hull, v1, v2, v3, cache,
                enableSpeculative, hull.version == B3HullFormat.VERSION);
    }

    static void collideTriangleAndHull(b3LocalManifold manifold, int capacity, b3Vec3 v1, b3Vec3 v2,
            b3Vec3 v3, b3HullData hull, b3SATCache cache, boolean enableSpeculative) {
        collideHullAndTriangleImpl(manifold, capacity, hull, v1, v2, v3, cache,
                enableSpeculative, true);
    }

    private static void collideHullAndTriangleImpl(b3LocalManifold manifold, int capacity, b3HullData hull,
            b3Vec3 v1, b3Vec3 v2, b3Vec3 v3, b3SATCache cache,
            boolean enableSpeculative, boolean current) {
        manifold.pointCount = 0;
        manifold.feature = b3_featureNone;
        if (capacity < 4) {
            return;
        }
        b3Plane trianglePlane = b3MakePlaneFromPoints(v1, v2, v3);
        float linearSlop = B3_LINEAR_SLOP();
        float offset = b3PlaneSeparation(trianglePlane, hull.center);
        if (cache.type == b3_backsideAxis) {
            if (b3AbsFloat(cache.separation - offset) < linearSlop) {
                return;
            }
            cache.type = b3_invalidAxis;
        }
        if (offset < -linearSlop) {
            cache.type = b3_backsideAxis;
            cache.separation = offset;
            return;
        }
        TriangleData triangle = new TriangleData();
        triangle.v1 = v1.copy();
        triangle.v2 = v2.copy();
        triangle.v3 = v3.copy();
        triangle.e1 = b3Sub(v2, v1);
        triangle.e2 = b3Sub(v3, v2);
        triangle.e3 = b3Sub(v1, v3);
        triangle.plane = trianglePlane;
        triangle.restOffset = linearSlop;
        b3Vec3[] trianglePoints = triangle.points();
        b3Vec3[] triangleEdges = triangle.edges();
        float speculativeDistance = enableSpeculative ? 4.0f * linearSlop : triangle.restOffset;
        cache.hit = 1;

        switch (cache.type) {
            case b3_faceAxisA: {
                int vertexIndex = b3FindHullSupportVertex(hull, b3Neg(trianglePlane.normal));
                float separation = b3PlaneSeparation(trianglePlane, hull.points[vertexIndex]);
                if (separation > speculativeDistance) {
                    return;
                }
                FaceQuery query = new FaceQuery();
                query.separation = separation;
                query.faceIndex = cache.indexA;
                query.vertexIndex = vertexIndex;
                b3SATCache localCache = new b3SATCache(cache);
                float clipped = collideTriangleFace(manifold, capacity, triangle, hull, query, localCache,
                        enableSpeculative);
                if (manifold.pointCount > 0 && b3AbsFloat(cache.separation - clipped) < linearSlop) {
                    return;
                }
                manifold.pointCount = 0;
                cache.clear();
                break;
            }
            case b3_faceAxisB: {
                b3Plane plane = hull.planes[cache.indexB];
                int vertexIndex = 0;
                float distance = -b3Dot(v1, plane.normal);
                for (int i = 1; i < 3; ++i) {
                    float d = -b3Dot(trianglePoints[i], plane.normal);
                    if (d > distance) {
                        distance = d;
                        vertexIndex = i;
                    }
                }
                float separation = b3PlaneSeparation(plane, trianglePoints[vertexIndex]);
                if (separation > speculativeDistance) {
                    return;
                }
                if (separation >= -2.0f * linearSlop) {
                    FaceQuery query = new FaceQuery();
                    query.separation = separation;
                    query.faceIndex = cache.indexB;
                    query.vertexIndex = vertexIndex;
                    b3SATCache localCache = new b3SATCache(cache);
                    float clipped = collideHullFace(manifold, capacity, triangle, hull, query, localCache,
                            enableSpeculative);
                    if (manifold.pointCount > 0 && b3AbsFloat(cache.separation - clipped) < linearSlop) {
                        return;
                    }
                }
                manifold.pointCount = 0;
                cache.clear();
                break;
            }
            case b3_edgePairAxis: {
                int indexA = cache.indexA;
                int indexB = cache.indexB;
                b3HullHalfEdge edge = hull.edges[indexB];
                b3HullHalfEdge twin = hull.edges[indexB + 1];
                b3Vec3 hullPoint = hull.points[edge.origin];
                b3Vec3 hullEdge = b3Sub(hull.points[twin.origin], hullPoint);
                b3Vec3 hullNormal1 = hull.planes[edge.face].normal;
                b3Vec3 hullNormal2 = hull.planes[twin.face].normal;
                b3Vec3 triPoint = trianglePoints[indexA];
                b3Vec3 triEdge = triangleEdges[indexA];
                float cab = b3Dot(hullNormal1, triEdge);
                float dab = b3Dot(hullNormal2, triEdge);
                float bcd = b3Dot(trianglePlane.normal, hullEdge);
                if (cab * dab < 0.0f && cab * bcd > 0.0f
                        && b3MaxFloat(cab * cab, dab * dab) >= B3_PARALLEL_EDGE_TOL * B3_PARALLEL_EDGE_TOL
                                * b3LengthSquared(triEdge)) {
                    float t = cab / (cab - dab);
                    b3Vec3 axis = b3Normalize(b3Lerp(hullNormal1, hullNormal2, t));
                    float separation = b3Dot(axis, b3Sub(triPoint, hullPoint));
                    if (separation > speculativeDistance) {
                        return;
                    }
                    if (b3AbsFloat(cache.separation - separation) < linearSlop) {
                        EdgeQuery query = new EdgeQuery();
                        query.normal = b3Neg(axis);
                        query.indexA = indexA;
                        query.indexB = indexB;
                        query.separation = separation;
                        b3SATCache localCache = new b3SATCache(cache);
                        collideEdges(manifold, capacity, triPoint, triEdge, hull, query, localCache);
                        if (manifold.pointCount > 0) {
                            return;
                        }
                    }
                }
                cache.clear();
                break;
            }
            case b3_manualFaceAxisA: {
                FaceQuery query = queryTriangleFace(triangle, hull);
                collideTriangleFace(manifold, capacity, triangle, hull, query, cache, enableSpeculative);
                return;
            }
            case b3_manualFaceAxisB: {
                FaceQuery query = queryHullFace(triangle, hull, current);
                collideHullFace(manifold, capacity, triangle, hull, query, cache, enableSpeculative);
                return;
            }
            case b3_manualEdgePairAxis: {
                EdgeQuery query = queryTriangleAndHullEdges(triangle, hull, current);
                if (query.indexA != -1) {
                    collideEdges(manifold, capacity, trianglePoints[query.indexA],
                            triangleEdges[query.indexA],
                            hull, query, cache);
                }
                return;
            }
            default:
                if (cache.type != b3_invalidAxis) {
                    throw new IllegalArgumentException("invalid triangle SAT cache type");
                }
                break;
        }

        cache.hit = 0;
        FaceQuery faceQueryA = queryTriangleFace(triangle, hull);
        if (faceQueryA.separation > speculativeDistance) {
            cache.separation = faceQueryA.separation;
            cache.type = b3_faceAxisA;
            cache.indexA = current ? faceQueryA.faceIndex : 0;
            cache.indexB = current ? faceQueryA.vertexIndex : 0xFF;
            return;
        }
        FaceQuery faceQueryB = queryHullFace(triangle, hull, current);
        if (faceQueryB.separation > speculativeDistance) {
            cache.separation = faceQueryB.separation;
            cache.type = b3_faceAxisB;
            cache.indexA = current ? faceQueryB.vertexIndex : 0xFF;
            cache.indexB = faceQueryB.faceIndex;
            return;
        }
        EdgeQuery edgeQuery = queryTriangleAndHullEdges(triangle, hull, current);
        if (edgeQuery.separation > speculativeDistance) {
            cache.separation = edgeQuery.separation;
            cache.type = b3_edgePairAxis;
            cache.indexA = edgeQuery.indexA;
            cache.indexB = edgeQuery.indexB;
            return;
        }

        float clippedFaceSeparation;
        b3Vec3 hullNormal = hull.planes[faceQueryB.faceIndex].normal;
        boolean pushingDown = b3Dot(hullNormal, trianglePlane.normal) > 0.25f;
        if ((current ? faceQueryB.separation >= faceQueryA.separation
                : faceQueryB.separation > faceQueryA.separation + linearSlop) && !pushingDown) {
            clippedFaceSeparation = collideHullFace(manifold, capacity, triangle, hull, faceQueryB, cache,
                    enableSpeculative);
        } else {
            clippedFaceSeparation = collideTriangleFace(manifold, capacity, triangle, hull, faceQueryA, cache,
                    enableSpeculative);
        }
        if (edgeQuery.indexA != -1) {
            float maxFaceSeparation = b3MaxFloat(faceQueryA.separation, faceQueryB.separation);
            boolean crossesEdge = manifold.pointCount > 0
                    && manifold.feature == b3_featureHullFace && edgeQuery.separation > clippedFaceSeparation
                    && b3AbsFloat(b3Dot(hullNormal, b3Normalize(triangleEdges[edgeQuery.indexA]))) > 0.1f;
            if (crossesEdge || (manifold.pointCount == 0 && edgeQuery.separation > maxFaceSeparation)
                    || (manifold.pointCount == 1
                            && edgeQuery.separation > clippedFaceSeparation + linearSlop)) {
                manifold.pointCount = 0;
                collideEdges(manifold, capacity, trianglePoints[edgeQuery.indexA],
                        triangleEdges[edgeQuery.indexA],
                        hull, edgeQuery, cache);
                if (crossesEdge && manifold.pointCount == 0) {
                    collideHullFace(manifold, capacity, triangle, hull, faceQueryB, cache, enableSpeculative);
                }
            }
        }
        if (manifold.pointCount == 0) {
            b3DistanceInput input = new b3DistanceInput();
            input.proxyA = new b3ShapeProxy(trianglePoints, 3, 0.0f);
            b3ShapeProxy hullProxy = new b3ShapeProxy();
            hullProxy.points = hull.points;
            hullProxy.count = hull.vertexCount;
            input.proxyB = hullProxy;
            input.transform = b3Transform_identity.copy();
            input.useRadii = false;
            b3SimplexCache simplexCache = new b3SimplexCache();
            b3DistanceOutput output = b3ShapeDistance(input, simplexCache, null, 0);
            if (output.distance > 0.0f && output.distance <= speculativeDistance) {
                manifold.pointCount = 1;
                manifold.feature = getTriangleFeature(simplexCache);
                manifold.normal = output.normal.copy();
                manifold.points[0].point = output.pointB.copy();
                manifold.points[0].separation = output.distance;
                manifold.points[0].pair = new b3FeaturePair();
            }
            if (current) {
                cache.clear();
            }
        }
    }

    private static void requireTriangle(b3Vec3[] triangle) {
        if (triangle == null || triangle.length < 3) {
            throw new IllegalArgumentException("triangle must contain three vertices");
        }
    }
}
