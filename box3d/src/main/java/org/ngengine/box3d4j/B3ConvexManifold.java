package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.B3_PARALLEL_EDGE_TOL;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3FindHullSupportFace;
import static org.ngengine.box3d4j.B3.b3FindHullSupportVertex;
import static org.ngengine.box3d4j.B3.b3InvTransformPoint;
import static org.ngengine.box3d4j.B3.b3InvertTransform;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3Lerp;
import static org.ngengine.box3d4j.B3.b3LineDistance;
import static org.ngengine.box3d4j.B3.b3MakeFeaturePair;
import static org.ngengine.box3d4j.B3.b3MakeMatrixFromQuat;
import static org.ngengine.box3d4j.B3.b3MakePlaneFromNormalAndPoint;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MinInt;
import static org.ngengine.box3d4j.B3.b3MulMV;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3MulSub;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3PlaneSeparation;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3ShapeDistance;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TransformPlane;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3_edgePairAxis;
import static org.ngengine.box3d4j.B3.b3_faceAxisA;
import static org.ngengine.box3d4j.B3.b3_faceAxisB;
import static org.ngengine.box3d4j.B3.b3_featureShapeA;
import static org.ngengine.box3d4j.B3.b3_featureShapeB;
import static org.ngengine.box3d4j.B3.b3_invalidAxis;
import static org.ngengine.box3d4j.B3.b3_manualEdgePairAxis;
import static org.ngengine.box3d4j.B3.b3_manualFaceAxisA;
import static org.ngengine.box3d4j.B3.b3_manualFaceAxisB;

/**
 * Direct translation of hull/capsule and hull/hull SAT manifold generation.
 */
final class B3ConvexManifold {
    private static final int MAX_CLIP_POINTS = 64;

    private B3ConvexManifold() {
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

    private static final class ClipVertex {
        b3Vec3 position = new b3Vec3();
        float separation;
        b3FeaturePair pair = new b3FeaturePair();

        ClipVertex() {
        }

        ClipVertex(ClipVertex other) {
            set(other);
        }

        void set(ClipVertex other) {
            position.set(other.position);
            separation = other.separation;
            copyPair(pair, other.pair);
        }
    }

    /**
     * Per-worker clipping storage. Collision callbacks are not recursively re-entered on one worker.
     */
    private static final class FaceContactScratch {
        final ClipVertex[] buffer1 = new ClipVertex[MAX_CLIP_POINTS];
        final ClipVertex[] buffer2 = new ClipVertex[MAX_CLIP_POINTS];
        final b3LocalManifoldPoint[] points = new b3LocalManifoldPoint[MAX_CLIP_POINTS];
        final b3Vec3 searchDirection = new b3Vec3();
        final b3Vec3 rotatedDirection = new b3Vec3();
        final b3Vec3 reduceVector1 = new b3Vec3();
        final b3Vec3 reduceVector2 = new b3Vec3();
        final b3Vec3 reduceCross = new b3Vec3();
        final b3Vec3 reduceBase = new b3Vec3();
        final B3HullSAT.Query axes = new B3HullSAT.Query();
        final FaceQuery faceAQuery = new FaceQuery();
        final FaceQuery faceBQuery = new FaceQuery();
        final EdgeQuery edgeQuery = new EdgeQuery();
        final b3SATCache temporaryCache = new b3SATCache();
        final b3SATCache edgeCache = new b3SATCache();
        final b3LocalManifold edgeManifold = new b3LocalManifold(1);

        FaceContactScratch() {
            for (int i = 0; i < MAX_CLIP_POINTS; ++i) {
                buffer1[i] = new ClipVertex();
                buffer2[i] = new ClipVertex();
                points[i] = new b3LocalManifoldPoint();
            }
        }
    }

    private static final ThreadLocal<FaceContactScratch> FACE_CONTACT_SCRATCH = ThreadLocal
            .withInitial(FaceContactScratch::new);

    private static void copyPair(b3FeaturePair target, b3FeaturePair source) {
        target.owner1 = source.owner1;
        target.index1 = source.index1;
        target.owner2 = source.owner2;
        target.index2 = source.index2;
    }

    private static void copyLocalPoint(b3LocalManifoldPoint target, b3LocalManifoldPoint source) {
        target.point.set(source.point);
        target.separation = source.separation;
        copyPair(target.pair, source.pair);
        target.triangleIndex = source.triangleIndex;
    }

    private static void arbitraryPerpInto(b3Vec3 out, b3Vec3 value) {
        float x;
        float y;
        float z;
        if (value.x < -0.5f || 0.5f < value.x) {
            float a = 0.67f;
            float b = -0.42f;
            x = a * value.y + b * value.z;
            y = -a * value.x;
            z = -b * value.x;
        } else if (value.y < -0.5f || 0.5f < value.y) {
            float a = 0.67f;
            float c = -0.42f;
            x = a * value.y;
            y = -a * value.x + c * value.z;
            z = -c * value.y;
        } else {
            float a = 0.67f;
            float b = -0.42f;
            x = a * value.z;
            y = b * value.z;
            z = -a * value.x - b * value.y;
        }
        float lengthSquared = x * x + y * y + z * z;
        if (lengthSquared > 1000.0f * Float.MIN_NORMAL) {
            float scale = 1.0f / (float) Math.sqrt(lengthSquared);
            out.set(scale * x, scale * y, scale * z);
        } else {
            out.set(0.0f, 0.0f, 0.0f);
        }
    }

    private static void invRotateInto(b3Vec3 out, b3Quat rotation, b3Vec3 value) {
        float t1x = rotation.v.y * value.z - rotation.v.z * value.y;
        float t1y = rotation.v.z * value.x - rotation.v.x * value.z;
        float t1z = rotation.v.x * value.y - rotation.v.y * value.x;
        float t2x = t1x - rotation.s * value.x;
        float t2y = t1y - rotation.s * value.y;
        float t2z = t1z - rotation.s * value.z;
        float t3x = rotation.v.y * t2z - rotation.v.z * t2y;
        float t3y = rotation.v.z * t2x - rotation.v.x * t2z;
        float t3z = rotation.v.x * t2y - rotation.v.y * t2x;
        out.set(value.x + 2.0f * t3x, value.y + 2.0f * t3y, value.z + 2.0f * t3z);
    }

    private static void subInto(b3Vec3 out, b3Vec3 a, b3Vec3 b) {
        out.set(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    private static void mulSubInto(b3Vec3 out, b3Vec3 a, float scale, b3Vec3 b) {
        out.set(a.x - scale * b.x, a.y - scale * b.y, a.z - scale * b.z);
    }

    private static void crossInto(b3Vec3 out, b3Vec3 a, b3Vec3 b) {
        float x = a.y * b.z - a.z * b.y;
        float y = a.z * b.x - a.x * b.z;
        float z = a.x * b.y - a.y * b.x;
        out.set(x, y, z);
    }

    private static int clipSegment(ClipVertex[] segment, b3Plane plane) {
        int count = 0;
        ClipVertex vertex1 = new ClipVertex(segment[0]);
        ClipVertex vertex2 = new ClipVertex(segment[1]);
        float distance1 = b3PlaneSeparation(plane, vertex1.position);
        float distance2 = b3PlaneSeparation(plane, vertex2.position);
        if (distance1 <= 0.0f) {
            segment[count++] = vertex1;
        }
        if (distance2 <= 0.0f) {
            segment[count++] = vertex2;
        }
        if (distance1 * distance2 < 0.0f) {
            float t = distance1 / (distance1 - distance2);
            ClipVertex vertex = new ClipVertex();
            vertex.position = b3Add(b3MulSV(1.0f - t, vertex1.position), b3MulSV(t, vertex2.position));
            vertex.pair = new b3FeaturePair(distance1 > 0.0f ? vertex1.pair : vertex2.pair);
            segment[count++] = vertex;
        }
        return count;
    }

    private static int clipSegmentToHullFace(ClipVertex[] segment, b3HullData hull, int refFace) {
        b3Plane refPlane = hull.planes[refFace];
        int edgeIndex = hull.faces[refFace].edge;
        do {
            b3HullHalfEdge edge = hull.edges[edgeIndex];
            int nextEdgeIndex = edge.next;
            b3HullHalfEdge next = hull.edges[nextEdgeIndex];
            b3Vec3 vertex1 = hull.points[edge.origin];
            b3Vec3 vertex2 = hull.points[next.origin];
            b3Vec3 tangent = b3Normalize(b3Sub(vertex2, vertex1));
            b3Vec3 binormal = b3Cross(tangent, refPlane.normal);
            if (clipSegment(segment, b3MakePlaneFromNormalAndPoint(binormal, vertex1)) < 2) {
                return 0;
            }
            edgeIndex = nextEdgeIndex;
        } while (edgeIndex != hull.faces[refFace].edge);
        return 2;
    }

    private static int pointSupport(b3Vec3[] points, b3Vec3 direction) {
        int best = 0;
        float bestValue = b3Dot(points[0], direction);
        for (int i = 1; i < points.length; ++i) {
            float value = b3Dot(points[i], direction);
            if (value > bestValue) {
                best = i;
                bestValue = value;
            }
        }
        return best;
    }

    private static FaceQuery queryFaceHullCapsule(b3HullData hull, b3Capsule capsule, b3Transform transform) {
        b3Vec3[] capsulePoints = {
                b3TransformPoint(transform, capsule.center1), b3TransformPoint(transform, capsule.center2)
        };
        FaceQuery query = new FaceQuery();
        query.faceIndex = -1;
        query.vertexIndex = -1;
        query.separation = -Float.MAX_VALUE;
        for (int i = 0; i < hull.faceCount; ++i) {
            b3Plane plane = hull.planes[i];
            int vertexIndex = pointSupport(capsulePoints, b3Neg(plane.normal));
            float separation = b3PlaneSeparation(plane, capsulePoints[vertexIndex]);
            if (separation > query.separation) {
                query.faceIndex = i;
                query.vertexIndex = vertexIndex;
                query.separation = separation;
            }
        }
        return query;
    }

    private static FaceQuery queryFaceDirections(b3HullData hullA, b3HullData hullB,
            b3Transform relativeTransform) {
        b3Transform transform = b3InvertTransform(relativeTransform);
        FaceQuery query = new FaceQuery();
        query.faceIndex = -1;
        query.vertexIndex = -1;
        query.separation = -Float.MAX_VALUE;
        for (int i = 0; i < hullA.faceCount; ++i) {
            b3Plane plane = b3TransformPlane(transform, hullA.planes[i]);
            int vertexIndex = findHullSupportVertex(hullB, -plane.normal.x,
                    -plane.normal.y, -plane.normal.z);
            float separation = b3PlaneSeparation(plane, hullB.points[vertexIndex]);
            if (separation > query.separation) {
                query.faceIndex = i;
                query.vertexIndex = vertexIndex;
                query.separation = separation;
            }
        }
        return query;
    }

    private static int findHullSupportVertex(b3HullData hull, float x, float y, float z) {
        int bestIndex = -1;
        float bestDot = -Float.MAX_VALUE;
        for (int i = 0; i < hull.vertexCount; ++i) {
            b3Vec3 point = hull.points[i];
            float dot = x * point.x + y * point.y + z * point.z;
            if (dot > bestDot) {
                bestIndex = i;
                bestDot = dot;
            }
        }
        return bestIndex;
    }

    private static EdgeQuery queryEdgeHullCapsule(b3HullData hull, b3Capsule capsule, b3Transform transform) {
        EdgeQuery query = new EdgeQuery();
        query.separation = -Float.MAX_VALUE;
        query.indexA = -1;
        query.indexB = -1;
        b3Vec3 pA = b3TransformPoint(transform, capsule.center1);
        b3Vec3 qA = b3TransformPoint(transform, capsule.center2);
        b3Vec3 eA = b3Sub(qA, pA);
        float squaredTolerance = B3_PARALLEL_EDGE_TOL * B3_PARALLEL_EDGE_TOL;
        for (int index = 0; index < hull.edgeCount; index += 2) {
            b3HullHalfEdge edge = hull.edges[index];
            b3HullHalfEdge twin = hull.edges[index + 1];
            b3Vec3 qB = hull.points[twin.origin];
            b3Vec3 uB = hull.planes[edge.face].normal;
            b3Vec3 vB = hull.planes[twin.face].normal;
            float cba = b3Dot(uB, eA);
            float dba = b3Dot(vB, eA);
            if (cba * dba < 0.0f) {
                if (b3MaxFloat(cba * cba, dba * dba) < squaredTolerance * b3LengthSquared(eA)) {
                    continue;
                }
                float t = cba / (cba - dba);
                b3Vec3 axis = b3Normalize(b3Lerp(uB, vB, t));
                float separation = b3Dot(axis, b3Sub(qA, qB));
                if (separation > query.separation) {
                    query.normal = axis;
                    query.separation = separation;
                    query.indexA = 0;
                    query.indexB = index;
                }
            }
        }
        return query;
    }

    private static EdgeQuery queryEdgeDirections(b3HullData hullA, b3HullData hullB,
            b3Transform transformBtoA) {
        EdgeQuery query = new EdgeQuery();
        query.separation = -Float.MAX_VALUE;
        query.indexA = -1;
        query.indexB = -1;
        b3Matrix3 matrix = b3MakeMatrixFromQuat(transformBtoA.q);
        float squaredTolerance = B3_PARALLEL_EDGE_TOL * B3_PARALLEL_EDGE_TOL;
        for (int indexB = 0; indexB < hullB.edgeCount; indexB += 2) {
            b3HullHalfEdge edgeB = hullB.edges[indexB];
            b3HullHalfEdge twinB = hullB.edges[indexB + 1];
            b3Vec3 qB = hullB.points[twinB.origin];
            b3Vec3 eB = b3MulMV(matrix, b3Sub(qB, hullB.points[edgeB.origin]));
            qB = b3Add(b3MulMV(matrix, qB), transformBtoA.p);
            b3Vec3 uB = b3MulMV(matrix, hullB.planes[edgeB.face].normal);
            b3Vec3 vB = b3MulMV(matrix, hullB.planes[twinB.face].normal);
            for (int indexA = 0; indexA < hullA.edgeCount; indexA += 2) {
                b3HullHalfEdge edgeA = hullA.edges[indexA];
                b3HullHalfEdge twinA = hullA.edges[indexA + 1];
                b3Vec3 qA = hullA.points[twinA.origin];
                b3Vec3 eA = b3Sub(qA, hullA.points[edgeA.origin]);
                b3Vec3 uA = hullA.planes[edgeA.face].normal;
                b3Vec3 vA = hullA.planes[twinA.face].normal;
                float cba = b3Dot(uB, eA);
                float dba = b3Dot(vB, eA);
                float adc = -b3Dot(uA, eB);
                float bdc = -b3Dot(vA, eB);
                if (cba * dba < 0.0f && adc * bdc < 0.0f && cba * bdc > 0.0f) {
                    if (b3MaxFloat(cba * cba, dba * dba) < squaredTolerance * b3LengthSquared(eA)) {
                        continue;
                    }
                    float t = cba / (cba - dba);
                    b3Vec3 axis = b3Normalize(b3Lerp(uB, vB, t));
                    float separation = b3Dot(axis, b3Sub(qA, qB));
                    if (separation > query.separation) {
                        query.normal = b3Neg(axis);
                        query.separation = separation;
                        query.indexA = indexA;
                        query.indexB = indexB;
                    }
                }
            }
        }
        return query;
    }

    private static boolean buildHullFaceCapsule(b3LocalManifold manifold, b3HullData hull,
            b3Capsule capsule, b3Transform transform, FaceQuery query) {
        int refFace = query.faceIndex;
        b3Plane refPlane = hull.planes[refFace];
        ClipVertex[] segment = { new ClipVertex(), new ClipVertex() };
        segment[0].position = b3TransformPoint(transform, capsule.center1);
        segment[0].pair = b3MakeFeaturePair(b3_featureShapeA, 0, b3_featureShapeA, 0);
        segment[1].position = b3TransformPoint(transform, capsule.center2);
        segment[1].pair = b3MakeFeaturePair(b3_featureShapeA, 1, b3_featureShapeA, 1);
        if (clipSegmentToHullFace(segment, hull, refFace) < 2) {
            return false;
        }
        float distance1 = b3PlaneSeparation(refPlane, segment[0].position);
        float distance2 = b3PlaneSeparation(refPlane, segment[1].position);
        if (distance1 <= 4.0f * B3_LINEAR_SLOP() || distance2 <= 4.0f * B3_LINEAR_SLOP()) {
            manifold.normal = refPlane.normal.copy();
            manifold.pointCount = 2;
            manifold.points[0].point = b3MulSub(segment[0].position, 0.5f * (distance1 + capsule.radius),
                    refPlane.normal);
            manifold.points[0].separation = distance1 - capsule.radius;
            manifold.points[0].pair = new b3FeaturePair(segment[0].pair);
            manifold.points[1].point = b3MulSub(segment[1].position, 0.5f * (distance2 + capsule.radius),
                    refPlane.normal);
            manifold.points[1].separation = distance2 - capsule.radius;
            manifold.points[1].pair = new b3FeaturePair(segment[1].pair);
            return true;
        }
        return false;
    }

    private static float deepestSeparation(b3LocalManifold manifold) {
        float value = Float.MAX_VALUE;
        for (int i = 0; i < manifold.pointCount; ++i) {
            value = b3MinFloat(value, manifold.points[i].separation);
        }
        return value;
    }

    private static boolean buildHullCapsuleEdge(b3LocalManifold manifold, int capacity, b3HullData hull,
            b3Capsule capsule, b3Transform transform, EdgeQuery query) {
        if (capacity < 1) {
            return false;
        }
        b3Vec3 pc = b3TransformPoint(transform, capsule.center1);
        b3Vec3 qc = b3TransformPoint(transform, capsule.center2);
        b3Vec3 ec = b3Sub(qc, pc);
        b3HullHalfEdge edge = hull.edges[query.indexB];
        b3HullHalfEdge twin = hull.edges[edge.twin];
        b3Vec3 ph = hull.points[edge.origin];
        b3Vec3 qh = hull.points[twin.origin];
        b3Vec3 eh = b3Sub(qh, ph);
        b3Vec3 normal = query.normal;
        b3SegmentDistanceResult result = b3LineDistance(ph, eh, pc, ec);
        if (!withinSegments(result)) {
            return false;
        }
        float separation = b3Dot(normal, b3Sub(result.point2, result.point1));
        manifold.normal = normal;
        manifold.pointCount = 1;
        manifold.points[0].point = b3MulSV(0.5f,
                b3Add(b3MulSub(result.point1, capsule.radius, normal), result.point2));
        manifold.points[0].separation = separation - capsule.radius;
        b3FeaturePair pair = manifold.points[0].pair;
        pair.owner1 = b3_featureShapeA;
        pair.index1 = query.indexA;
        pair.owner2 = b3_featureShapeB;
        pair.index2 = query.indexB;
        return true;
    }

    private static boolean withinSegments(b3SegmentDistanceResult result) {
        return 0.0f <= result.fraction1 && result.fraction1 <= 1.0f
                && 0.0f <= result.fraction2 && result.fraction2 <= 1.0f;
    }

    static void collideHullAndCapsule(b3LocalManifold manifold, int capacity, b3HullData hull,
            b3Capsule capsule, b3Transform transform, b3SimplexCache cache) {
        collideHullAndCapsuleImpl(manifold, capacity, hull, capsule, transform, cache,
                hull.version == B3HullFormat.VERSION);
    }

    static void collideCurrentHullAndCapsule(b3LocalManifold manifold, int capacity, b3HullData hull,
            b3Capsule capsule, b3Transform transform, b3SimplexCache cache) {
        collideHullAndCapsuleImpl(manifold, capacity, hull, capsule, transform, cache, true);
    }

    private static void collideHullAndCapsuleImpl(b3LocalManifold manifold, int capacity, b3HullData hull,
            b3Capsule capsule, b3Transform transform, b3SimplexCache cache,
            boolean current) {
        manifold.pointCount = 0;
        if (capacity < 2) {
            return;
        }
        b3DistanceInput input = new b3DistanceInput();
        b3ShapeProxy hullProxy = new b3ShapeProxy();
        hullProxy.points = hull.points;
        hullProxy.count = hull.vertexCount;
        input.proxyA = hullProxy;
        input.proxyB = new b3ShapeProxy(new b3Vec3[] { capsule.center1, capsule.center2 }, 2, 0.0f);
        input.transform = transform.copy();
        input.useRadii = false;
        b3DistanceOutput output = b3ShapeDistance(input, cache, null, 0);
        float speculativeDistance = 4.0f * B3_LINEAR_SLOP();
        if (output.distance > capsule.radius + speculativeDistance) {
            clear(cache);
            return;
        }
        if (output.distance > 100.0f * Math.ulp(1.0f)) {
            b3Vec3 delta = output.normal;
            int refFace = b3FindHullSupportFace(hull, delta);
            b3Plane refPlane = hull.planes[refFace];
            if (b3AbsFloat(b3Dot(refPlane.normal, delta)) > 0.998f) {
                ClipVertex[] vertices = { new ClipVertex(), new ClipVertex() };
                vertices[0].position = b3TransformPoint(transform, capsule.center1);
                vertices[0].pair = b3MakeFeaturePair(b3_featureShapeA, 0, b3_featureShapeA, 0);
                vertices[1].position = b3TransformPoint(transform, capsule.center2);
                vertices[1].pair = b3MakeFeaturePair(b3_featureShapeA, 1, b3_featureShapeA, 1);
                if (clipSegmentToHullFace(vertices, hull, refFace) == 2) {
                    float d1 = b3PlaneSeparation(refPlane, vertices[0].position);
                    float d2 = b3PlaneSeparation(refPlane, vertices[1].position);
                    if (d1 <= capsule.radius + speculativeDistance
                            || d2 <= capsule.radius + speculativeDistance) {
                        manifold.normal = refPlane.normal.copy();
                        manifold.pointCount = 2;
                        manifold.points[0].point = b3MulSub(vertices[0].position,
                                0.5f * (capsule.radius + d1), refPlane.normal);
                        manifold.points[0].separation = d1 - capsule.radius;
                        manifold.points[0].pair = new b3FeaturePair(vertices[0].pair);
                        manifold.points[1].point = b3MulSub(vertices[1].position,
                                0.5f * (capsule.radius + d2), refPlane.normal);
                        manifold.points[1].separation = d2 - capsule.radius;
                        manifold.points[1].pair = new b3FeaturePair(vertices[1].pair);
                        return;
                    }
                }
            }
            manifold.normal = delta.copy();
            manifold.pointCount = 1;
            manifold.points[0].point = b3MulSV(0.5f,
                    b3Add(b3MulSub(output.pointA, capsule.radius, delta), output.pointB));
            manifold.points[0].separation = output.distance - capsule.radius;
            manifold.points[0].pair = new b3FeaturePair();
            return;
        }
        FaceQuery faceQuery = queryFaceHullCapsule(hull, capsule, transform);
        if (faceQuery.separation > capsule.radius) {
            return;
        }
        EdgeQuery edgeQuery = queryEdgeHullCapsule(hull, capsule, transform);
        if (edgeQuery.separation > capsule.radius) {
            return;
        }
        float faceSeparation = faceQuery.separation - capsule.radius;
        buildHullFaceCapsule(manifold, hull, capsule, transform, faceQuery);
        if (manifold.pointCount > 1) {
            faceSeparation = deepestSeparation(manifold);
        }
        if (current && edgeQuery.indexA == B3_NULL_INDEX) {
            return;
        }
        float edgeSeparation = edgeQuery.separation - capsule.radius;
        float edgeThreshold = current ? faceSeparation + B3_LINEAR_SLOP()
                : 0.90f * faceSeparation + 0.5f * B3_LINEAR_SLOP();
        if (manifold.pointCount == 0 || edgeSeparation > edgeThreshold) {
            buildHullCapsuleEdge(manifold, capacity, hull, capsule, transform, edgeQuery);
        }
    }

    private static void clear(b3SimplexCache cache) {
        cache.metric = 0.0f;
        cache.count = 0;
        java.util.Arrays.fill(cache.indexA, 0);
        java.util.Arrays.fill(cache.indexB, 0);
    }

    private static int findIncidentFace(b3HullData hull, b3Vec3 refNormal, int vertexIndex) {
        int minEdgeIndex = -1;
        float minProjection = Float.MAX_VALUE;
        int edgeIndex = hull.vertices[vertexIndex].edge;
        int start = edgeIndex;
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
        b3HullHalfEdge minEdge = hull.edges[minEdgeIndex];
        int face1 = minEdge.face;
        int face2 = hull.edges[minEdge.twin].face;
        return b3Dot(hull.planes[face1].normal, refNormal) < b3Dot(hull.planes[face2].normal, refNormal)
                ? face1
                : face2;
    }

    private static int buildPolygon(ClipVertex[] out, b3Transform transform, b3HullData hull,
            int incidentFace, b3Plane refPlane) {
        int edgeIndex = hull.faces[incidentFace].edge;
        int start = edgeIndex;
        int count = 0;
        b3Matrix3 matrix = b3MakeMatrixFromQuat(transform.q);
        do {
            b3HullHalfEdge edge = hull.edges[edgeIndex];
            int nextEdgeIndex = edge.next;
            b3HullHalfEdge next = hull.edges[nextEdgeIndex];
            ClipVertex vertex = out[count++];
            b3Vec3 point = hull.points[next.origin];
            vertex.position.set(
                    matrix.cx.x * point.x + matrix.cy.x * point.y + matrix.cz.x * point.z + transform.p.x,
                    matrix.cx.y * point.x + matrix.cy.y * point.y + matrix.cz.y * point.z + transform.p.y,
                    matrix.cx.z * point.x + matrix.cy.z * point.y + matrix.cz.z * point.z + transform.p.z);
            vertex.separation = b3PlaneSeparation(refPlane, vertex.position);
            vertex.pair.owner1 = b3_featureShapeB;
            vertex.pair.index1 = edgeIndex;
            vertex.pair.owner2 = b3_featureShapeB;
            vertex.pair.index2 = nextEdgeIndex;
            edgeIndex = nextEdgeIndex;
        } while (edgeIndex != start && count < MAX_CLIP_POINTS);
        return count;
    }

    private static int clipPolygon(ClipVertex[] out, ClipVertex[] polygon, int count,
            b3Plane clipPlane, int edge, b3Plane refPlane) {
        ClipVertex vertex1 = polygon[count - 1];
        float distance1 = b3PlaneSeparation(clipPlane, vertex1.position);
        int outCount = 0;
        for (int index = 0; index < count; ++index) {
            ClipVertex vertex2 = polygon[index];
            float distance2 = b3PlaneSeparation(clipPlane, vertex2.position);
            if (distance1 <= 0.0f && distance2 <= 0.0f) {
                out[outCount++].set(vertex2);
            } else if (distance1 <= 0.0f && distance2 > 0.0f) {
                float fraction = distance1 / (distance1 - distance2);
                ClipVertex vertex = out[outCount++];
                vertex.position.set(
                        vertex1.position.x + fraction * (vertex2.position.x - vertex1.position.x),
                        vertex1.position.y + fraction * (vertex2.position.y - vertex1.position.y),
                        vertex1.position.z + fraction * (vertex2.position.z - vertex1.position.z));
                vertex.separation = b3PlaneSeparation(refPlane, vertex.position);
                copyPair(vertex.pair, vertex2.pair);
                vertex.pair.owner2 = b3_featureShapeA;
                vertex.pair.index2 = edge;
            } else if (distance2 <= 0.0f && distance1 > 0.0f) {
                float fraction = distance1 / (distance1 - distance2);
                ClipVertex vertex = out[outCount++];
                vertex.position.set(
                        vertex1.position.x + fraction * (vertex2.position.x - vertex1.position.x),
                        vertex1.position.y + fraction * (vertex2.position.y - vertex1.position.y),
                        vertex1.position.z + fraction * (vertex2.position.z - vertex1.position.z));
                vertex.separation = b3PlaneSeparation(refPlane, vertex.position);
                copyPair(vertex.pair, vertex1.pair);
                vertex.pair.owner1 = b3_featureShapeA;
                vertex.pair.index1 = edge;
                out[outCount++].set(vertex2);
            }
            vertex1 = vertex2;
            distance1 = distance2;
        }
        return outCount;
    }

    private static void reduceManifoldPoints(b3LocalManifold manifold, int capacity,
            b3LocalManifoldPoint[] points, int count) {
        if (capacity < 4) {
            return;
        }
        if (count <= 4) {
            for (int i = 0; i < count; ++i) {
                copyLocalPoint(manifold.points[i], points[i]);
            }
            manifold.pointCount = count;
            return;
        }
        b3Vec3 normal = manifold.normal;
        float speculativeDistance = 4.0f * B3_LINEAR_SLOP();
        float tolSqr = speculativeDistance * speculativeDistance;
        float bias = 0.95f;
        int bestIndex = -1;
        float bestScore = -Float.MAX_VALUE;
        FaceContactScratch scratch = FACE_CONTACT_SCRATCH.get();
        b3Vec3 searchDirection = scratch.searchDirection;
        arbitraryPerpInto(searchDirection, normal);
        for (int i = 0; i < count; ++i) {
            if (points[i].separation > speculativeDistance) {
                continue;
            }
            float score = -points[i].separation + b3Dot(searchDirection, points[i].point);
            if (bias * score > bestScore) {
                bestIndex = i;
                bestScore = score;
            }
        }
        if (bestIndex == -1) {
            manifold.pointCount = 0;
            return;
        }
        copyLocalPoint(manifold.points[0], points[bestIndex]);
        manifold.pointCount = 1;
        b3LocalManifoldPoint swapPoint = points[bestIndex];
        points[bestIndex] = points[count - 1];
        points[count - 1] = swapPoint;
        --count;
        b3Vec3 a = manifold.points[0].point;

        bestScore = 0.0f;
        bestIndex = -1;
        b3Vec3 reduceVector1 = scratch.reduceVector1;
        b3Vec3 reduceVector2 = scratch.reduceVector2;
        b3Vec3 reduceCross = scratch.reduceCross;
        for (int i = 0; i < count; ++i) {
            subInto(reduceVector1, points[i].point, a);
            mulSubInto(reduceVector2, reduceVector1, b3Dot(reduceVector1, normal), normal);
            float distanceSquared = b3LengthSquared(reduceVector2);
            float separation = b3MaxFloat(0.0f, -points[i].separation);
            float score = distanceSquared + 4.0f * separation * separation;
            if (bias * score > bestScore) {
                bestScore = score;
                bestIndex = i;
            }
        }
        if (bestScore < tolSqr) {
            return;
        }
        copyLocalPoint(manifold.points[1], points[bestIndex]);
        manifold.pointCount = 2;
        swapPoint = points[bestIndex];
        points[bestIndex] = points[count - 1];
        points[count - 1] = swapPoint;
        --count;
        b3Vec3 b = manifold.points[1].point;

        bestScore = tolSqr;
        bestIndex = -1;
        float bestSignedArea = 0.0f;
        b3Vec3 ba = scratch.reduceBase;
        subInto(ba, b, a);
        for (int i = 0; i < count; ++i) {
            subInto(reduceVector1, points[i].point, a);
            crossInto(reduceCross, ba, reduceVector1);
            float signedArea = b3Dot(normal, reduceCross);
            float score = b3AbsFloat(signedArea);
            if (bias * score >= bestScore) {
                bestScore = score;
                bestIndex = i;
                bestSignedArea = signedArea;
            }
        }
        if (bestIndex == -1) {
            return;
        }
        copyLocalPoint(manifold.points[2], points[bestIndex]);
        manifold.pointCount = 3;
        swapPoint = points[bestIndex];
        points[bestIndex] = points[count - 1];
        points[count - 1] = swapPoint;
        --count;
        b3Vec3 c = manifold.points[2].point;

        bestScore = tolSqr;
        bestIndex = -1;
        float sign = bestSignedArea < 0.0f ? -1.0f : 1.0f;
        for (int i = 0; i < count; ++i) {
            b3Vec3 p = points[i].point;
            subInto(reduceVector1, p, a);
            crossInto(reduceCross, reduceVector1, ba);
            float u1 = sign * b3Dot(normal, reduceCross);
            subInto(reduceVector1, p, b);
            subInto(reduceVector2, c, b);
            crossInto(reduceCross, reduceVector1, reduceVector2);
            float u2 = sign * b3Dot(normal, reduceCross);
            subInto(reduceVector1, p, c);
            subInto(reduceVector2, a, c);
            crossInto(reduceCross, reduceVector1, reduceVector2);
            float u3 = sign * b3Dot(normal, reduceCross);
            float score = b3MaxFloat(u1, b3MaxFloat(u2, u3));
            if (bias * score > bestScore) {
                bestScore = score;
                bestIndex = i;
            }
        }
        if (bestIndex != -1) {
            copyLocalPoint(manifold.points[manifold.pointCount++], points[bestIndex]);
        }
    }

    private static boolean buildFaceAContact(b3LocalManifold manifold, int capacity,
            b3HullData hullA, b3HullData hullB, b3Transform transformBtoA,
            FaceQuery query, b3SATCache cache) {
        int refFace = query.faceIndex;
        b3Plane refPlane = hullA.planes[refFace];
        FaceContactScratch scratch = FACE_CONTACT_SCRATCH.get();
        b3Vec3 refNormalInB = scratch.rotatedDirection;
        invRotateInto(refNormalInB, transformBtoA.q, refPlane.normal);
        int incidentFace = findIncidentFace(hullB, refNormalInB, query.vertexIndex);
        ClipVertex[] buffer1 = scratch.buffer1;
        ClipVertex[] buffer2 = scratch.buffer2;
        int pointCount = buildPolygon(buffer1, transformBtoA, hullB, incidentFace, refPlane);
        ClipVertex[] input = buffer1;
        ClipVertex[] output = buffer2;
        int edgeIndex = hullA.faces[refFace].edge;
        int start = edgeIndex;
        do {
            b3HullHalfEdge edge = hullA.edges[edgeIndex];
            int nextEdgeIndex = edge.next;
            b3HullHalfEdge next = hullA.edges[nextEdgeIndex];
            b3Vec3 vertex1 = hullA.points[edge.origin];
            b3Vec3 vertex2 = hullA.points[next.origin];
            b3Vec3 tangent = b3Normalize(b3Sub(vertex2, vertex1));
            b3Vec3 binormal = b3Cross(tangent, refPlane.normal);
            pointCount = clipPolygon(output, input, pointCount,
                    b3MakePlaneFromNormalAndPoint(binormal, vertex1), edgeIndex, refPlane);
            ClipVertex[] swap = input;
            input = output;
            output = swap;
            if (pointCount < 3) {
                cache.clear();
                return false;
            }
            edgeIndex = nextEdgeIndex;
        } while (edgeIndex != start);

        pointCount = b3MinInt(pointCount, MAX_CLIP_POINTS);
        b3LocalManifoldPoint[] points = scratch.points;
        float minSeparation = Float.MAX_VALUE;
        manifold.normal.set(refPlane.normal);
        for (int i = 0; i < pointCount; ++i) {
            ClipVertex clipPoint = input[i];
            b3LocalManifoldPoint point = points[i];
            float scale = 0.5f * clipPoint.separation;
            point.point.set(
                    clipPoint.position.x - scale * refPlane.normal.x,
                    clipPoint.position.y - scale * refPlane.normal.y,
                    clipPoint.position.z - scale * refPlane.normal.z);
            point.separation = clipPoint.separation;
            copyPair(point.pair, clipPoint.pair);
            point.triangleIndex = 0;
            minSeparation = b3MinFloat(minSeparation, clipPoint.separation);
        }
        if (minSeparation >= 4.0f * B3_LINEAR_SLOP()) {
            cache.clear();
            return false;
        }
        reduceManifoldPoints(manifold, capacity, points, pointCount);
        cache.separation = minSeparation;
        cache.type = b3_faceAxisA;
        cache.indexA = query.faceIndex;
        cache.indexB = query.vertexIndex;
        return true;
    }

    private static boolean buildFaceBContact(b3LocalManifold manifold, int capacity,
            b3HullData hullA, b3HullData hullB, b3Transform transformBtoA,
            FaceQuery query, b3SATCache cache) {
        b3Transform transformAtoB = b3InvertTransform(transformBtoA);
        if (!buildFaceAContact(manifold, capacity, hullB, hullA, transformAtoB, query, cache)) {
            return false;
        }
        b3Matrix3 matrix = b3MakeMatrixFromQuat(transformBtoA.q);
        b3Vec3 normal = manifold.normal;
        normal.set(
                -(matrix.cx.x * normal.x + matrix.cy.x * normal.y + matrix.cz.x * normal.z),
                -(matrix.cx.y * normal.x + matrix.cy.y * normal.y + matrix.cz.y * normal.z),
                -(matrix.cx.z * normal.x + matrix.cy.z * normal.y + matrix.cz.z * normal.z));
        cache.type = b3_faceAxisB;
        cache.indexA = query.vertexIndex;
        cache.indexB = query.faceIndex;
        for (int i = 0; i < manifold.pointCount; ++i) {
            b3LocalManifoldPoint point = manifold.points[i];
            float x = point.point.x;
            float y = point.point.y;
            float z = point.point.z;
            point.point.set(
                    matrix.cx.x * x + matrix.cy.x * y + matrix.cz.x * z + transformBtoA.p.x,
                    matrix.cx.y * x + matrix.cy.y * y + matrix.cz.y * z + transformBtoA.p.y,
                    matrix.cx.z * x + matrix.cy.z * y + matrix.cz.z * z + transformBtoA.p.z);
            int owner1 = point.pair.owner1;
            int index1 = point.pair.index1;
            point.pair.owner1 = point.pair.owner2 == b3_featureShapeA ? b3_featureShapeB : b3_featureShapeA;
            point.pair.index1 = point.pair.index2;
            point.pair.owner2 = owner1 == b3_featureShapeA ? b3_featureShapeB : b3_featureShapeA;
            point.pair.index2 = index1;
        }
        return true;
    }

    private static boolean buildEdgeContact(b3LocalManifold manifold, b3HullData hullA, b3HullData hullB,
            b3Transform transformBtoA, EdgeQuery query, b3SATCache cache) {
        b3HullHalfEdge edgeA = hullA.edges[query.indexA];
        b3HullHalfEdge twinA = hullA.edges[edgeA.twin];
        b3Vec3 pA = hullA.points[edgeA.origin];
        b3Vec3 qA = hullA.points[twinA.origin];
        b3Vec3 eA = b3Sub(qA, pA);
        b3HullHalfEdge edgeB = hullB.edges[query.indexB];
        b3HullHalfEdge twinB = hullB.edges[edgeB.twin];
        b3Vec3 pB = b3TransformPoint(transformBtoA, hullB.points[edgeB.origin]);
        b3Vec3 qB = b3TransformPoint(transformBtoA, hullB.points[twinB.origin]);
        b3Vec3 eB = b3Sub(qB, pB);
        b3Vec3 normal = query.normal;
        b3SegmentDistanceResult result = b3LineDistance(pA, eA, pB, eB);
        if (!withinSegments(result)) {
            cache.clear();
            return false;
        }
        float separation = b3Dot(normal, b3Sub(result.point2, result.point1));
        manifold.normal.set(normal);
        manifold.pointCount = 1;
        manifold.points[0].point.set(0.5f * (result.point1.x + result.point2.x),
                0.5f * (result.point1.y + result.point2.y), 0.5f * (result.point1.z + result.point2.z));
        manifold.points[0].separation = separation;
        manifold.points[0].pair = b3MakeFeaturePair(b3_featureShapeA, query.indexA, b3_featureShapeB,
                query.indexB);
        cache.separation = separation;
        cache.type = b3_edgePairAxis;
        cache.indexA = query.indexA;
        cache.indexB = query.indexB;
        return true;
    }

    private static void collideHullsLegacy(b3LocalManifold manifold, int capacity, b3HullData hullA,
            b3HullData hullB,
            b3Transform transformBtoA, b3SATCache cache) {
        manifold.pointCount = 0;
        if (capacity < 4) {
            return;
        }
        float speculativeDistance = 4.0f * B3_LINEAR_SLOP();
        float linearSlop = B3_LINEAR_SLOP();
        switch (cache.type) {
            case b3_invalidAxis:
                cache.clear();
                break;
            case b3_faceAxisA: {
                b3Plane plane = hullA.planes[cache.indexA];
                b3Vec3 direction = FACE_CONTACT_SCRATCH.get().rotatedDirection;
                invRotateInto(direction, transformBtoA.q, plane.normal);
                direction.set(-direction.x, -direction.y, -direction.z);
                int vertexIndex = b3FindHullSupportVertex(hullB, direction);
                float separation = b3PlaneSeparation(plane,
                        b3TransformPoint(transformBtoA, hullB.points[vertexIndex]));
                if (separation >= speculativeDistance) {
                    return;
                }
                FaceQuery query = new FaceQuery();
                query.faceIndex = cache.indexA;
                query.vertexIndex = vertexIndex;
                b3SATCache localCache = new b3SATCache();
                if (buildFaceAContact(manifold, capacity, hullA, hullB, transformBtoA, query, localCache)
                        && b3AbsFloat(cache.separation - localCache.separation) < linearSlop) {
                    return;
                }
                break;
            }
            case b3_faceAxisB: {
                b3Plane plane = hullB.planes[cache.indexB];
                b3Vec3 direction = b3Neg(b3RotateVector(transformBtoA.q, plane.normal));
                int vertexIndex = b3FindHullSupportVertex(hullA, direction);
                float separation = b3PlaneSeparation(plane,
                        b3InvTransformPoint(transformBtoA, hullA.points[vertexIndex]));
                if (separation >= speculativeDistance) {
                    return;
                }
                FaceQuery query = new FaceQuery();
                query.faceIndex = cache.indexB;
                query.vertexIndex = vertexIndex;
                b3SATCache localCache = new b3SATCache();
                if (buildFaceBContact(manifold, capacity, hullA, hullB, transformBtoA, query, localCache)
                        && b3AbsFloat(cache.separation - localCache.separation) < linearSlop) {
                    return;
                }
                break;
            }
            case b3_edgePairAxis: {
                int indexA = cache.indexA;
                b3HullHalfEdge edgeA = hullA.edges[indexA];
                b3HullHalfEdge twinA = hullA.edges[indexA + 1];
                b3Vec3 pA = hullA.points[edgeA.origin];
                b3Vec3 qA = hullA.points[twinA.origin];
                b3Vec3 eA = b3Sub(qA, pA);
                b3Vec3 uA = hullA.planes[edgeA.face].normal;
                b3Vec3 vA = hullA.planes[twinA.face].normal;
                int indexB = cache.indexB;
                b3HullHalfEdge edgeB = hullB.edges[indexB];
                b3HullHalfEdge twinB = hullB.edges[indexB + 1];
                b3Vec3 pB = b3TransformPoint(transformBtoA, hullB.points[edgeB.origin]);
                b3Vec3 qB = b3TransformPoint(transformBtoA, hullB.points[twinB.origin]);
                b3Vec3 eB = b3Sub(qB, pB);
                b3Vec3 uB = b3RotateVector(transformBtoA.q, hullB.planes[edgeB.face].normal);
                b3Vec3 vB = b3RotateVector(transformBtoA.q, hullB.planes[twinB.face].normal);
                float cba = b3Dot(uB, eA);
                float dba = b3Dot(vB, eA);
                float adc = -b3Dot(uA, eB);
                float bdc = -b3Dot(vA, eB);
                if (cba * dba < 0.0f && adc * bdc < 0.0f && cba * bdc > 0.0f) {
                    float squaredTolerance = B3_PARALLEL_EDGE_TOL * B3_PARALLEL_EDGE_TOL;
                    if (b3MaxFloat(cba * cba, dba * dba) >= squaredTolerance * b3LengthSquared(eA)) {
                        float t = cba / (cba - dba);
                        b3Vec3 axis = b3Normalize(b3Lerp(uB, vB, t));
                        float separation = b3Dot(axis, b3Sub(qA, qB));
                        if (separation > speculativeDistance) {
                            return;
                        }
                        EdgeQuery query = new EdgeQuery();
                        query.normal = b3Neg(axis);
                        query.indexA = cache.indexA;
                        query.indexB = cache.indexB;
                        b3SATCache localCache = new b3SATCache();
                        if (buildEdgeContact(manifold, hullA, hullB, transformBtoA, query, localCache)
                                && b3AbsFloat(cache.separation - localCache.separation) < linearSlop) {
                            return;
                        }
                    }
                }
                break;
            }
            case b3_manualFaceAxisA: {
                FaceQuery query = queryFaceDirections(hullA, hullB, transformBtoA);
                buildFaceAContact(manifold, capacity, hullA, hullB, transformBtoA, query, cache);
                return;
            }
            case b3_manualFaceAxisB: {
                FaceQuery query = queryFaceDirections(hullB, hullA, b3InvertTransform(transformBtoA));
                buildFaceBContact(manifold, capacity, hullA, hullB, transformBtoA, query, cache);
                return;
            }
            case b3_manualEdgePairAxis: {
                EdgeQuery query = queryEdgeDirections(hullA, hullB, transformBtoA);
                if (query.indexA != -1) {
                    buildEdgeContact(manifold, hullA, hullB, transformBtoA, query, cache);
                }
                return;
            }
            default:
                throw new IllegalArgumentException("invalid SAT cache type");
        }

        manifold.pointCount = 0;
        cache.clear();
        FaceQuery faceQueryA = queryFaceDirections(hullA, hullB, transformBtoA);
        if (faceQueryA.separation > speculativeDistance) {
            cache.separation = faceQueryA.separation;
            cache.type = b3_faceAxisA;
            cache.indexA = faceQueryA.faceIndex;
            cache.indexB = faceQueryA.vertexIndex;
            return;
        }
        FaceQuery faceQueryB = queryFaceDirections(hullB, hullA, b3InvertTransform(transformBtoA));
        if (faceQueryB.separation > speculativeDistance) {
            cache.separation = faceQueryB.separation;
            cache.type = b3_faceAxisB;
            cache.indexA = faceQueryB.vertexIndex;
            cache.indexB = faceQueryB.faceIndex;
            return;
        }
        EdgeQuery edgeQuery = queryEdgeDirections(hullA, hullB, transformBtoA);
        if (edgeQuery.separation > speculativeDistance) {
            cache.separation = edgeQuery.separation;
            cache.type = b3_edgePairAxis;
            cache.indexA = edgeQuery.indexA;
            cache.indexB = edgeQuery.indexB;
            return;
        }
        if (faceQueryB.separation > faceQueryA.separation + 0.5f * linearSlop) {
            buildFaceBContact(manifold, capacity, hullA, hullB, transformBtoA, faceQueryB, cache);
        } else {
            buildFaceAContact(manifold, capacity, hullA, hullB, transformBtoA, faceQueryA, cache);
        }
        if (edgeQuery.indexA == -1) {
            return;
        }
        float clippedFaceSeparation = cache.separation;
        if (manifold.pointCount == 0
                || edgeQuery.separation > 0.90f * clippedFaceSeparation + 0.5f * linearSlop) {
            b3LocalManifold edgeManifold = new b3LocalManifold(1);
            buildEdgeContact(edgeManifold, hullA, hullB, transformBtoA, edgeQuery, cache);
            if (edgeManifold.pointCount == 1) {
                manifold.normal = edgeManifold.normal.copy();
                manifold.triangleNormal = edgeManifold.triangleNormal.copy();
                manifold.pointCount = 1;
                manifold.triangleIndex = edgeManifold.triangleIndex;
                manifold.i1 = edgeManifold.i1;
                manifold.i2 = edgeManifold.i2;
                manifold.i3 = edgeManifold.i3;
                manifold.squaredDistance = edgeManifold.squaredDistance;
                manifold.feature = edgeManifold.feature;
                manifold.triangleFlags = edgeManifold.triangleFlags;
                manifold.points[0] = new b3LocalManifoldPoint(edgeManifold.points[0]);
            }
        }
    }

    static void collideHulls(b3LocalManifold manifold, int capacity, b3HullData hullA, b3HullData hullB,
            b3Transform transform, b3SATCache cache) {
        if (hullA.version == B3HullFormat.VERSION || hullB.version == B3HullFormat.VERSION) {
            collideCurrentHulls(manifold, capacity, hullA, hullB, transform, cache);
        } else {
            collideHullsLegacy(manifold, capacity, hullA, hullB, transform, cache);
        }
    }

    static void collideCurrentHulls(b3LocalManifold manifold, int capacity, b3HullData hullA,
            b3HullData hullB,
            b3Transform transformBtoA, b3SATCache cache) {
        manifold.pointCount = 0;
        if (capacity < 4) {
            return;
        }
        FaceContactScratch scratch = FACE_CONTACT_SCRATCH.get();
        float speculativeDistance = 4.0f * B3_LINEAR_SLOP();
        float linearSlop = B3_LINEAR_SLOP();
        cache.hit = 0;
        switch (cache.type) {
            case b3_invalidAxis:
                cache.clear();
                break;
            case b3_faceAxisA: {
                b3Plane plane = hullA.planes[cache.indexA];
                b3Vec3 direction = FACE_CONTACT_SCRATCH.get().rotatedDirection;
                invRotateInto(direction, transformBtoA.q, plane.normal);
                direction.set(-direction.x, -direction.y, -direction.z);
                int vertexIndex = b3FindHullSupportVertex(hullB, direction);
                float separation = b3PlaneSeparation(plane,
                        b3TransformPoint(transformBtoA, hullB.points[vertexIndex]));
                if (separation >= speculativeDistance) {
                    cache.hit = 1;
                    return;
                }
                FaceQuery query = scratch.faceAQuery;
                query.faceIndex = cache.indexA;
                query.vertexIndex = vertexIndex;
                b3SATCache localCache = scratch.temporaryCache;
                localCache.clear();
                if (buildFaceAContact(manifold, capacity, hullA, hullB, transformBtoA, query, localCache)
                        && b3AbsFloat(cache.separation - localCache.separation) < linearSlop) {
                    cache.hit = 1;
                    return;
                }
                break;
            }
            case b3_faceAxisB: {
                b3Plane plane = hullB.planes[cache.indexB];
                b3Vec3 direction = b3Neg(b3RotateVector(transformBtoA.q, plane.normal));
                int vertexIndex = b3FindHullSupportVertex(hullA, direction);
                float separation = b3PlaneSeparation(plane,
                        b3InvTransformPoint(transformBtoA, hullA.points[vertexIndex]));
                if (separation >= speculativeDistance) {
                    cache.hit = 1;
                    return;
                }
                FaceQuery query = scratch.faceBQuery;
                query.faceIndex = cache.indexB;
                query.vertexIndex = vertexIndex;
                b3SATCache localCache = scratch.temporaryCache;
                localCache.clear();
                if (buildFaceBContact(manifold, capacity, hullA, hullB, transformBtoA, query, localCache)
                        && b3AbsFloat(cache.separation - localCache.separation) < linearSlop) {
                    cache.hit = 1;
                    return;
                }
                break;
            }
            case b3_edgePairAxis: {
                int indexA = cache.indexA;
                b3HullHalfEdge edgeA = hullA.edges[indexA];
                b3HullHalfEdge twinA = hullA.edges[indexA + 1];
                b3Vec3 pA = hullA.points[edgeA.origin];
                b3Vec3 qA = hullA.points[twinA.origin];
                b3Vec3 eA = b3Sub(qA, pA);
                b3Vec3 uA = hullA.planes[edgeA.face].normal;
                b3Vec3 vA = hullA.planes[twinA.face].normal;
                int indexB = cache.indexB;
                b3HullHalfEdge edgeB = hullB.edges[indexB];
                b3HullHalfEdge twinB = hullB.edges[indexB + 1];
                b3Vec3 pB = b3TransformPoint(transformBtoA, hullB.points[edgeB.origin]);
                b3Vec3 qB = b3TransformPoint(transformBtoA, hullB.points[twinB.origin]);
                b3Vec3 eB = b3Sub(qB, pB);
                b3Vec3 uB = b3RotateVector(transformBtoA.q, hullB.planes[edgeB.face].normal);
                b3Vec3 vB = b3RotateVector(transformBtoA.q, hullB.planes[twinB.face].normal);
                float cba = b3Dot(uB, eA);
                float dba = b3Dot(vB, eA);
                float adc = -b3Dot(uA, eB);
                float bdc = -b3Dot(vA, eB);
                if (cba * dba < 0.0f && adc * bdc < 0.0f && cba * bdc > 0.0f) {
                    float squaredTolerance = B3_PARALLEL_EDGE_TOL * B3_PARALLEL_EDGE_TOL;
                    if (b3MaxFloat(cba * cba, dba * dba) >= squaredTolerance * b3LengthSquared(eA)) {
                        float t = cba / (cba - dba);
                        b3Vec3 axis = b3Normalize(b3Lerp(uB, vB, t));
                        float separation = b3Dot(axis, b3Sub(qA, qB));
                        if (separation > speculativeDistance) {
                            cache.hit = 1;
                            return;
                        }
                        EdgeQuery query = scratch.edgeQuery;
                        query.normal.set(-axis.x, -axis.y, -axis.z);
                        query.indexA = cache.indexA;
                        query.indexB = cache.indexB;
                        b3SATCache localCache = scratch.temporaryCache;
                        localCache.clear();
                        if (buildEdgeContact(manifold, hullA, hullB, transformBtoA, query, localCache)
                                && b3AbsFloat(cache.separation - localCache.separation) < linearSlop) {
                            cache.hit = 1;
                            return;
                        }
                    }
                }
                break;
            }
            case b3_manualFaceAxisA: {
                B3HullSAT.Query axes = scratch.axes;
                B3HullSAT.compute(axes, hullA, hullB, transformBtoA, false);
                buildFaceAContact(manifold, capacity, hullA, hullB, transformBtoA,
                        faceQuery(axes.faceA, false), cache);
                return;
            }
            case b3_manualFaceAxisB: {
                B3HullSAT.Query axes = scratch.axes;
                B3HullSAT.compute(axes, hullA, hullB, transformBtoA, false);
                buildFaceBContact(manifold, capacity, hullA, hullB, transformBtoA,
                        faceQuery(axes.faceB, true), cache);
                return;
            }
            case b3_manualEdgePairAxis: {
                B3HullSAT.Query axes = scratch.axes;
                B3HullSAT.compute(axes, hullA, hullB, transformBtoA, false);
                if (axes.edge.indexA != B3_NULL_INDEX) {
                    buildEdgeContact(manifold, hullA, hullB, transformBtoA, edgeQuery(axes.edge), cache);
                }
                return;
            }
            default:
                throw new IllegalArgumentException("invalid SAT cache type");
        }
        manifold.pointCount = 0;
        cache.clear();
        B3HullSAT.Query axes = scratch.axes;
        B3HullSAT.compute(axes, hullA, hullB, transformBtoA, true);
        if (axes.separatedFeature != b3_invalidAxis) {
            B3HullSAT.Axis axis = axes.separatedFeature == b3_faceAxisA ? axes.faceA
                    : axes.separatedFeature == b3_faceAxisB ? axes.faceB : axes.edge;
            cache.type = axes.separatedFeature;
            cache.separation = axis.separation;
            cache.indexA = axis.indexA;
            cache.indexB = axis.indexB;
            return;
        }
        if (axes.faceA.separation > axes.faceB.separation) {
            buildFaceAContact(manifold, capacity, hullA, hullB, transformBtoA, faceQuery(axes.faceA, false),
                    cache);
        } else {
            buildFaceBContact(manifold, capacity, hullA, hullB, transformBtoA, faceQuery(axes.faceB, true),
                    cache);
        }
        if (axes.edge.indexA == B3_NULL_INDEX) {
            return;
        }
        float faceSeparation = b3MaxFloat(axes.faceA.separation, axes.faceB.separation);
        if ((manifold.pointCount == 0 && axes.edge.separation > faceSeparation)
                || axes.edge.separation > cache.separation + linearSlop) {
            b3LocalManifold edgeManifold = scratch.edgeManifold;
            edgeManifold.pointCount = 0;
            b3SATCache edgeCache = scratch.edgeCache;
            edgeCache.clear();
            buildEdgeContact(edgeManifold, hullA, hullB, transformBtoA, edgeQuery(axes.edge), edgeCache);
            if (edgeManifold.pointCount == 1) {
                manifold.normal.set(edgeManifold.normal);
                manifold.triangleNormal.set(edgeManifold.triangleNormal);
                manifold.pointCount = 1;
                manifold.triangleIndex = edgeManifold.triangleIndex;
                manifold.i1 = edgeManifold.i1;
                manifold.i2 = edgeManifold.i2;
                manifold.i3 = edgeManifold.i3;
                manifold.squaredDistance = edgeManifold.squaredDistance;
                manifold.feature = edgeManifold.feature;
                manifold.triangleFlags = edgeManifold.triangleFlags;
                copyLocalPoint(manifold.points[0], edgeManifold.points[0]);
                cache.separation = edgeCache.separation;
                cache.type = edgeCache.type;
                cache.indexA = edgeCache.indexA;
                cache.indexB = edgeCache.indexB;
                cache.hit = edgeCache.hit;
            }
        }
    }

    private static FaceQuery faceQuery(B3HullSAT.Axis axis, boolean flipped) {
        FaceContactScratch scratch = FACE_CONTACT_SCRATCH.get();
        FaceQuery query = flipped ? scratch.faceBQuery : scratch.faceAQuery;
        query.faceIndex = flipped ? axis.indexB : axis.indexA;
        query.vertexIndex = flipped ? axis.indexA : axis.indexB;
        query.separation = axis.separation;
        return query;
    }

    private static EdgeQuery edgeQuery(B3HullSAT.Axis axis) {
        EdgeQuery query = FACE_CONTACT_SCRATCH.get().edgeQuery;
        query.indexA = axis.indexA;
        query.indexB = axis.indexB;
        query.separation = axis.separation;
        query.normal.set(axis.normal);
        return query;
    }

}
