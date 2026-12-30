package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_HULL_LIMIT;
import static org.ngengine.box3d4j.B3.B3_HULL_VERSION;
import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_MAX_HULL_EDGES;
import static org.ngengine.box3d4j.B3.B3_MAX_HULL_FACES;
import static org.ngengine.box3d4j.B3.B3_MAX_HULL_VERTICES;
import static org.ngengine.box3d4j.B3.b3Abs;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3ClampInt;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DistanceSquared;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3IsValidHull;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakePlaneFromNormalAndPoint;
import static org.ngengine.box3d4j.B3.b3Max;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3Min;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3PlaneSeparation;
import static org.ngengine.box3d4j.B3.b3ScalarTripleProduct;
import static org.ngengine.box3d4j.B3.b3Sub;

import java.util.ArrayList;
import java.util.List;

/**
 * Direct Java translation of the upstream QuickHull builder in hull.c.
 */
final class B3Hull {
    private static final int VISIBLE = 0;
    private static final int DELETE = 1;
    private static final float SQRT3 = 1.732050808f;

    private B3Hull() {
    }

    private static final class Node {
        Node prev;
        Node next;
        Object owner;

        Node() {
        }

        Node(Object owner) {
            this.owner = owner;
        }
    }

    private static final class Vertex {
        final Node link = new Node(this);
        Face conflictFace;
        b3Vec3 position;
        int finalIndex = -1;
        boolean reachable;

        Vertex(b3Vec3 position) {
            this.position = position.copy();
        }
    }

    private static final class Edge {
        Edge prev;
        Edge next;
        Vertex origin;
        Face face;
        Edge twin;
        int finalIndex = -1;
    }

    private static final class Face {
        final Node link = new Node(this);
        Edge edge;
        int mark;
        float area;
        b3Plane plane;
        b3Vec3 centroid;
        float maxConflictDistance;
        final Node conflictHead = new Node();
        Vertex maxConflict;
        int finalIndex = -1;
        boolean flipped;
    }

    private static final class HorizonFrame {
        Face face;
        Edge startEdge;
        Edge edge;
        boolean started;
    }

    private static final class Builder {
        float tolerance;
        float minRadius;
        float minOutside;
        b3Vec3 interiorPoint = new b3Vec3();
        final Node orphanedHead = new Node();
        final Node vertexHead = new Node();
        final Node faceHead = new Node();
        final List<Vertex> allVertices = new ArrayList<>();
        final List<Edge> horizon = new ArrayList<>();
        final List<Face> cone = new ArrayList<>();
        final List<Face> mergedFaces = new ArrayList<>();
        boolean failed;
        int finalVertexCount;
        int finalHalfEdgeCount;
        int finalFaceCount;

        Builder() {
            init(orphanedHead);
            init(vertexHead);
            init(faceHead);
        }
    }

    static b3HullData createHull(b3Vec3[] points, int pointCount, int maxVertexCount) {
        if (points == null || pointCount < 4 || pointCount > points.length) {
            return null;
        }
        b3Vec3 origin = points[0].copy();
        int clampedMaxCount = b3ClampInt(maxVertexCount, 4, B3_HULL_LIMIT);
        b3Vec3[] shifted = b3Vec3.array(pointCount);
        Builder builder = new Builder();
        if (!construct(builder, points, pointCount, clampedMaxCount, origin, shifted)) {
            return null;
        }
        if (builder.finalVertexCount > B3_MAX_HULL_VERTICES || builder.finalFaceCount > B3_MAX_HULL_FACES
                || builder.finalHalfEdgeCount > 2 * B3_MAX_HULL_EDGES) {
            return null;
        }
        return emit(builder);
    }

    private static void init(Node head) {
        head.prev = head;
        head.next = head;
    }

    private static boolean contains(Node node) {
        return node.prev != null && node.next != null;
    }

    private static void insert(Node node, Node where) {
        node.prev = where.prev;
        node.next = where;
        node.prev.next = node;
        node.next.prev = node;
    }

    private static void remove(Node node) {
        node.prev.next = node.next;
        node.next.prev = node.prev;
        node.prev = null;
        node.next = null;
    }

    // This intentionally mirrors upstream's current b3QHList_PushBack implementation.
    private static void pushBack(Node head, Node node) {
        insert(node, head.prev);
    }

    private static Vertex newVertex(Builder b, b3Vec3 position) {
        Vertex vertex = new Vertex(position);
        b.allVertices.add(vertex);
        return vertex;
    }

    private static Face newFace(Builder b, Vertex v1, Vertex v2, Vertex v3) {
        Face face = new Face();
        init(face.conflictHead);
        Edge edge1 = new Edge();
        Edge edge2 = new Edge();
        Edge edge3 = new Edge();
        b3Vec3 p1 = v1.position;
        b3Vec3 p2 = v2.position;
        b3Vec3 p3 = v3.position;
        b3Vec3 normal = b3Cross(b3Sub(p2, p1), b3Sub(p3, p1));
        float length = b3Length(normal);
        normal = length > 0.0f ? b3MulSV(1.0f / length, normal) : new b3Vec3();
        face.edge = edge1;
        face.mark = VISIBLE;
        face.area = 0.5f * length;
        face.centroid = b3MulSV(1.0f / 3.0f, b3Add(v1.position, b3Add(v2.position, v3.position)));
        face.plane = new b3Plane(normal, b3Dot(normal, p1));
        face.flipped = b3PlaneSeparation(face.plane, b.interiorPoint) > 0.0f;

        edge1.prev = edge3;
        edge1.next = edge2;
        edge1.origin = v1;
        edge1.face = face;
        edge2.prev = edge1;
        edge2.next = edge3;
        edge2.origin = v2;
        edge2.face = face;
        edge3.prev = edge2;
        edge3.next = edge1;
        edge3.origin = v3;
        edge3.face = face;
        return face;
    }

    private static void retireFace(Face face) {
        if (contains(face.link)) {
            remove(face.link);
        }
        face.edge = null;
    }

    private static void findFarthestCardinal(int[] output, float tolerance, int vertexCount,
            b3Vec3[] points) {
        b3Vec3 v0 = points[0];
        b3Vec3[] minPt = { v0, v0, v0 };
        b3Vec3[] maxPt = { v0, v0, v0 };
        int[] minIndex = { 0, 0, 0 };
        int[] maxIndex = { 0, 0, 0 };
        for (int i = 1; i < vertexCount; ++i) {
            b3Vec3 v = points[i];
            if (v.x < minPt[0].x) {
                minPt[0] = v;
                minIndex[0] = i;
            } else if (v.x > maxPt[0].x) {
                maxPt[0] = v;
                maxIndex[0] = i;
            }
            if (v.y < minPt[1].y) {
                minPt[1] = v;
                minIndex[1] = i;
            } else if (v.y > maxPt[1].y) {
                maxPt[1] = v;
                maxIndex[1] = i;
            }
            if (v.z < minPt[2].z) {
                minPt[2] = v;
                minIndex[2] = i;
            } else if (v.z > maxPt[2].z) {
                maxPt[2] = v;
                maxIndex[2] = i;
            }
        }
        float[] distances = { maxPt[0].x - minPt[0].x, maxPt[1].y - minPt[1].y, maxPt[2].z - minPt[2].z };
        int axis = distances[0] < distances[1] ? (distances[1] < distances[2] ? 2 : 1)
                : (distances[0] < distances[2] ? 2 : 0);
        output[0] = -1;
        output[1] = -1;
        if (distances[axis] > 2.0f * tolerance) {
            output[0] = minIndex[axis];
            output[1] = maxIndex[axis];
        }
    }

    private static int findFarthestFromLine(int index1, int index2, float tolerance, int count,
            b3Vec3[] points) {
        b3Vec3 a = points[index1];
        b3Vec3 ab = b3Sub(points[index2], a);
        float invAbLengthSqr = 1.0f / b3Dot(ab, ab);
        float maxDistanceSqr = 4.0f * tolerance * tolerance;
        int maxIndex = -1;
        for (int i = 0; i < count; ++i) {
            if (i == index1 || i == index2) {
                continue;
            }
            b3Vec3 cross = b3Cross(b3Sub(points[i], a), ab);
            float distanceSqr = b3Dot(cross, cross) * invAbLengthSqr;
            if (distanceSqr > maxDistanceSqr) {
                maxDistanceSqr = distanceSqr;
                maxIndex = i;
            }
        }
        return maxIndex;
    }

    private static int findFarthestFromPlane(int i1, int i2, int i3, float tolerance, int count,
            b3Vec3[] points) {
        b3Vec3 normal = b3Normalize(b3Cross(b3Sub(points[i2], points[i1]), b3Sub(points[i3], points[i1])));
        b3Plane plane = b3MakePlaneFromNormalAndPoint(normal, points[i1]);
        float maxDistance = 2.0f * tolerance;
        int maxIndex = -1;
        for (int i = 0; i < count; ++i) {
            if (i == i1 || i == i2 || i == i3) {
                continue;
            }
            float distance = b3AbsFloat(b3PlaneSeparation(plane, points[i]));
            if (distance > maxDistance) {
                maxDistance = distance;
                maxIndex = i;
            }
        }
        return maxIndex;
    }

    private static int vertexCount(Face face) {
        int count = 0;
        Edge edge = face.edge;
        do {
            ++count;
            edge = edge.next;
        } while (edge != face.edge);
        return count;
    }

    private static void linkFace(Face face, int index, Edge twin) {
        Edge edge = face.edge;
        while (index-- > 0) {
            edge = edge.next;
        }
        edge.twin = twin;
        twin.twin = edge;
    }

    private static void linkFaces(Face face1, int index1, Face face2, int index2) {
        Edge edge1 = face1.edge;
        while (index1-- > 0) {
            edge1 = edge1.next;
        }
        Edge edge2 = face2.edge;
        while (index2-- > 0) {
            edge2 = edge2.next;
        }
        edge1.twin = edge2;
        edge2.twin = edge1;
    }

    private static boolean newellPlane(Face face) {
        int count = 0;
        b3Vec3 centroid = new b3Vec3();
        b3Vec3 normal = new b3Vec3();
        Edge edge = face.edge;
        b3Vec3 origin = edge.origin.position;
        do {
            Edge twin = edge.twin;
            b3Vec3 v1 = b3Sub(edge.origin.position, origin);
            b3Vec3 v2 = b3Sub(twin.origin.position, origin);
            ++count;
            centroid = b3Add(centroid, v1);
            normal.x += (v1.y - v2.y) * (v1.z + v2.z);
            normal.y += (v1.z - v2.z) * (v1.x + v2.x);
            normal.z += (v1.x - v2.x) * (v1.y + v2.y);
            edge = edge.next;
        } while (edge != face.edge);
        float length = b3Length(normal);
        if (count < 3 || !(length > 0.0f)) {
            return false;
        }
        centroid = b3MulSV(1.0f / (float) count, centroid);
        centroid = b3Add(centroid, origin);
        normal = b3MulSV(1.0f / length, normal);
        face.centroid = centroid;
        face.plane = b3MakePlaneFromNormalAndPoint(normal, centroid);
        face.area = 0.5f * length;
        return true;
    }

    private static void computeTolerance(Builder b, int count, b3Vec3[] points) {
        b3Vec3 lower = new b3Vec3(Float.MAX_VALUE, Float.MAX_VALUE, Float.MAX_VALUE);
        b3Vec3 upper = new b3Vec3(-Float.MAX_VALUE, -Float.MAX_VALUE, -Float.MAX_VALUE);
        for (int i = 0; i < count; ++i) {
            lower = b3Min(lower, points[i]);
            upper = b3Max(upper, points[i]);
        }
        b3Vec3 maxAbs = b3Max(b3Abs(lower), b3Abs(upper));
        float maxSum = maxAbs.x + maxAbs.y + maxAbs.z;
        float maxCoord = b3MaxFloat(maxAbs.x, b3MaxFloat(maxAbs.y, maxAbs.z));
        float maxDistance = b3MinFloat(SQRT3 * maxCoord, maxSum);
        b.tolerance = (3.0f * maxDistance * 1.01f + maxCoord) * Math.ulp(1.0f);
        b.minRadius = 4.0f * b.tolerance;
        b.minOutside = 2.0f * b.minRadius;
    }

    private static boolean buildInitialHull(Builder b, int pointCount, b3Vec3[] points) {
        int[] initial = new int[2];
        findFarthestCardinal(initial, b.tolerance, pointCount, points);
        int index1 = initial[0];
        int index2 = initial[1];
        if (index1 < 0 || index2 < 0) {
            return false;
        }
        int index3 = findFarthestFromLine(index1, index2, b.tolerance, pointCount, points);
        if (index3 < 0) {
            return false;
        }
        int index4 = findFarthestFromPlane(index1, index2, index3, b.tolerance, pointCount, points);
        if (index4 < 0) {
            return false;
        }
        b3Vec3 v1 = b3Sub(points[index1], points[index4]);
        b3Vec3 v2 = b3Sub(points[index2], points[index4]);
        b3Vec3 v3 = b3Sub(points[index3], points[index4]);
        if (b3ScalarTripleProduct(v1, v2, v3) < 0.0f) {
            int temp = index2;
            index2 = index3;
            index3 = temp;
        }
        b.interiorPoint = new b3Vec3();
        b.interiorPoint = b3Add(b.interiorPoint, points[index1]);
        b.interiorPoint = b3Add(b.interiorPoint, points[index2]);
        b.interiorPoint = b3Add(b.interiorPoint, points[index3]);
        b.interiorPoint = b3Add(b.interiorPoint, points[index4]);
        b.interiorPoint = b3MulSV(0.25f, b.interiorPoint);

        Vertex vertex1 = newVertex(b, points[index1]);
        pushBack(b.vertexHead, vertex1.link);
        Vertex vertex2 = newVertex(b, points[index2]);
        pushBack(b.vertexHead, vertex2.link);
        Vertex vertex3 = newVertex(b, points[index3]);
        pushBack(b.vertexHead, vertex3.link);
        Vertex vertex4 = newVertex(b, points[index4]);
        pushBack(b.vertexHead, vertex4.link);

        Face face1 = newFace(b, vertex1, vertex2, vertex3);
        pushBack(b.faceHead, face1.link);
        Face face2 = newFace(b, vertex4, vertex2, vertex1);
        pushBack(b.faceHead, face2.link);
        Face face3 = newFace(b, vertex4, vertex3, vertex2);
        pushBack(b.faceHead, face3.link);
        Face face4 = newFace(b, vertex4, vertex1, vertex3);
        pushBack(b.faceHead, face4.link);
        linkFaces(face1, 0, face2, 1);
        linkFaces(face1, 1, face3, 1);
        linkFaces(face1, 2, face4, 1);
        linkFaces(face2, 0, face3, 2);
        linkFaces(face3, 0, face4, 2);
        linkFaces(face4, 0, face2, 2);

        for (int index = 0; index < pointCount; ++index) {
            if (index == index1 || index == index2 || index == index3 || index == index4) {
                continue;
            }
            float maxDistance = b.minOutside;
            Face maxFace = null;
            for (Node node = b.faceHead.next; node != b.faceHead; node = node.next) {
                Face face = (Face) node.owner;
                float distance = b3PlaneSeparation(face.plane, points[index]);
                if (distance > maxDistance) {
                    maxDistance = distance;
                    maxFace = face;
                }
            }
            if (maxFace != null) {
                Vertex vertex = newVertex(b, points[index]);
                vertex.conflictFace = maxFace;
                pushBack(maxFace.conflictHead, vertex.link);
                if (maxDistance > maxFace.maxConflictDistance) {
                    maxFace.maxConflictDistance = maxDistance;
                    maxFace.maxConflict = vertex;
                }
            }
        }
        return true;
    }

    private static void recacheConflicts(Face face, float minOutside) {
        Vertex maxVertex = null;
        float maxDistance = minOutside;
        for (Node node = face.conflictHead.next; node != face.conflictHead; node = node.next) {
            Vertex vertex = (Vertex) node.owner;
            float distance = b3PlaneSeparation(face.plane, vertex.position);
            if (distance > maxDistance) {
                maxDistance = distance;
                maxVertex = vertex;
            }
        }
        face.maxConflict = maxVertex;
        face.maxConflictDistance = maxDistance;
    }

    private static Vertex nextConflictVertex(Builder b) {
        Vertex maxVertex = null;
        float maxDistance = b.minOutside;
        for (Node node = b.faceHead.next; node != b.faceHead; node = node.next) {
            Face face = (Face) node.owner;
            if (face.maxConflict != null && face.maxConflictDistance > maxDistance) {
                maxDistance = face.maxConflictDistance;
                maxVertex = face.maxConflict;
            }
        }
        return maxVertex;
    }

    private static void drainConflictList(Builder b, Face face) {
        Node node = face.conflictHead.next;
        while (node != face.conflictHead) {
            Vertex orphan = (Vertex) node.owner;
            node = node.next;
            orphan.conflictFace = null;
            remove(orphan.link);
            pushBack(b.orphanedHead, orphan.link);
        }
    }

    private static HorizonFrame enterHorizonFace(Builder b, Face face, Edge entryEdge) {
        face.mark = DELETE;
        drainConflictList(b, face);
        HorizonFrame frame = new HorizonFrame();
        frame.face = face;
        if (entryEdge != null) {
            frame.startEdge = entryEdge;
            frame.edge = entryEdge.next;
        } else {
            frame.startEdge = face.edge;
            frame.edge = face.edge;
        }
        return frame;
    }

    private static void buildHorizon(Builder b, Vertex apex, Face seed) {
        List<HorizonFrame> stack = new ArrayList<>();
        stack.add(enterHorizonFace(b, seed, null));
        while (!stack.isEmpty()) {
            HorizonFrame frame = stack.get(stack.size() - 1);
            if (frame.started && frame.edge == frame.startEdge) {
                stack.remove(stack.size() - 1);
                continue;
            }
            frame.started = true;
            Edge edge = frame.edge;
            Edge twin = edge.twin;
            frame.edge = edge.next;
            if (twin.face.mark != VISIBLE) {
                continue;
            }
            float distance = b3PlaneSeparation(twin.face.plane, apex.position);
            if (distance > b.minRadius) {
                stack.add(enterHorizonFace(b, twin.face, twin));
            } else {
                b.horizon.add(edge);
            }
        }
    }

    private static void buildCone(Builder b, Vertex apex) {
        for (Edge edge : b.horizon) {
            Face face = newFace(b, apex, edge.origin, edge.twin.origin);
            b.cone.add(face);
            linkFace(face, 1, edge.twin);
        }
        Face face1 = b.cone.get(b.cone.size() - 1);
        for (Face face2 : b.cone) {
            linkFaces(face1, 2, face2, 0);
            face1 = face2;
        }
    }

    private static void connectEdges(Builder b, Edge prev, Edge next) {
        if (prev.twin.face == next.twin.face) {
            if (next.face.edge == next) {
                next.face.edge = prev;
            }
            Edge twin;
            if (vertexCount(prev.twin.face) == 3) {
                Edge deadEdge2 = next.twin.prev;
                twin = deadEdge2.twin;
                if (twin.face == prev.face) {
                    b.failed = true;
                    return;
                }
                Face opposingFace = prev.twin.face;
                opposingFace.mark = DELETE;
                b.mergedFaces.add(opposingFace);
                prev.next = next.next;
                prev.next.prev = prev;
                prev.twin = twin;
                twin.twin = prev;
                remove(next.origin.link);
            } else {
                twin = next.twin;
                if (twin.face.edge == prev.twin) {
                    twin.face.edge = twin;
                }
                twin.next = prev.twin.next;
                twin.next.prev = twin;
                prev.next = next.next;
                prev.next.prev = prev;
                prev.twin = twin;
                twin.twin = prev;
                remove(next.origin.link);
            }
            if (!newellPlane(twin.face)) {
                b.failed = true;
                return;
            }
            recacheConflicts(twin.face, b.minOutside);
        } else {
            prev.next = next;
            next.prev = prev;
        }
    }

    private static void absorbFaces(Builder b, Face face) {
        for (Face merged : b.mergedFaces) {
            Node node = merged.conflictHead.next;
            while (node != merged.conflictHead) {
                Vertex vertex = (Vertex) node.owner;
                node = node.next;
                remove(vertex.link);
                float distance = b3PlaneSeparation(face.plane, vertex.position);
                if (distance > b.minOutside) {
                    pushBack(face.conflictHead, vertex.link);
                    vertex.conflictFace = face;
                    if (distance > face.maxConflictDistance) {
                        face.maxConflictDistance = distance;
                        face.maxConflict = vertex;
                    }
                } else {
                    pushBack(b.orphanedHead, vertex.link);
                    vertex.conflictFace = null;
                }
            }
            retireFace(merged);
        }
    }

    private static void connectFaces(Builder b, Edge edge) {
        Face face = edge.face;
        Edge twin = edge.twin;
        Edge edgePrev = edge.prev;
        Edge edgeNext = edge.next;
        Edge twinPrev = twin.prev;
        Edge twinNext = twin.next;
        while (edgePrev.twin.face == twin.face) {
            edgePrev = edgePrev.prev;
            if (edgePrev == edge) {
                b.failed = true;
                return;
            }
            twinNext = twinNext.next;
        }
        while (edgeNext.twin.face == twin.face) {
            edgeNext = edgeNext.next;
            if (edgeNext == edge) {
                b.failed = true;
                return;
            }
            twinPrev = twinPrev.prev;
        }
        if (twinNext == twinPrev && edgePrev.twin.face == twinNext.twin.face) {
            b.failed = true;
            return;
        }
        face.edge = edgePrev;
        b.mergedFaces.clear();
        b.mergedFaces.add(twin.face);
        twin.face.mark = DELETE;
        twin.face.edge = null;
        for (Edge absorbed = twinNext; absorbed != twinPrev.next; absorbed = absorbed.next) {
            absorbed.face = face;
        }
        connectEdges(b, edgePrev, twinNext);
        if (b.failed) {
            return;
        }
        connectEdges(b, twinPrev, edgeNext);
        if (b.failed || !newellPlane(face)) {
            b.failed = true;
            return;
        }
        recacheConflicts(face, b.minOutside);
        absorbFaces(b, face);
    }

    private static boolean isEdgeConvex(Edge edge, float tolerance) {
        return b3PlaneSeparation(edge.face.plane, edge.twin.face.centroid) < -tolerance;
    }

    private static boolean isEdgeConcave(Edge edge, float tolerance) {
        return b3PlaneSeparation(edge.face.plane, edge.twin.face.centroid) > tolerance;
    }

    private static boolean mergeConcave(Builder b, Face face) {
        Edge edge = face.edge;
        do {
            Edge twin = edge.twin;
            if (isEdgeConcave(edge, b.minRadius) || isEdgeConcave(twin, b.minRadius)) {
                connectFaces(b, edge);
                return !b.failed;
            }
            edge = edge.next;
        } while (edge != face.edge);
        return false;
    }

    private static boolean mergeCoplanar(Builder b, Face face) {
        Edge edge = face.edge;
        do {
            Edge twin = edge.twin;
            if (!isEdgeConvex(edge, b.minRadius) || !isEdgeConvex(twin, b.minRadius)) {
                connectFaces(b, edge);
                return !b.failed;
            }
            edge = edge.next;
        } while (edge != face.edge);
        return false;
    }

    private static void mergeFaces(Builder b) {
        for (Face face : b.cone) {
            if (face.mark == VISIBLE && face.flipped) {
                face.flipped = false;
                float bestArea = 0.0f;
                Edge bestEdge = null;
                Edge edge = face.edge;
                do {
                    float area = edge.twin.face.area;
                    if (area > bestArea) {
                        bestArea = area;
                        bestEdge = edge;
                    }
                    edge = edge.next;
                } while (edge != face.edge);
                if (bestEdge == null) {
                    b.failed = true;
                    return;
                }
                connectFaces(b, bestEdge);
                if (b.failed) {
                    return;
                }
            }
        }
        for (Face face : b.cone) {
            if (face.mark == VISIBLE) {
                while (mergeConcave(b, face)) {
                    // Merge until every edge is convex within tolerance.
                }
                if (b.failed) {
                    return;
                }
            }
        }
        for (Face face : b.cone) {
            if (face.mark == VISIBLE) {
                while (mergeCoplanar(b, face)) {
                    // Merge adjacent coplanar faces.
                }
                if (b.failed) {
                    return;
                }
            }
        }
    }

    private static void resolveVertices(Builder b) {
        Node node = b.orphanedHead.next;
        while (node != b.orphanedHead) {
            Vertex vertex = (Vertex) node.owner;
            node = node.next;
            remove(vertex.link);
            float maxDistance = b.minOutside;
            Face maxFace = null;
            for (Face face : b.cone) {
                if (face.mark == VISIBLE) {
                    float distance = b3PlaneSeparation(face.plane, vertex.position);
                    if (distance > maxDistance) {
                        maxDistance = distance;
                        maxFace = face;
                    }
                }
            }
            if (maxFace != null) {
                pushBack(maxFace.conflictHead, vertex.link);
                vertex.conflictFace = maxFace;
                if (maxDistance > maxFace.maxConflictDistance) {
                    maxFace.maxConflictDistance = maxDistance;
                    maxFace.maxConflict = vertex;
                }
            }
        }
    }

    private static void resolveFaces(Builder b) {
        Node node = b.faceHead.next;
        while (node != b.faceHead) {
            Face face = (Face) node.owner;
            node = node.next;
            if (face.mark == DELETE && contains(face.link)) {
                remove(face.link);
            }
        }
        for (Face face : b.cone) {
            if (face.mark != DELETE) {
                pushBack(b.faceHead, face.link);
            }
        }
    }

    private static void addVertexToHull(Builder b, Vertex vertex) {
        Face face = vertex.conflictFace;
        vertex.conflictFace = null;
        remove(vertex.link);
        pushBack(b.vertexHead, vertex.link);
        b.horizon.clear();
        buildHorizon(b, vertex, face);
        b.cone.clear();
        buildCone(b, vertex);
        mergeFaces(b);
        if (b.failed) {
            return;
        }
        resolveVertices(b);
        resolveFaces(b);
    }

    private static void cleanHull(Builder b, b3Vec3 origin) {
        int faceCount = 0;
        int halfEdgeCount = 0;
        for (Node faceNode = b.faceHead.next; faceNode != b.faceHead; faceNode = faceNode.next) {
            Face face = (Face) faceNode.owner;
            Edge edge = face.edge;
            do {
                edge.origin.reachable = true;
                edge = edge.next;
                ++halfEdgeCount;
            } while (edge != face.edge);
            face.plane.offset += b3Dot(face.plane.normal, origin);
            face.centroid = b3Add(face.centroid, origin);
            ++faceCount;
        }
        int vertexCount = 0;
        Node node = b.vertexHead.next;
        while (node != b.vertexHead) {
            Vertex vertex = (Vertex) node.owner;
            node = node.next;
            if (!vertex.reachable) {
                remove(vertex.link);
            } else {
                vertex.position = b3Add(vertex.position, origin);
                ++vertexCount;
            }
        }
        b.interiorPoint = b3Add(b.interiorPoint, origin);
        b.finalVertexCount = vertexCount;
        b.finalHalfEdgeCount = halfEdgeCount;
        b.finalFaceCount = faceCount;
    }

    private static boolean construct(Builder b, b3Vec3[] points, int pointCount, int maxVertexCount,
            b3Vec3 origin, b3Vec3[] shiftedPoints) {
        for (int i = 0; i < pointCount; ++i) {
            shiftedPoints[i] = b3Sub(points[i], origin);
        }
        computeTolerance(b, pointCount, shiftedPoints);
        if (!buildInitialHull(b, pointCount, shiftedPoints)) {
            return false;
        }
        int budget = b3ClampInt(maxVertexCount - 4, 0, B3_HULL_LIMIT - 4);
        Vertex vertex = nextConflictVertex(b);
        while (vertex != null && budget > 0) {
            addVertexToHull(b, vertex);
            if (b.failed) {
                return false;
            }
            vertex = nextConflictVertex(b);
            --budget;
        }
        if (isThin(b)) {
            return false;
        }
        cleanHull(b, origin);
        int v = b.finalVertexCount;
        int e = b.finalHalfEdgeCount / 2;
        int f = b.finalFaceCount;
        return v - e + f == 2 && f >= 4 && isConsistent(b);
    }

    // Test face widths before shifting the hull back into world coordinates.
    private static boolean isThin(Builder b) {
        b3Vec3 lower = ((Vertex) b.vertexHead.next.owner).position;
        b3Vec3 upper = lower;
        for (Node node = b.vertexHead.next; node != b.vertexHead; node = node.next) {
            b3Vec3 point = ((Vertex) node.owner).position;
            lower = b3Min(lower, point);
            upper = b3Max(upper, point);
        }
        b3Vec3 extent = b3Sub(upper, lower);
        float maxExtent = b3MaxFloat(extent.x, b3MaxFloat(extent.y, extent.z));
        float minWidth = b3MaxFloat(0.001f * maxExtent, B3_LINEAR_SLOP());
        for (Node node = b.faceHead.next; node != b.faceHead; node = node.next) {
            Face face = (Face) node.owner;
            float width = 0;
            for (Node v = b.vertexHead.next; v != b.vertexHead; v = v.next) {
                width = b3MaxFloat(width, -b3PlaneSeparation(face.plane, ((Vertex) v.owner).position));
                if (width >= minWidth) {
                    break;
                }
            }
            if (width < minWidth) {
                return true;
            }
        }
        return false;
    }

    private static boolean isConsistent(Builder b) {
        for (Node node = b.faceHead.next; node != b.faceHead; node = node.next) {
            Face face = (Face) node.owner;
            if (face.mark != VISIBLE || b3PlaneSeparation(face.plane, b.interiorPoint) > 0) {
                return false;
            }
            int count = 0;
            Edge edge = face.edge;
            do {
                Edge twin = edge.twin;
                if (twin == null || twin.face == null || twin.face == face || twin.face.mark == DELETE
                        || twin.twin != edge || edge.next.origin != twin.origin
                        || edge.origin != twin.next.origin
                        || edge.prev.next != edge || edge.next.prev != edge || edge.face != face
                        || b3DistanceSquared(edge.origin.position, twin.origin.position)
                                < 1000.0f * Float.MIN_NORMAL) {
                    return false;
                }
                ++count;
                edge = edge.next;
            } while (edge != face.edge);
            if (count < 3) {
                return false;
            }
        }
        return true;
    }

    private static b3HullData emit(Builder b) {
        List<Vertex> tempVertices = new ArrayList<>();
        for (Node node = b.vertexHead.next; node != b.vertexHead; node = node.next) {
            Vertex vertex = (Vertex) node.owner;
            vertex.finalIndex = tempVertices.size();
            tempVertices.add(vertex);
        }
        List<Face> tempFaces = new ArrayList<>();
        List<Edge> tempEdges = new ArrayList<>();
        for (Node node = b.faceHead.next; node != b.faceHead; node = node.next) {
            Face face = (Face) node.owner;
            face.finalIndex = tempFaces.size();
            tempFaces.add(face);
            Edge edge = face.edge;
            do {
                if (edge.finalIndex < 0) {
                    edge.finalIndex = tempEdges.size();
                    tempEdges.add(edge);
                    edge.twin.finalIndex = tempEdges.size();
                    tempEdges.add(edge.twin);
                }
                edge = edge.next;
            } while (edge != face.edge);
        }

        int vertexCount = tempVertices.size();
        int edgeCount = tempEdges.size();
        int faceCount = tempFaces.size();
        b3HullData hull = new b3HullData();
        hull.version = B3_HULL_VERSION;
        hull.vertexCount = vertexCount;
        hull.edgeCount = edgeCount;
        hull.faceCount = faceCount;
        int byteCount = align8(136);
        hull.vertexOffset = byteCount;
        byteCount += align8(vertexCount);
        hull.pointOffset = byteCount;
        byteCount += align8(vertexCount * 12);
        hull.edgeOffset = byteCount;
        byteCount += align8(edgeCount * 4);
        hull.faceOffset = byteCount;
        byteCount += align8(faceCount);
        hull.planeOffset = byteCount;
        byteCount += align8(faceCount * 16);
        hull.byteCount = byteCount;
        hull.vertices = new b3HullVertex[vertexCount];
        hull.points = new b3Vec3[vertexCount];
        hull.edges = new b3HullHalfEdge[edgeCount];
        hull.faces = new b3HullFace[faceCount];
        hull.planes = new b3Plane[faceCount];
        for (int i = 0; i < vertexCount; ++i) {
            hull.vertices[i] = new b3HullVertex();
            hull.points[i] = tempVertices.get(i).position.copy();
        }
        for (int i = 0; i < edgeCount; ++i) {
            Edge edge = tempEdges.get(i);
            hull.edges[i] = new b3HullHalfEdge(edge.next.finalIndex, edge.twin.finalIndex,
                    edge.origin.finalIndex, edge.face.finalIndex);
            hull.vertices[edge.origin.finalIndex].edge = i;
        }
        for (int i = 0; i < faceCount; ++i) {
            Face face = tempFaces.get(i);
            hull.faces[i] = new b3HullFace(face.edge.finalIndex);
            hull.planes[i] = face.plane.copy();
        }
        B3.b3UpdateHullBounds(hull);
        if (!B3.b3UpdateHullBulkProperties(hull) || !b3IsValidHull(hull)) {
            return null;
        }
        B3.b3UpdateHullEdgeCosines(hull);
        B3.b3UpdateHullSoa(hull);
        B3HullFormat.applyLayout(hull);
        hull.hash = B3.b3ComputeHullHash(hull);
        return hull;
    }

    private static int align8(int value) {
        return (value + 7) & ~7;
    }
}
