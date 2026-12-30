package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateMesh;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Wavefront OBJ loader matching the tinyobjloader configuration used by the pinned samples.
 */
public final class ObjMeshLoader {
    private ObjMeshLoader() {
    }

    public static b3MeshData createMeshData(String resource, float scale, boolean zUp,
            boolean useMedianSplit, boolean identifyEdges,
            boolean weldVertices) {
        TempMesh mesh = load(resource, scale, zUp);
        b3MeshDef def = new b3MeshDef();
        def.vertices = mesh.vertices;
        def.vertexCount = mesh.vertices.length;
        def.indices = mesh.indices;
        def.triangleCount = mesh.indices.length / 3;
        def.materialIndices = mesh.materialIndices;
        def.useMedianSplit = useMedianSplit;
        def.identifyEdges = identifyEdges;
        def.weldVertices = weldVertices;
        def.weldTolerance = 0.002f;
        return b3CreateMesh(def, null, 0);
    }

    public static TempMesh load(String resource, float scale, boolean zUp) {
        List<b3Vec3> rawVertices = new ArrayList<>();
        IntList triangles = new IntList();
        try (InputStream stream = open(resource);
                BufferedReader reader = new BufferedReader(new InputStreamReader(stream,
                        StandardCharsets.UTF_8))) {
            String line;
            while ((line = reader.readLine()) != null) {
                String value = line.trim();
                if (value.startsWith("v ")) {
                    parseVertex(value, rawVertices);
                } else if (value.startsWith("f ")) {
                    parseFace(value, rawVertices, triangles);
                }
            }
        } catch (IOException exception) {
            throw new IllegalArgumentException("cannot load OBJ resource " + resource, exception);
        }

        b3Vec3[] vertices = new b3Vec3[rawVertices.size()];
        for (int i = 0; i < vertices.length; ++i) {
            b3Vec3 source = rawVertices.get(i);
            vertices[i] = zUp
                    ? new b3Vec3(scale * source.y, scale * source.z, scale * source.x)
                    : new b3Vec3(scale * source.x, scale * source.y, scale * source.z);
        }
        int[] indices = triangles.toArray();
        byte[] materials = new byte[indices.length / 3];
        for (int i = 0; i < materials.length; ++i) {
            materials[i] = (byte) (i % 3);
        }
        return new TempMesh(vertices, indices, materials);
    }

    private static InputStream open(String resource) {
        String normalized = resource.startsWith("/") ? resource.substring(1) : resource;
        if (normalized.startsWith("data/")) {
            normalized = normalized.substring(5);
        }
        InputStream stream = ObjMeshLoader.class.getClassLoader().getResourceAsStream(normalized);
        if (stream == null) {
            throw new IllegalArgumentException("missing OBJ resource " + resource);
        }
        return stream;
    }

    private static void parseVertex(String line, List<b3Vec3> vertices) {
        String[] fields = line.split("\\s+");
        if (fields.length < 4) {
            throw new IllegalArgumentException("invalid OBJ vertex: " + line);
        }
        vertices.add(new b3Vec3(Float.parseFloat(fields[1]), Float.parseFloat(fields[2]),
                Float.parseFloat(fields[3])));
    }

    private static void parseFace(String line, List<b3Vec3> vertices, IntList triangles) {
        String[] fields = line.split("\\s+");
        int count = fields.length - 1;
        if (count < 3) {
            return;
        }
        int[] face = new int[count];
        for (int i = 0; i < count; ++i) {
            String token = fields[i + 1];
            int slash = token.indexOf('/');
            if (slash >= 0) {
                token = token.substring(0, slash);
            }
            int index = Integer.parseInt(token);
            face[i] = index > 0 ? index - 1 : vertices.size() + index;
            if (face[i] < 0 || face[i] >= vertices.size()) {
                throw new IllegalArgumentException("invalid OBJ face index: " + line);
            }
        }
        if (count == 3) {
            triangles.add(face[0]);
            triangles.add(face[1]);
            triangles.add(face[2]);
        } else if (count == 4) {
            triangulateQuad(face, vertices, triangles);
        } else {
            int[] local = triangulatePolygon(face, vertices);
            for (int index : local) {
                triangles.add(face[index]);
            }
        }
    }

    private static void triangulateQuad(int[] face, List<b3Vec3> vertices, IntList triangles) {
        b3Vec3 v0 = vertices.get(face[0]);
        b3Vec3 v1 = vertices.get(face[1]);
        b3Vec3 v2 = vertices.get(face[2]);
        b3Vec3 v3 = vertices.get(face[3]);
        float x02 = v2.x - v0.x;
        float y02 = v2.y - v0.y;
        float z02 = v2.z - v0.z;
        float x13 = v3.x - v1.x;
        float y13 = v3.y - v1.y;
        float z13 = v3.z - v1.z;
        float square02 = x02 * x02 + y02 * y02 + z02 * z02;
        float square13 = x13 * x13 + y13 * y13 + z13 * z13;
        if (square02 < square13) {
            triangles.add(face[0]);
            triangles.add(face[1]);
            triangles.add(face[2]);
            triangles.add(face[0]);
            triangles.add(face[2]);
            triangles.add(face[3]);
        } else {
            triangles.add(face[0]);
            triangles.add(face[1]);
            triangles.add(face[3]);
            triangles.add(face[1]);
            triangles.add(face[2]);
            triangles.add(face[3]);
        }
    }

    private static int[] triangulatePolygon(int[] face, List<b3Vec3> vertices) {
        b3Vec3 normal = new b3Vec3();
        for (int i = 0; i < face.length; ++i) {
            b3Vec3 p1 = vertices.get(face[i]);
            b3Vec3 p2 = vertices.get(face[(i + 1) % face.length]);
            normal.x += (p1.y - p2.y) * (p1.z + p2.z);
            normal.y += (p1.z - p2.z) * (p1.x + p2.x);
            normal.z += (p1.x - p2.x) * (p1.y + p2.y);
        }
        float length = (float) StrictMath.sqrt(normal.x * normal.x + normal.y * normal.y
                + normal.z * normal.z);
        if (length <= 0.0f) {
            return new int[0];
        }
        float inverse = -1.0f / length;
        b3Vec3 w = new b3Vec3(normal.x * inverse, normal.y * inverse, normal.z * inverse);
        b3Vec3 a = StrictMath.abs(w.x) > 0.9999999f
                ? new b3Vec3(0.0f, 1.0f, 0.0f)
                : new b3Vec3(1.0f, 0.0f, 0.0f);
        b3Vec3 v = normalize(cross(w, a));
        b3Vec3 u = cross(w, v);
        double[][] points = new double[face.length][2];
        for (int i = 0; i < face.length; ++i) {
            b3Vec3 point = vertices.get(face[i]);
            points[i][0] = dot(point, u);
            points[i][1] = dot(point, v);
        }
        return Earcut.triangulate(points);
    }

    private static b3Vec3 cross(b3Vec3 a, b3Vec3 b) {
        return new b3Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
                a.x * b.y - a.y * b.x);
    }

    private static float dot(b3Vec3 a, b3Vec3 b) {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    private static b3Vec3 normalize(b3Vec3 value) {
        float inverse = 1.0f / (float) StrictMath.sqrt(dot(value, value));
        return new b3Vec3(value.x * inverse, value.y * inverse, value.z * inverse);
    }

    public static final class TempMesh {
        public final b3Vec3[] vertices;
        public final int[] indices;
        public final byte[] materialIndices;

        TempMesh(b3Vec3[] vertices, int[] indices, byte[] materialIndices) {
            this.vertices = vertices;
            this.indices = indices;
            this.materialIndices = materialIndices;
        }
    }

    private static final class Earcut {
        private Earcut() {
        }

        static int[] triangulate(double[][] points) {
            Node last = null;
            double sum = 0.0;
            for (int i = 0, j = points.length - 1; i < points.length; j = i++) {
                sum += (points[j][0] - points[i][0]) * (points[i][1] + points[j][1]);
            }
            if (sum > 0.0) {
                for (int i = 0; i < points.length; ++i) {
                    last = insert(i, points[i], last);
                }
            } else {
                for (int i = points.length - 1; i >= 0; --i) {
                    last = insert(i, points[i], last);
                }
            }
            if (last != null && equals(last, last.next)) {
                Node next = last.next;
                remove(last);
                last = next;
            }
            IntList indices = new IntList();
            earcutLinked(last, indices, 0);
            return indices.toArray();
        }

        private static void earcutLinked(Node ear, IntList indices, int pass) {
            if (ear == null) {
                return;
            }
            Node stop = ear;
            while (ear.prev != ear.next) {
                Node previous = ear.prev;
                Node next = ear.next;
                if (isEar(ear)) {
                    indices.add(previous.index);
                    indices.add(ear.index);
                    indices.add(next.index);
                    remove(ear);
                    ear = next.next;
                    stop = next.next;
                    continue;
                }
                ear = next;
                if (ear == stop) {
                    if (pass == 0) {
                        earcutLinked(filterPoints(ear), indices, 1);
                    } else {
                        throw new IllegalArgumentException("cannot triangulate OBJ polygon");
                    }
                    break;
                }
            }
        }

        private static boolean isEar(Node ear) {
            Node a = ear.prev;
            Node b = ear;
            Node c = ear.next;
            if (area(a, b, c) >= 0.0) {
                return false;
            }
            Node point = ear.next.next;
            while (point != ear.prev) {
                if (inside(a.x, a.y, b.x, b.y, c.x, c.y, point.x, point.y)
                        && area(point.prev, point, point.next) >= 0.0) {
                    return false;
                }
                point = point.next;
            }
            return true;
        }

        private static Node filterPoints(Node start) {
            Node point = start;
            boolean again;
            do {
                again = false;
                if (equals(point, point.next) || area(point.prev, point, point.next) == 0.0) {
                    remove(point);
                    point = point.prev;
                    if (point == point.next) {
                        break;
                    }
                    again = true;
                } else {
                    point = point.next;
                }
            } while (again || point != start);
            return point;
        }

        private static Node insert(int index, double[] point, Node last) {
            Node node = new Node(index, point[0], point[1]);
            if (last == null) {
                node.prev = node;
                node.next = node;
            } else {
                node.next = last.next;
                node.prev = last;
                last.next.prev = node;
                last.next = node;
            }
            return node;
        }

        private static void remove(Node node) {
            node.next.prev = node.prev;
            node.prev.next = node.next;
        }

        private static double area(Node p, Node q, Node r) {
            return (q.y - p.y) * (r.x - q.x) - (q.x - p.x) * (r.y - q.y);
        }

        private static boolean inside(double ax, double ay, double bx, double by,
                double cx, double cy, double px, double py) {
            return (cx - px) * (ay - py) - (ax - px) * (cy - py) >= 0.0
                    && (ax - px) * (by - py) - (bx - px) * (ay - py) >= 0.0
                    && (bx - px) * (cy - py) - (cx - px) * (by - py) >= 0.0;
        }

        private static boolean equals(Node a, Node b) {
            return a.x == b.x && a.y == b.y;
        }

        private static final class Node {
            final int index;
            final double x;
            final double y;
            Node prev;
            Node next;

            Node(int index, double x, double y) {
                this.index = index;
                this.x = x;
                this.y = y;
            }
        }
    }

    private static final class IntList {
        private int[] values = new int[256];
        private int size;

        void add(int value) {
            if (size == values.length) {
                int[] grown = new int[values.length * 2];
                System.arraycopy(values, 0, grown, 0, size);
                values = grown;
            }
            values[size++] = value;
        }

        int[] toArray() {
            int[] result = new int[size];
            System.arraycopy(values, 0, result, 0, size);
            return result;
        }
    }
}
