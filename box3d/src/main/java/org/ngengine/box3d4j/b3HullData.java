package org.ngengine.box3d4j;

/**
 * Convex-hull data. Java exposes the native tail arrays directly while retaining
 * the native metadata fields.
 */
public class b3HullData {
    public long version;
    public int byteCount;
    public long hash;
    public b3AABB aabb = new b3AABB();
    public float surfaceArea;
    public float volume;
    public float innerRadius;
    public b3Vec3 center = new b3Vec3();
    public b3Matrix3 centralInertia = new b3Matrix3();
    public int vertexCount;
    public int vertexOffset;
    public int pointOffset;
    public int edgeCount;
    public int edgeOffset;
    public int faceCount;
    public int faceOffset;
    public int planeOffset;
    public int soaVertexOffset;
    public int soaNormalOffset;
    public int edgeCosineOffset;
    public int padding;

    /**
     * Native SoA axes, padded to a multiple of eight. Vertex padding repeats
     * vertex zero; normal padding is zero. Treat baked hull arrays as read only.
     */
    public float[] vx = new float[0], vy = new float[0], vz = new float[0];
    public float[] nx = new float[0];
    public float[] ny = new float[0];
    public float[] nz = new float[0];

    public b3HullVertex[] vertices = new b3HullVertex[0];
    public b3Vec3[] points = new b3Vec3[0];
    public b3HullHalfEdge[] edges = new b3HullHalfEdge[0];
    public b3HullFace[] faces = new b3HullFace[0];
    public b3Plane[] planes = new b3Plane[0];
    /**
     * Dot products of the adjacent face normals for each full edge.
     */
    public float[] edgeCosines = new float[0];

    public b3HullData() {
    }

    public b3HullData(b3HullData other) {
        version = other.version;
        byteCount = other.byteCount;
        hash = other.hash;
        aabb = other.aabb.copy();
        surfaceArea = other.surfaceArea;
        volume = other.volume;
        innerRadius = other.innerRadius;
        center = other.center.copy();
        centralInertia = other.centralInertia.copy();
        vertexCount = other.vertexCount;
        vertexOffset = other.vertexOffset;
        pointOffset = other.pointOffset;
        edgeCount = other.edgeCount;
        edgeOffset = other.edgeOffset;
        faceCount = other.faceCount;
        faceOffset = other.faceOffset;
        planeOffset = other.planeOffset;
        soaVertexOffset = other.soaVertexOffset;
        soaNormalOffset = other.soaNormalOffset;
        edgeCosineOffset = other.edgeCosineOffset;
        padding = other.padding;
        vertices = new b3HullVertex[other.vertices.length];
        for (int i = 0; i < vertices.length; ++i) {
            vertices[i] = new b3HullVertex(other.vertices[i]);
        }
        points = new b3Vec3[other.points.length];
        for (int i = 0; i < points.length; ++i) {
            points[i] = other.points[i].copy();
        }
        edges = new b3HullHalfEdge[other.edges.length];
        for (int i = 0; i < edges.length; ++i) {
            edges[i] = new b3HullHalfEdge(other.edges[i]);
        }
        faces = new b3HullFace[other.faces.length];
        for (int i = 0; i < faces.length; ++i) {
            faces[i] = new b3HullFace(other.faces[i]);
        }
        planes = new b3Plane[other.planes.length];
        for (int i = 0; i < planes.length; ++i) {
            planes[i] = other.planes[i].copy();
        }
        edgeCosines = other.edgeCosines.clone();
        vx = other.vx.clone();
        vy = other.vy.clone();
        vz = other.vz.clone();
        nx = other.nx.clone();
        ny = other.ny.clone();
        nz = other.nz.clone();
    }
}
