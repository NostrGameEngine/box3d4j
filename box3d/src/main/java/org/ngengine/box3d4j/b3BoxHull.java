package org.ngengine.box3d4j;

/**
 * Fixed-topology eight-vertex box hull.
 */
public class b3BoxHull {
    public b3HullData base = new b3HullData();
    public b3HullVertex[] boxVertices = new b3HullVertex[8];
    public b3Vec3[] boxPoints = new b3Vec3[8];
    public b3HullHalfEdge[] boxEdges = new b3HullHalfEdge[24];
    public b3HullFace[] boxFaces = new b3HullFace[6];
    public byte[] padding = new byte[2];
    public b3Plane[] boxPlanes = new b3Plane[6];
    public float[] vx = new float[8];
    public float[] vy = new float[8];
    public float[] vz = new float[8];
    public float[] nx = new float[8];
    public float[] ny = new float[8];
    public float[] nz = new float[8];
    public float[] edgeCosines = new float[12];

    public b3BoxHull() {
    }

    public b3BoxHull(b3BoxHull other) {
        base = new b3HullData(other.base);
        padding = other.padding.clone();
        bindArrays();
    }

    /**
     * Keeps the named box arrays and the embedded hull views identical.
     */
    public void bindArrays() {
        boxVertices = base.vertices;
        boxPoints = base.points;
        boxEdges = base.edges;
        boxFaces = base.faces;
        boxPlanes = base.planes;
        vx = base.vx;
        vy = base.vy;
        vz = base.vz;
        nx = base.nx;
        ny = base.ny;
        nz = base.nz;
        edgeCosines = base.edgeCosines;
    }
}
