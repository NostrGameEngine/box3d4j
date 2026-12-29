package org.box3d4j;

/**
 * Fully owned compound geometry and its immutable child AABB tree.
 */
public class b3CompoundData {
    public long version;
    public int byteCount;
    public b3AABB bounds = new b3AABB();
    public int treeHeight;
    public int nodeCount;
    public int nodeOffset;
    public b3DynamicTree tree;
    public int materialOffset;
    public int materialCount;
    public int capsuleOffset;
    public int capsuleCount;
    public int hullOffset;
    public int hullCount;
    public int sharedHullCount;
    public int meshOffset;
    public int meshCount;
    public int sharedMeshCount;
    public int sphereOffset;
    public int sphereCount;

    public b3SurfaceMaterial[] materials = new b3SurfaceMaterial[0];
    public b3CompoundCapsule[] capsules = new b3CompoundCapsule[0];
    public b3CompoundHull[] hulls = new b3CompoundHull[0];
    public b3CompoundMesh[] meshes = new b3CompoundMesh[0];
    public b3CompoundSphere[] spheres = new b3CompoundSphere[0];

    /**
     * Serializes a Box3D 804557e compound, including the adjacency of embedded
     * meshes when available. The in-memory tree remains usable.
     *
     * @return the self-contained compound bytes
     */
    public byte[] toCurrentBytes() {
        return B3CompoundFormat.write(this, true);
    }
}
