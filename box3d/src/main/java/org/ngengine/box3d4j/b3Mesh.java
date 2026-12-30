package org.ngengine.box3d4j;

/**
 * Reusable mesh data plus an instance scale.
 */
public class b3Mesh {
    public b3MeshData data;
    public b3Vec3 scale = new b3Vec3(1.0f, 1.0f, 1.0f);

    public b3Mesh() {
    }

    public b3Mesh(b3MeshData data, b3Vec3 scale) {
        this.data = data;
        this.scale = scale.copy();
    }
}
