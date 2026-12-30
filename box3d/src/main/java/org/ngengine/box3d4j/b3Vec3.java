package org.ngengine.box3d4j;

/**
 * Three-dimensional vector. Mirrors Box3D's {@code b3Vec3}.
 */
public class b3Vec3 {
    public float x;
    public float y;
    public float z;

    public b3Vec3() {
    }

    public b3Vec3(float x, float y, float z) {
        this.x = x;
        this.y = y;
        this.z = z;
    }

    public b3Vec3(b3Vec3 other) {
        this(other.x, other.y, other.z);
    }

    public b3Vec3 set(float x, float y, float z) {
        this.x = x;
        this.y = y;
        this.z = z;
        return this;
    }

    public b3Vec3 set(b3Vec3 other) {
        return set(other.x, other.y, other.z);
    }

    public b3Vec3 copy() {
        return new b3Vec3(this);
    }

    public static b3Vec3[] array(int count) {
        b3Vec3[] values = new b3Vec3[count];
        for (int i = 0; i < count; ++i) {
            values[i] = new b3Vec3();
        }
        return values;
    }
}
