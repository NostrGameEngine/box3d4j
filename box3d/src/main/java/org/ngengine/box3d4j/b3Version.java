package org.ngengine.box3d4j;

/**
 * Semantic Box3D version.
 */
public class b3Version {
    public int major;
    public int minor;
    public int revision;

    public b3Version() {
    }

    public b3Version(int major, int minor, int revision) {
        this.major = major;
        this.minor = minor;
        this.revision = revision;
    }
}
