package org.ngengine.box3d4j.samples;

import java.util.Locale;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Observable headless result shared by the low-level Manifold samples.
 */
public final class ManifoldResult {
    public final String name;
    public final int pointCount;
    public final b3Vec3 normal;
    public final float separation;
    public final int feature;
    public final int cacheType;
    public final int cacheHit;

    ManifoldResult(String name, int pointCount, b3Vec3 normal, float separation,
            int feature, int cacheType, int cacheHit) {
        this.name = name;
        this.pointCount = pointCount;
        this.normal = normal;
        this.separation = separation;
        this.feature = feature;
        this.cacheType = cacheType;
        this.cacheHit = cacheHit;
    }

    public String toLine() {
        return String.format(Locale.ROOT,
                "%s %d %.9g %.9g %.9g %.9g %d %d %d", name, pointCount,
                normal.x, normal.y, normal.z, separation, feature, cacheType,
                cacheHit);
    }
}
