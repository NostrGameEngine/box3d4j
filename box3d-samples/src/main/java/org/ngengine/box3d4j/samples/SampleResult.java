package org.ngengine.box3d4j.samples;

import java.util.Locale;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Deterministic, text-friendly summary emitted by headless samples.
 */
public final class SampleResult {
    public final String name;
    public final int bodyCount;
    public final int shapeCount;
    public final int contactCount;
    public final int jointCount;
    public final int awakeBodyCount;
    public final b3Pos position;
    public final b3Vec3 velocity;

    SampleResult(String name, int bodyCount, int shapeCount, int contactCount, int jointCount,
            int awakeBodyCount, b3Pos position, b3Vec3 velocity) {
        this.name = name;
        this.bodyCount = bodyCount;
        this.shapeCount = shapeCount;
        this.contactCount = contactCount;
        this.jointCount = jointCount;
        this.awakeBodyCount = awakeBodyCount;
        this.position = position.copy();
        this.velocity = velocity.copy();
    }

    public String toLine() {
        return String.format(Locale.ROOT, "%s %d %d %d %d %d %.9g %.9g %.9g %.9g %.9g %.9g",
                name, bodyCount, shapeCount, contactCount, jointCount, awakeBodyCount,
                position.x, position.y, position.z, velocity.x, velocity.y, velocity.z);
    }
}
