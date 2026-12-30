package org.ngengine.box3d4j.samples;

import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Triangle;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Renderer-neutral sample-owned debug overlay.
 */
@FunctionalInterface
public interface SampleOverlay {
    SampleOverlay EMPTY = (SampleOverlay.Sink sink) -> {
    };

    void draw(Sink sink);

    interface Sink {
        void capsule(b3WorldTransform transform, b3Capsule capsule, int color);

        void sphere(b3WorldTransform transform, b3Sphere sphere, int color);

        void hull(b3WorldTransform transform, b3HullData hull, int color);

        void triangle(b3WorldTransform transform, b3Triangle triangle, int color);

        void line(b3Pos from, b3Pos to, int color);

        void point(b3Pos position, float size, int color);

        default void text(b3Pos position, String text, int color) {
        }

        default void text(b3Pos position, String text, int color, float worldSize) {
            text(position, text, color);
        }

        default void plane(b3Vec3 normal, b3Pos point, int color) {
            line(point, new b3Pos(point.x + normal.x, point.y + normal.y,
                    point.z + normal.z), color);
        }
    }
}
