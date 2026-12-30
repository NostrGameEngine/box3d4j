// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_MAX_HULL_VERTICES;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorDodgerBlue;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorWhite;

import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Thin Slab Hull sample from Box3D.
 */
final class ThinSlabHull extends LiveSample {
    private final b3Vec3[] points = b3Vec3.array(400);
    private int pointSet;
    private int maxVertices = 32;
    private float thickness = 0.05f;
    private b3HullData hull;
    private int state;

    static SampleScene create(WorldDebugHooks hooks) {
        return new ThinSlabHull(hooks).preview("thin-slab-hull", 6);
    }

    private ThinSlabHull(WorldDebugHooks hooks) {
        super(hooks);
        rebuild();
        controls.add(SampleControl.decimal("pointSet", "Point set", () -> (float) pointSet, (Float value) -> {
            pointSet = value.intValue();
            rebuild();
        }, 0, 99, 1, 0));
        controls.add(SampleControl.decimal("thickness", "Thickness (m)", () -> thickness, (Float value) -> {
            thickness = value;
            rebuild();
        }, 0.0001f, 1, 0.005f, 4));
        controls.add(SampleControl.decimal(
                "maxVertices", "Max vertices", () -> (float) maxVertices, (Float value) -> {
                    maxVertices = value.intValue();
                    rebuild();
                }, 4, B3_MAX_HULL_VERTICES, 1, 0));
    }

    private float next() {
        state = state * 1664525 + 1013904223;
        return (state >>> 8) / 16777216.0f;
    }

    private void rebuild() {
        if (hull != null) {
            b3DestroyHull(hull);
        }
        state = 12345 + pointSet;
        for (b3Vec3 p : points) {
            p.set(next() * 10 - 5, (next() - 0.5f) * thickness, next() * 10 - 5);
        }
        hull = b3CreateHull(points, points.length, maxVertices);
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        for (b3Vec3 p : points) {
            sink.point(new b3Pos(p), 3, b3_colorOrange);
        }
        if (hull != null) {
            sink.hull(b3WorldTransform_identity, hull, b3_colorDodgerBlue);
        }
        sink.text(new b3Pos(0, 1, 0), hull == null ? "Hull rejected" : hull.vertexCount + " vertices",
                b3_colorWhite);
    }
}
