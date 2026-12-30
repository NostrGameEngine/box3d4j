package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of World / Far Pyramid.
 */
public final class FarPyramid {
    static final float OFFSET_KILOMETERS = 10000.0f;

    private FarPyramid() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        b3Pos base = new b3Pos(1000.0f * OFFSET_KILOMETERS, 0.0f, 0.0f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = offset(base, 0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateHullShape(ground, shapeDef, b3MakeBoxHull(400.0f, 1.0f, 400.0f).base);

        int baseCount = 40;
        float h = 0.5f;
        float shift = h;
        b3HullData box = b3MakeBoxHull(h, h, h).base;
        shapeDef.density = 100.0f;
        bodyDef.type = b3_dynamicBody;
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < baseCount; ++i) {
            float y = (2.0f * i + 1.0f) * shift;
            for (int j = i; j < baseCount; ++j) {
                float x = (i + 1.0f) * shift + 2.0f * (j - i) * shift
                        - h * baseCount;
                bodyDef.position = offset(base, x, y, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, box);
                if (i == baseCount - 1) {
                    copy(focus, body);
                }
            }
        }
        return new SampleScene("far-pyramid", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static b3Pos offset(b3Pos base, float x, float y, float z) {
        return new b3Pos(base.x + x, base.y + y, base.z + z);
    }

    private static void copy(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }
}
