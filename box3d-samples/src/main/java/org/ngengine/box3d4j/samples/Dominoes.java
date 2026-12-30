package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulse;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3CosSin;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct full-size setup port of Stacking / Dominoes from {@code sample_stacking.cpp}.
 */
public final class Dominoes {
    private static final int RING_COUNT = 30;

    private Dominoes() {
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
        addGround(world, 80.0f);
        b3BoxHull box = b3MakeBoxHull(0.2f, 0.8f, 0.05f);
        b3BodyId[] focus = { null };
        for (int ring = 0; ring < RING_COUNT; ++ring) {
            createRing(world, 7.0f + 1.1f * ring, box, focus);
        }
        return new SampleScene("dominoes", world, focus[0]);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void createRing(b3WorldId world, float radius, b3BoxHull box,
            b3BodyId[] focus) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        for (float alpha = 0.0f; alpha <= 360.0f; alpha += 2.0f) {
            b3CosSin cs = b3ComputeCosSin(B3_DEG_TO_RAD * alpha);
            float offset = alpha / 630.0f;
            b3Pos position = new b3Pos(
                    radius * cs.cosine - offset * cs.cosine,
                    0.8f,
                    radius * cs.sine - offset * cs.sine);
            bodyDef.position = position;
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY,
                    -B3_DEG_TO_RAD * alpha);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body, shapeDef, box.base);
            if (focus[0] == null) {
                focus[0] = body;
            }
            if (alpha == 0.0f) {
                b3Body_ApplyLinearImpulse(body, new b3Vec3(0.0f, 0.0f, 25.0f),
                        new b3Pos(position.x, position.y + 0.8f, position.z), true);
            }
        }
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
