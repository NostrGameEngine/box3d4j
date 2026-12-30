package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct physics setup from upstream Stacking / Edge Crossing.
 */
public final class EdgeCrossing {
    private EdgeCrossing() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);

        SampleGround.create(world, 40);
        b3HullData box1 = b3MakeBoxHull(0.2f, 0.02f, 0.04f).base;
        b3HullData box2 = b3MakeBoxHull(0.2f, 0.04f, 0.02f).base;
        b3BodyDef body = b3DefaultBodyDef();
        body.type = b3_dynamicBody;
        b3ShapeDef shape = b3DefaultShapeDef();
        b3Vec3 axis = b3Normalize(new b3Vec3(0.1f, 0.9f, 0));
        b3BodyId focus = new b3BodyId();
        for (int row = 0; row < 3; ++row) {
            body.position.x = -10;
            body.position.z = -2 + 2 * row;
            float h = row == 1 ? 0.04f : 0.02f;
            for (float angle = -B3_PI; angle < B3_PI + 0.001f; angle += 0.1f * B3_PI) {
                body.position.y = h;
                body.rotation = b3Quat_identity;
                b3CreateHullShape(b3CreateBody(world, body), shape, row == 1 ? box2 : box1);
                body.position.y = 20 * h;
                body.rotation = b3MakeQuatFromAxisAngle(axis, angle);
                focus = b3CreateBody(world, body);
                b3CreateHullShape(focus, shape, row == 0 ? box1 : box2);
                body.position.x += 1;
            }
        }
        return new SampleScene("edge-crossing", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }
}
