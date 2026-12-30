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
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Port of Stacking / Single Box from {@code sample_stacking.cpp}.
 */
public final class SingleBox {
    private SingleBox() {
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
        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(20.0f, 1.0f, 20.0f).base);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "cube";
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 0.5f, 0.0f);
        bodyDef.angularVelocity = new b3Vec3(0.0f, 10.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
        return new SampleScene("single-box", world, body);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    public static void main(String[] args) {
        System.out.println(run(args.length == 0 ? 120 : Integer.parseInt(args[0])).toLine());
    }
}
