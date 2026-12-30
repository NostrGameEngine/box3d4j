package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Port of Shapes / Inclined Plane from {@code sample_shapes.cpp}.
 */
public final class InclinedPlane {
    private InclinedPlane() {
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
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(50.0f, 1.0f, 50.0f).base);

        b3BodyDef planeDef = b3DefaultBodyDef();
        planeDef.position = new b3Pos(0.0f, 7.5f, -5.0f);
        planeDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 40.0f * B3_DEG_TO_RAD);
        b3BodyId plane = b3CreateBody(world, planeDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 1.0f;
        b3CreateHullShape(plane, shapeDef, b3MakeBoxHull(16.0f, 0.5f, 10.0f).base);

        b3BodyId focus = new b3BodyId();
        b3HullData box = b3MakeBoxHull(1.0f, 1.0f, 1.0f).base;
        for (int i = 0; i < 5; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(-10.0f + 5.0f * i, 15.75f, -10.6f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            shapeDef.baseMaterial.friction = (i + 1) * (i + 1) * 0.04f;
            b3CreateHullShape(body, shapeDef, box);
            if (i == 0) {
                focus = body;
            }
        }
        return new SampleScene("inclined-plane", world, focus);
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
        System.out.println(run(args.length == 0 ? 180 : Integer.parseInt(args[0])).toLine());
    }
}
