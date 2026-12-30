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
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Shapes / Slide Twist from {@code sample_shapes.cpp}.
 */
public final class SlideTwist {
    private SlideTwist() {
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
        addGround(world, 50.0f);

        b3Quat orientation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 20.0f * B3_DEG_TO_RAD);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 1.0f;

        bodyDef.position = new b3Pos(0.0f, 4.0f, 0.0f);
        bodyDef.rotation = orientation;
        b3BodyId plane = b3CreateBody(world, bodyDef);
        shapeDef.baseMaterial.friction = 0.6f;
        b3CreateHullShape(plane, shapeDef, b3MakeBoxHull(10.0f, 0.5f, 10.0f).base);

        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 5.0f, 0.0f);
        bodyDef.rotation = orientation;
        bodyDef.angularVelocity = b3MulSV(25.0f, b3RotateVector(orientation, b3Vec3_axisY));
        b3BodyId box = b3CreateBody(world, bodyDef);
        shapeDef.baseMaterial.friction = 0.3f;
        b3CreateHullShape(box, shapeDef, b3MakeBoxHull(1.0f, 0.5f, 1.0f).base);
        return new SampleScene("slide-twist", world, box);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.name = "ground";
        groundDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
