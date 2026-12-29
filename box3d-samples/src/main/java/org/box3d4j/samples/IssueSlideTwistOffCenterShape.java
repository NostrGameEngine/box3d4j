package org.box3d4j.samples;

import org.box3d4j.*;
import static org.box3d4j.B3.*;

/**
 * Direct physics setup from upstream Issues / Slide Twist Off Center Shape.
 */
public final class IssueSlideTwistOffCenterShape {
    private IssueSlideTwistOffCenterShape() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) hooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);

        SampleGround.create(world, 50);
        b3Quat orientation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 20.0f * B3_DEG_TO_RAD);
        b3BodyDef body = b3DefaultBodyDef(); body.position = new b3Pos(0, 4, 0);
        body.rotation = orientation;
        b3BodyId plane = b3CreateBody(world, body);
        b3ShapeDef shape = b3DefaultShapeDef(); shape.baseMaterial.friction = 0.6f;
        b3CreateHullShape(plane, shape, b3MakeBoxHull(10, 0.5f, 10).base);
        b3Vec3 center = new b3Vec3(1, 0.5f, 1), offset = b3RotateVector(orientation, center);
        body.type = b3_dynamicBody; body.position = new b3Pos(-offset.x, 5 - offset.y, -offset.z);
        b3BodyId focus = b3CreateBody(world, body);
        shape.baseMaterial.friction = 0.3f;
        b3CreateHullShape(focus, shape, b3MakeOffsetBoxHull(1, 0.5f, 1, center).base);
        b3Body_SetAngularVelocity(focus, b3MulSV(25, b3RotateVector(orientation, b3Vec3_axisY)));
        return new SampleScene("issue-slide-twist-off-center-shape", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }
}
