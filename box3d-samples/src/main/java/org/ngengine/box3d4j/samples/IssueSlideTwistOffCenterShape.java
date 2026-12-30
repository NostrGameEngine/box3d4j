package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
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
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct physics setup from upstream Issues / Slide Twist Off Center Shape.
 */
public final class IssueSlideTwistOffCenterShape {
    private IssueSlideTwistOffCenterShape() {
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

        SampleGround.create(world, 50);
        b3Quat orientation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 20.0f * B3_DEG_TO_RAD);
        b3BodyDef body = b3DefaultBodyDef();
        body.position = new b3Pos(0, 4, 0);
        body.rotation = orientation;
        b3BodyId plane = b3CreateBody(world, body);
        b3ShapeDef shape = b3DefaultShapeDef();
        shape.baseMaterial.friction = 0.6f;
        b3CreateHullShape(plane, shape, b3MakeBoxHull(10, 0.5f, 10).base);
        b3Vec3 center = new b3Vec3(1, 0.5f, 1);
        b3Vec3 offset = b3RotateVector(orientation, center);
        body.type = b3_dynamicBody;
        body.position = new b3Pos(-offset.x, 5 - offset.y, -offset.z);
        b3BodyId focus = b3CreateBody(world, body);
        shape.baseMaterial.friction = 0.3f;
        b3CreateHullShape(focus, shape, b3MakeOffsetBoxHull(1, 0.5f, 1, center).base);
        b3Body_SetAngularVelocity(focus, b3MulSV(25, b3RotateVector(orientation, b3Vec3_axisY)));
        return new SampleScene("issue-slide-twist-off-center-shape", world, focus);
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
