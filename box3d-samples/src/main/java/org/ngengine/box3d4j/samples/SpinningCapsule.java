package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct physics setup from upstream Bodies / Spinning Capsule.
 */
public final class SpinningCapsule {
    private SpinningCapsule() {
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

        SampleGround.create(world, 20);
        float halfLength = 2;
        float radius = 0.2f;
        b3Quat rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 15.0f * B3_PI / 180.0f);
        b3Vec3 axis = b3RotateVector(rotation, b3Vec3_axisY);
        b3BodyDef body = b3DefaultBodyDef();
        body.type = b3_dynamicBody;
        body.position = b3OffsetPos(new b3Pos(0, radius, 0), b3MulSV(halfLength, axis));
        body.rotation = rotation;
        body.angularVelocity = b3MulSV(20, axis);
        b3BodyId focus = b3CreateBody(world, body);
        b3CreateCapsuleShape(focus, b3DefaultShapeDef(), new b3Capsule(
                new b3Vec3(0, -halfLength, 0), new b3Vec3(0, halfLength, 0), radius));
        return new SampleScene("spinning-capsule", world, focus);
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
