package org.box3d4j.samples;

import org.box3d4j.*;
import static org.box3d4j.B3.*;

/**
 * Direct physics setup from upstream Bodies / Spinning Capsule.
 */
public final class SpinningCapsule {
    private SpinningCapsule() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) hooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);

        SampleGround.create(world, 20);
        float halfLength = 2, radius = 0.2f;
        b3Quat rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 15.0f * B3_PI / 180.0f);
        b3Vec3 axis = b3RotateVector(rotation, b3Vec3_axisY);
        b3BodyDef body = b3DefaultBodyDef(); body.type = b3_dynamicBody;
        body.position = b3OffsetPos(new b3Pos(0, radius, 0), b3MulSV(halfLength, axis));
        body.rotation = rotation; body.angularVelocity = b3MulSV(20, axis);
        b3BodyId focus = b3CreateBody(world, body);
        b3CreateCapsuleShape(focus, b3DefaultShapeDef(), new b3Capsule(
            new b3Vec3(0, -halfLength, 0), new b3Vec3(0, halfLength, 0), radius));
        return new SampleScene("spinning-capsule", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }
}
