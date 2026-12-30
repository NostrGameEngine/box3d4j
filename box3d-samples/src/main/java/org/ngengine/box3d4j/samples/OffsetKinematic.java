package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3MassData;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct physics setup from upstream Bodies / Offset Kinematic.
 */
public final class OffsetKinematic {
    private OffsetKinematic() {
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
        b3BodyDef body = b3DefaultBodyDef();
        body.name = "kinematic";
        body.type = b3_kinematicBody;
        body.position.y = 3;
        b3BodyId focus = b3CreateBody(world, body);
        b3Vec3 offset = new b3Vec3(0.5f, 0.5f, 1);
        b3CreateHullShape(focus, b3DefaultShapeDef(), b3MakeTransformedBoxHull(0.5f, 0.5f, 1,
                new b3Transform(offset, b3Quat_identity)).base);
        b3MassData mass = b3Body_GetMassData(focus);
        mass.center = offset;
        b3Body_SetMassData(focus, mass);
        b3Body_SetAngularVelocity(focus, new b3Vec3(1, -1, 2));
        return new SampleScene("offset-kinematic", world, focus);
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
