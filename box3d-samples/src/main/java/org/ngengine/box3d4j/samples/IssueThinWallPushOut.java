package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct physics setup from current upstream Issues / Thin Wall Push Out.
 */
public final class IssueThinWallPushOut {
    private IssueThinWallPushOut() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(def);
        }
        b3WorldId world = b3CreateWorld(def);
        b3World_SetGravity(world, b3Vec3_zero);
        b3BodyId ground = SampleGround.create(world, 20);
        b3BodyDef body = b3DefaultBodyDef();
        body.name = "wall";
        body.position = new b3Pos(0, 1.5f, 0);
        b3CreateHullShape(b3CreateBody(world, body), b3DefaultShapeDef(),
                b3MakeBoxHull(0.1f, 1.5f, 2).base);
        body.name = "mover";
        body.type = b3_dynamicBody;
        body.position = new b3Pos(0.2f, 1.5f, 0);
        body.enableSleep = false;
        b3BodyId focus = b3CreateBody(world, body);
        b3ShapeDef shape = b3DefaultShapeDef();
        shape.baseMaterial.friction = 0;
        b3CreateHullShape(focus, shape, b3MakeCubeHull(0.5f).base);
        SampleMotionLock.spinY(ground, focus, true);
        float[] startX = { 0.2f };
        Runnable reset = () -> {
            b3Body_SetTransform(focus, new b3Pos(startX[0], 1.5f, 0), b3Quat_identity);
            b3Body_SetLinearVelocity(focus, b3Vec3_zero);
            b3Body_SetAngularVelocity(focus, b3Vec3_zero);
        };
        return new SampleScene("issue-thin-wall-push-out", world, focus, (float dt) -> {
            b3Body_SetLinearVelocity(focus, b3Vec3_zero);
            b3Body_SetAngularVelocity(focus, b3Vec3_zero);
        }, List.of(SampleControl.decimal("start-x", "Start X", () -> startX[0],
                (Float value) -> {
                    startX[0] = value;
                    reset.run();
                }, -0.6f, 0.6f, 0.02f, 2),
                SampleControl.action("reset", "Reset Mover", reset)));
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
