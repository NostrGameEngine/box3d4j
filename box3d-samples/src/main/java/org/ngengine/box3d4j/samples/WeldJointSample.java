package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3Joint_WakeBodies;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetAngularDampingRatio;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetAngularHertz;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetLinearDampingRatio;
import static org.ngengine.box3d4j.B3.b3WeldJoint_SetLinearHertz;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WeldJointDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and controls port of Joints / Weld.
 */
public final class WeldJointSample {
    private WeldJointSample() {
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
        addGround(world, 20.0f);
        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 4.0f, 0.0f);
        bodyDef.gravityScale = 0.0f;
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(0.5f, 1.5f, 0.25f).base);
        float[] linearHertz = { 0.0f };
        float[] linearDamping = { 0.0f };
        float[] angularHertz = { 2.0f };
        float[] angularDamping = { 0.7f };
        b3WeldJointDef jointDef = b3DefaultWeldJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.bodyIdB = body;
        jointDef.base.localFrameA.p = new b3Vec3(0.0f, 6.5f, 0.0f);
        jointDef.base.localFrameB.p = new b3Vec3(0.0f, 1.5f, 0.0f);
        jointDef.base.constraintHertz = 240.0f;
        jointDef.linearHertz = linearHertz[0];
        jointDef.linearDampingRatio = linearDamping[0];
        jointDef.angularHertz = angularHertz[0];
        jointDef.angularDampingRatio = angularDamping[0];
        jointDef.base.drawScale = 2.0f;
        b3JointId joint = b3CreateWeldJoint(world, jointDef);
        List<SampleControl> controls = List.of(
                SampleControl.decimal("linear-hertz", "Linear Hertz", () -> linearHertz[0], (Float value) -> {
                    linearHertz[0] = value;
                    b3WeldJoint_SetLinearHertz(joint, value);
                    b3Joint_WakeBodies(joint);
                }, 0.0f, 10.0f, 0.5f, 1),
                SampleControl.decimal("linear-damping", "Linear Damping", () -> linearDamping[0],
                        (Float value) -> {
                            linearDamping[0] = value;
                            b3WeldJoint_SetLinearDampingRatio(joint, value);
                            b3Joint_WakeBodies(joint);
                        }, 0.0f, 2.0f, 0.1f, 1),
                SampleControl.decimal("angular-hertz", "Angular Hertz", () -> angularHertz[0],
                        (Float value) -> {
                            angularHertz[0] = value;
                            b3WeldJoint_SetAngularHertz(joint, value);
                            b3Joint_WakeBodies(joint);
                        }, 0.0f, 10.0f, 0.5f, 1),
                SampleControl.decimal("angular-damping", "Angular Damping", () -> angularDamping[0],
                        (Float value) -> {
                            angularDamping[0] = value;
                            b3WeldJoint_SetAngularDampingRatio(joint, value);
                            b3Joint_WakeBodies(joint);
                        }, 0.0f, 2.0f, 0.1f, 1));
        return new SampleScene("weld-joint", world, body, null, controls);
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
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
