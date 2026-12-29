package org.box3d4j.samples;

import org.box3d4j.*;

import java.util.List;

import static org.box3d4j.B3.*;

/** Direct setup and controls port of Joints / Weld. */
public final class WeldJointSample {
    private WeldJointSample() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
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
        float[] linearHertz = {0.0f}, linearDamping = {0.0f};
        float[] angularHertz = {2.0f}, angularDamping = {0.7f};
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
            SampleControl.decimal("linear-hertz", "Linear Hertz", () -> linearHertz[0], value -> {
                linearHertz[0] = value; b3WeldJoint_SetLinearHertz(joint, value); b3Joint_WakeBodies(joint);
            }, 0.0f, 10.0f, 0.5f, 1),
            SampleControl.decimal("linear-damping", "Linear Damping", () -> linearDamping[0], value -> {
                linearDamping[0] = value; b3WeldJoint_SetLinearDampingRatio(joint, value); b3Joint_WakeBodies(joint);
            }, 0.0f, 2.0f, 0.1f, 1),
            SampleControl.decimal("angular-hertz", "Angular Hertz", () -> angularHertz[0], value -> {
                angularHertz[0] = value; b3WeldJoint_SetAngularHertz(joint, value); b3Joint_WakeBodies(joint);
            }, 0.0f, 10.0f, 0.5f, 1),
            SampleControl.decimal("angular-damping", "Angular Damping", () -> angularDamping[0], value -> {
                angularDamping[0] = value; b3WeldJoint_SetAngularDampingRatio(joint, value); b3Joint_WakeBodies(joint);
            }, 0.0f, 2.0f, 0.1f, 1)
        );
        return new SampleScene("weld-joint", world, body, null, controls);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef(); def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
