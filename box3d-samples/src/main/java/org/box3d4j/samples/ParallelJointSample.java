package org.box3d4j.samples;

import org.box3d4j.*;

import java.util.List;

import static org.box3d4j.B3.*;

/** Direct setup and controls port of Joints / Parallel Spring. */
public final class ParallelJointSample {
    private ParallelJointSample() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 20.0f);
        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateHullShape(ground, shapeDef, transformedBox(20.0f, 5.0f, 0.1f, 0.0f, 5.0f, -20.0f));
        b3CreateHullShape(ground, shapeDef, transformedBox(20.0f, 5.0f, 0.1f, 0.0f, 5.0f, 20.0f));
        b3CreateHullShape(ground, shapeDef, transformedBox(0.1f, 5.0f, 20.0f, -20.0f, 5.0f, 0.0f));
        b3CreateHullShape(ground, shapeDef, transformedBox(0.1f, 5.0f, 20.0f, 20.0f, 5.0f, 0.0f));

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 4.0f, 0.0f);
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.25f * B3_PI);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(0.5f, 1.5f, 0.25f).base);

        float[] hertz = {10.0f}, damping = {0.7f};
        b3ParallelJointDef jointDef = b3DefaultParallelJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.bodyIdB = body;
        jointDef.base.localFrameA.q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
        jointDef.base.localFrameB.q = b3InvMulQuat(bodyDef.rotation, jointDef.base.localFrameA.q);
        jointDef.base.drawScale = 2.0f;
        jointDef.base.collideConnected = true;
        jointDef.hertz = hertz[0];
        jointDef.dampingRatio = damping[0];
        b3JointId joint = b3CreateParallelJoint(world, jointDef);
        List<SampleControl> controls = List.of(
            SampleControl.decimal("hertz", "Hertz", () -> hertz[0], value -> {
                hertz[0] = value; b3ParallelJoint_SetSpringHertz(joint, value); b3Joint_WakeBodies(joint);
            }, 0.0f, 5.0f, 0.5f, 1),
            SampleControl.decimal("damping", "Damping", () -> damping[0], value -> {
                damping[0] = value; b3ParallelJoint_SetSpringDampingRatio(joint, value); b3Joint_WakeBodies(joint);
            }, 0.0f, 2.0f, 0.1f, 1)
        );
        return new SampleScene("parallel-joint", world, body, null, controls);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static b3HullData transformedBox(float hx, float hy, float hz,
                                             float x, float y, float z) {
        return b3MakeTransformedBoxHull(hx, hy, hz,
            new b3Transform(new b3Vec3(x, y, z), b3Quat_identity)).base;
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
