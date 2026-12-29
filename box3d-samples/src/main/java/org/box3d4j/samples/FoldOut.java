package org.box3d4j.samples;

import org.box3d4j.*;
import static org.box3d4j.B3.*;

/**
 * Direct physics setup from upstream Joints / Fold Out.
 */
public final class FoldOut {
    private FoldOut() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) hooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);

        float halfLength = 2, spacing = 1;
        b3HullData box = b3MakeBoxHull(halfLength, 0.1f, 0.25f).base;
        b3Quat axis = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, b3Vec3_axisY);
        b3RevoluteJointDef joint = b3DefaultRevoluteJointDef();
        joint.base.localFrameA.p = new b3Vec3(-halfLength, 1, 0);
        joint.base.localFrameA.q = axis; joint.base.localFrameB.q = axis;
        joint.base.drawScale = 0.5f; joint.base.constraintHertz = 240;
        joint.enableMotor = true; joint.maxMotorTorque = 1000;
        b3BodyId previous = SampleGround.create(world, 20);
        b3BodyDef body = b3DefaultBodyDef(); body.type = b3_dynamicBody;
        body.position.y = 0.5f * spacing;
        b3ShapeDef shape = b3DefaultShapeDef(); shape.density *= 2;
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < 6; ++i) {
            b3BodyId id = b3CreateBody(world, body); b3CreateHullShape(id, shape, box);
            float x = (i & 1) != 0 ? halfLength : -halfLength;
            joint.base.bodyIdA = previous; joint.base.bodyIdB = id;
            joint.base.localFrameB.p = new b3Vec3(x, -0.5f * spacing, 0);
            b3CreateRevoluteJoint(world, joint);
            body.position.y += spacing;
            joint.base.localFrameA.p = new b3Vec3(-x, 0.5f * spacing, 0);
            previous = id; focus = id;
        }
        return new SampleScene("fold-out", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }
}
