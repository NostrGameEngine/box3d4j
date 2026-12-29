package org.box3d4j.samples;

import org.box3d4j.*;

import static org.box3d4j.B3.*;

/** Direct setup port of Joints / Filter from {@code sample_joint.cpp}. */
public final class FilterJointSample {
    private FilterJointSample() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 20.0f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(2.0f, 4.0f, 0.0f);
        b3BodyId bodyA = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
        b3CreateHullShape(bodyA, shapeDef, box.base);
        bodyDef.position = new b3Pos(-2.0f, 4.0f, 0.0f);
        b3BodyId bodyB = b3CreateBody(world, bodyDef);
        b3CreateHullShape(bodyB, shapeDef, box.base);
        b3FilterJointDef jointDef = b3DefaultFilterJointDef();
        jointDef.base.bodyIdA = bodyA;
        jointDef.base.bodyIdB = bodyB;
        b3CreateFilterJoint(world, jointDef);
        return new SampleScene("filter-joint", world, bodyA);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
