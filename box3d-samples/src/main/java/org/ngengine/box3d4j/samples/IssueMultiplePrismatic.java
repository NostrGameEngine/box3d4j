package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3PrismaticJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of Issues / Multiple Prismatic.
 */
public final class IssueMultiplePrismatic {
    private IssueMultiplePrismatic() {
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
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3HullData box = b3MakeBoxHull(0.5f, 0.5f, 0.5f).base;
        b3PrismaticJointDef jointDef = b3DefaultPrismaticJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.localFrameA.p = new b3Vec3();
        jointDef.base.localFrameB.p = new b3Vec3(0.0f, -0.6f, 0.0f);
        jointDef.base.drawScale = 2.0f;
        jointDef.base.constraintHertz = 240.0f;
        jointDef.lowerTranslation = -6.0f;
        jointDef.upperTranslation = 6.0f;
        jointDef.enableLimit = true;
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < 6; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(0.0f, 0.6f + 1.2f * i, 0.0f);
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body, shapeDef, box);
            jointDef.base.bodyIdB = body;
            b3CreatePrismaticJoint(world, jointDef);
            jointDef.base.bodyIdA = body;
            jointDef.base.localFrameA.p = new b3Vec3(0.0f, 0.6f, 0.0f);
            copy(focus, body);
        }
        return new SampleScene("issue-multiple-prismatic", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void copy(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }
}
