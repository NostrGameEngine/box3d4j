package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateFilterJoint;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultFilterJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_SetTargetAngle;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyWind;
import static org.ngengine.box3d4j.B3.b3Sin;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3FilterJointDef;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct articulated wing setup and post-step wind controller port of Shapes / Wind Flap.
 */
public final class WindFlap {
    private WindFlap() {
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
        addGround(world, 50.0f);
        float a = 0.4f;
        b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, 0.0f, -a),
                new b3Vec3(0.0f, 0.0f, a), 0.25f * a);
        b3Transform transform = new b3Transform(new b3Vec3(),
                b3MakeQuatFromAxisAngle(b3Vec3_axisX, 0.1f));
        b3BoxHull box1 = b3MakeTransformedBoxHull(2.0f * a, 0.01f, a, transform);
        b3BoxHull box2 = b3MakeTransformedBoxHull(2.0f * a, 0.01f, a, transform);
        float y = 20.0f;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        shapeDef.density = 5.0f;
        bodyDef.position = new b3Pos(-2.0f * a, y, 0.0f);
        b3BodyId wing1 = b3CreateBody(world, bodyDef);
        b3ShapeId shape1 = b3CreateHullShape(wing1, shapeDef, box1.base);
        bodyDef.position = new b3Pos(2.0f * a, y, 0.0f);
        b3BodyId wing2 = b3CreateBody(world, bodyDef);
        b3ShapeId shape2 = b3CreateHullShape(wing2, shapeDef, box2.base);
        bodyDef.position = new b3Pos(0.0f, y, 0.0f);
        b3BodyId torso = b3CreateBody(world, bodyDef);
        shapeDef.density = 10.0f;
        b3CreateCapsuleShape(torso, shapeDef, capsule);

        b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
        jointDef.base.drawScale = 0.1f;
        jointDef.base.bodyIdA = torso;
        jointDef.base.localFrameA.p = new b3Vec3();
        jointDef.base.bodyIdB = wing1;
        jointDef.base.localFrameB.p = new b3Vec3(2.0f * a, 0.0f, 0.0f);
        jointDef.enableSpring = true;
        jointDef.hertz = 6.0f;
        jointDef.dampingRatio = 0.5f;
        jointDef.enableLimit = true;
        jointDef.lowerAngle = -30.0f * B3_PI / 180.0f;
        jointDef.upperAngle = 30.0f * B3_PI / 180.0f;
        b3JointId joint1 = b3CreateRevoluteJoint(world, jointDef);
        jointDef.base.bodyIdB = wing2;
        jointDef.base.localFrameB.p = new b3Vec3(-2.0f * a, 0.0f, 0.0f);
        b3JointId joint2 = b3CreateRevoluteJoint(world, jointDef);
        b3FilterJointDef filterDef = b3DefaultFilterJointDef();
        filterDef.base.bodyIdA = wing1;
        filterDef.base.bodyIdB = wing2;
        b3CreateFilterJoint(world, filterDef);
        float[] time = { 0.0f };
        SampleScene.StepHook afterStep = (float timeStep) -> {
            b3Shape_ApplyWind(shape1, b3Vec3_zero, 1.0f, 2.0f, false);
            b3Shape_ApplyWind(shape2, b3Vec3_zero, 1.0f, 2.0f, false);
            float angle = b3Sin(10.0f * time[0]);
            b3RevoluteJoint_SetTargetAngle(joint1, angle);
            b3RevoluteJoint_SetTargetAngle(joint2, -angle);
            time[0] += timeStep;
        };
        return new SampleScene("wind-flap", world, torso, null, afterStep, List.of());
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
