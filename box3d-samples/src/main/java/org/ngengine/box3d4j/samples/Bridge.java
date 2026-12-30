package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_SetGravityScale;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3SphericalJointDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct dense suspension setup and control port of Joints / Bridge.
 */
public final class Bridge {
    private static final int COUNT = 150;

    private Bridge() {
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
        addGround(world, 60.0f);
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());

        float a = 0.125f;
        b3BoxHull box = b3MakeBoxHull(a, 0.125f, 0.5f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 20.0f;
        b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
        jointDef.base.constraintHertz = 1000.0f;
        jointDef.enableSpring = true;
        jointDef.hertz = 2.0f;
        jointDef.dampingRatio = 1.0f;
        float[] gravityScale = { 1.0f };
        float xbase = -160.0f * a;
        b3BodyId[] bodies = new b3BodyId[COUNT];
        b3BodyId previous = ground;

        for (int i = 0; i < COUNT; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(xbase + a * (1.0f + 2.0f * i), 20.0f, 0.0f);
            bodyDef.linearDamping = 0.1f;
            bodyDef.angularDamping = 0.1f;
            bodies[i] = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodies[i], shapeDef, box.base);
            connect(world, jointDef, previous, bodies[i],
                    new b3Pos(xbase + 2.0f * a * i, 20.0f, -0.5f));
            connect(world, jointDef, previous, bodies[i],
                    new b3Pos(xbase + 2.0f * a * i, 20.0f, 0.5f));
            previous = bodies[i];
        }
        connect(world, jointDef, previous, ground,
                new b3Pos(xbase + 2.0f * a * COUNT, 20.0f, -0.5f));
        connect(world, jointDef, previous, ground,
                new b3Pos(xbase + 2.0f * a * COUNT, 20.0f, 0.5f));

        SampleControl gravity = SampleControl.decimal("gravity-scale", "Gravity scale",
                () -> gravityScale[0], (Float value) -> {
                    gravityScale[0] = value;
                    for (b3BodyId body : bodies) {
                        b3Body_SetGravityScale(body, value);
                    }
                }, -1.0f, 1.0f, 0.1f, 1);
        return new SampleScene("bridge", world, bodies[COUNT / 2], null, List.of(gravity));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void connect(b3WorldId world, b3SphericalJointDef jointDef,
            b3BodyId bodyA, b3BodyId bodyB, b3Pos pivot) {
        jointDef.base.bodyIdA = bodyA;
        jointDef.base.bodyIdB = bodyB;
        jointDef.base.localFrameA.p = b3Body_GetLocalPoint(bodyA, pivot);
        jointDef.base.localFrameB.p = b3Body_GetLocalPoint(bodyB, pivot);
        b3CreateSphericalJoint(world, jointDef);
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
