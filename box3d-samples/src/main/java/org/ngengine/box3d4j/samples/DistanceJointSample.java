package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3DistanceJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct initial-state port of Joints / Distance Joint from {@code sample_joint.cpp}.
 */
public final class DistanceJointSample {
    private DistanceJointSample() {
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
        b3BodyId jointGround = b3CreateBody(world, b3DefaultBodyDef());

        float length = 1.0f;
        float yOffset = 20.0f;
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.25f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 20.0f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.angularDamping = 1.0f;
        bodyDef.position = new b3Pos(length, yOffset, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(body, shapeDef, sphere);

        b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
        jointDef.hertz = 5.0f;
        jointDef.dampingRatio = 0.5f;
        jointDef.length = length;
        jointDef.lowerSpringForce = -2000.0f;
        jointDef.upperSpringForce = 100.0f;
        jointDef.minLength = length;
        jointDef.maxLength = length;
        jointDef.enableSpring = false;
        jointDef.enableLimit = false;
        jointDef.base.bodyIdA = jointGround;
        jointDef.base.bodyIdB = body;
        jointDef.base.localFrameA.p = b3Body_GetLocalPoint(jointGround,
                new b3Pos(0.0f, yOffset, 0.0f));
        jointDef.base.localFrameB.p = b3Body_GetLocalPoint(body,
                new b3Pos(length, yOffset, 0.0f));
        b3CreateDistanceJoint(world, jointDef);
        return new SampleScene("distance-joint", world, body);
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
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
