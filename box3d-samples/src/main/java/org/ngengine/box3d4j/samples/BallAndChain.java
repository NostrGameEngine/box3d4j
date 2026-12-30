package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SphericalJointDef;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct multi-body setup port of Joints / Ball and Chain.
 */
public final class BallAndChain {
    private BallAndChain() {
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
        float linkRadius = 0.125f;
        float linkExtent = 0.5f;
        b3Capsule capsule = new b3Capsule(new b3Vec3(-linkExtent, 0.0f, 0.0f),
                new b3Vec3(linkExtent, 0.0f, 0.0f), linkRadius);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        int linkCount = 32;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3BodyId parent = ground;
        b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
        jointDef.base.localFrameA = new b3Transform(new b3Vec3(), b3Quat_identity);
        jointDef.base.localFrameB = new b3Transform(new b3Vec3(-linkExtent, 0.0f, 0.0f), b3Quat_identity);
        jointDef.enableMotor = true;
        jointDef.maxMotorTorque = 10.0f;
        for (int i = 0; i < linkCount; ++i) {
            bodyDef.position = new b3Pos((1.0f + 2.0f * i) * linkExtent, 0.0f, 0.0f);
            b3BodyId child = b3CreateBody(world, bodyDef);
            b3CreateCapsuleShape(child, shapeDef, capsule);
            jointDef.base.bodyIdA = parent;
            jointDef.base.bodyIdB = child;
            b3CreateSphericalJoint(world, jointDef);
            jointDef.base.localFrameA = new b3Transform(new b3Vec3(linkExtent, 0.0f, 0.0f), b3Quat_identity);
            parent = child;
        }
        float sphereRadius = 2.0f;
        bodyDef.position = new b3Pos(
                (1.0f + 2.0f * linkCount) * linkExtent + sphereRadius - linkExtent, 0.0f, 0.0f);
        b3BodyId ball = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(ball, shapeDef, new b3Sphere(new b3Vec3(), sphereRadius));
        jointDef.base.bodyIdA = parent;
        jointDef.base.bodyIdB = ball;
        jointDef.base.localFrameB = new b3Transform(new b3Vec3(-sphereRadius, 0.0f, 0.0f), b3Quat_identity);
        b3CreateSphericalJoint(world, jointDef);
        return new SampleScene("ball-and-chain", world, ball);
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
