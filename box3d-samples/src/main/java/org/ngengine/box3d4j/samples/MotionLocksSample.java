package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulseToCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateDistanceJoint;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultDistanceJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.B3;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3DistanceJointDef;
import org.ngengine.box3d4j.b3JointDef;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3PrismaticJointDef;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WeldJointDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup and lock controls port of Joints / Motion Locks.
 */
public final class MotionLocksSample {
    private MotionLocksSample() {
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
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3BodyId[] bodies = new b3BodyId[4];
        b3Pos position = new b3Pos(-12.5f, 10.0f, 0.0f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.enableSleep = false;
        b3BoxHull box = b3MakeBoxHull(1.0f, 1.0f, 0.5f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1.0f;
        float forceThreshold = 20000.0f;
        float torqueThreshold = 10000.0f;

        bodyDef.position = new b3Pos(position);
        bodies[0] = b3CreateBody(world, bodyDef);
        b3CreateHullShape(bodies[0], shapeDef, box.base);
        b3DistanceJointDef distance = b3DefaultDistanceJointDef();
        distance.base.bodyIdA = ground;
        distance.base.bodyIdB = bodies[0];
        distance.base.localFrameA.p = b3Body_GetLocalPoint(ground,
                new b3Pos(position.x, position.y + 3.0f, 0.0f));
        distance.base.localFrameB.p = b3Body_GetLocalPoint(bodies[0],
                new b3Pos(position.x, position.y + 1.0f, 0.0f));
        distance.length = 2.0f;
        configure(distance.base, forceThreshold, torqueThreshold, 0);
        b3CreateDistanceJoint(world, distance);

        position.x += 5.0f;
        bodyDef.position = new b3Pos(position);
        bodies[1] = b3CreateBody(world, bodyDef);
        b3CreateHullShape(bodies[1], shapeDef, box.base);
        b3Pos pivot = new b3Pos(position.x - 1.0f, position.y, 0.0f);
        b3PrismaticJointDef prismatic = b3DefaultPrismaticJointDef();
        prismatic.base.bodyIdA = ground;
        prismatic.base.bodyIdB = bodies[1];
        prismatic.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
        prismatic.base.localFrameB.p = b3Body_GetLocalPoint(bodies[1], pivot);
        configure(prismatic.base, forceThreshold, torqueThreshold, 1);
        b3CreatePrismaticJoint(world, prismatic);

        position.x += 5.0f;
        bodyDef.position = new b3Pos(position);
        bodies[2] = b3CreateBody(world, bodyDef);
        b3CreateHullShape(bodies[2], shapeDef, box.base);
        pivot = new b3Pos(position.x - 1.0f, position.y, 0.0f);
        b3RevoluteJointDef revolute = b3DefaultRevoluteJointDef();
        revolute.base.bodyIdA = ground;
        revolute.base.bodyIdB = bodies[2];
        revolute.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
        revolute.base.localFrameB.p = b3Body_GetLocalPoint(bodies[2], pivot);
        configure(revolute.base, forceThreshold, torqueThreshold, 2);
        b3CreateRevoluteJoint(world, revolute);

        position.x += 5.0f;
        bodyDef.position = new b3Pos(position);
        bodies[3] = b3CreateBody(world, bodyDef);
        b3CreateHullShape(bodies[3], shapeDef, box.base);
        pivot = new b3Pos(position.x - 1.0f, position.y, 0.0f);
        b3WeldJointDef weld = b3DefaultWeldJointDef();
        weld.base.bodyIdA = ground;
        weld.base.bodyIdB = bodies[3];
        weld.base.localFrameA.p = b3Body_GetLocalPoint(ground, pivot);
        weld.base.localFrameB.p = b3Body_GetLocalPoint(bodies[3], pivot);
        weld.angularHertz = 2.0f;
        weld.angularDampingRatio = 0.5f;
        configure(weld.base, forceThreshold, torqueThreshold, 3);
        b3CreateWeldJoint(world, weld);

        List<SampleControl> controls = new ArrayList<>();
        b3JointId[] locks = new b3JointId[bodies.length];
        boolean[] enabled = new boolean[4];
        String[] labels = { "Lock Linear X", "Lock Linear Y", "Lock Linear Z", "Lock Angular XY" };
        for (int index = 0; index < labels.length; ++index) {
            final int axis = index;
            controls.add(SampleControl.toggle("lock-" + index, labels[index],
                    () -> enabled[axis], (Boolean value) -> {
                        enabled[axis] = value;
                        for (int i = 0; i < bodies.length; i++) {
                            if (locks[i] != null) {
                                B3.b3DestroyJoint(locks[i], true);
                            }
                            locks[i] = enabled[0] || enabled[1] || enabled[2] || enabled[3]
                                    ? SampleMotionLock.create(ground, bodies[i], enabled[0], enabled[1],
                                            enabled[2], enabled[3], B3.b3Quat_identity)
                                    : null;
                            b3Body_SetAwake(bodies[i], true);
                        }
                    }));
        }
        controls.add(SampleControl.action("impulse", "Apply Impulse",
                () -> b3Body_ApplyLinearImpulseToCenter(bodies[0], new b3Vec3(100.0f, 0.0f, 0.0f), true)));
        return new SampleScene("motion-locks", world, bodies[0], null, controls);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void configure(b3JointDef def, float force, float torque, int userData) {
        def.forceThreshold = force;
        def.torqueThreshold = torque;
        def.collideConnected = true;
        def.userData = userData;
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
