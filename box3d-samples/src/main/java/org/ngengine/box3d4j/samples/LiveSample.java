// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetRotation;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3Body_SetFixedRotation;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMotionLockJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotionLockJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3InvMulQuat;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3_nullJointId;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MotionLockJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Shared setup for scenes that keep state between debugger frames.
 */
abstract class LiveSample {
    final b3WorldId world;
    final List<SampleControl> controls = new ArrayList<>();
    final SampleRandom random = new SampleRandom(12345);
    private final b3BodyId focus = new b3BodyId();

    LiveSample(WorldDebugHooks hooks) {
        this(hooks, b3DefaultWorldDef());
    }

    LiveSample(WorldDebugHooks hooks, b3WorldDef def) {
        if (hooks != null) {
            hooks.applyTo(def);
        }
        world = b3CreateWorld(def);
    }

    final SampleScene scene(String name) {
        return new SampleScene(
                name, world, focus, this::before, this::after, controls, true, null, this::draw);
    }

    final SampleScene scene(String name, float timeStep, int subSteps) {
        return new SampleScene(name, world, focus, this::before, this::after, controls, true, null,
                this::draw, null, timeStep, subSteps);
    }

    final SampleScene preview(String name, float radius) {
        b3AABB bounds = new b3AABB(new b3Vec3(-radius, -radius, -radius), new b3Vec3(radius, radius, radius));
        return new SampleScene(name, world, focus, this::before, this::after, controls, false, null,
                this::draw, () -> bounds);
    }

    final void focus(b3BodyId id) {
        focus.index1 = id.index1;
        focus.world0 = id.world0;
        focus.generation = id.generation;
    }

    final b3BodyId body(int type, b3Pos position) {
        b3BodyDef def = b3DefaultBodyDef();
        def.type = type;
        def.position = position;
        return b3CreateBody(world, def);
    }

    final b3BodyId box(int type, b3Pos position, float x, float y, float z) {
        b3BodyId id = body(type, position);
        b3CreateHullShape(id, b3DefaultShapeDef(), b3MakeBoxHull(x, y, z).base);
        return id;
    }

    final b3BodyId ground(float halfWidth) {
        return box(b3_staticBody, new b3Pos(0, -1, 0), halfWidth, 1, halfWidth);
    }

    void before(float dt) {
    }

    void after(float dt) {
    }

    void draw(SampleOverlay.Sink sink) {
    }

    private b3BodyId lockGround;

    final b3JointId lock(b3BodyId bodyId, boolean x, boolean y, boolean z, int rotation) {
        // Fixed rotation is a zero inverse inertia on the body, not a constraint
        b3Body_SetFixedRotation(bodyId, rotation == 4);

        b3MotionLockJointDef jointDef = b3DefaultMotionLockJointDef();
        jointDef.lockLinearX = x;
        jointDef.lockLinearY = y;
        jointDef.lockLinearZ = z;

        // The joint locks rotation to the z axis of its frame, so aim that axis along the free world axis and
        // carry the linear locks along to the frame axes that land on each world axis.
        b3Quat frameQ = b3Quat_identity;
        if (rotation == 1 || rotation == 2 || rotation == 3) {
            jointDef.lockAngularXY = true;

            if (rotation == 1) {
                frameQ = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.5f * B3_PI);
                jointDef.lockLinearX = z;
                jointDef.lockLinearZ = x;
            } else if (rotation == 2) {
                frameQ = b3MakeQuatFromAxisAngle(b3Vec3_axisX, -0.5f * B3_PI);
                jointDef.lockLinearY = z;
                jointDef.lockLinearZ = y;
            }
        }

        if (jointDef.lockLinearX == false && jointDef.lockLinearY == false && jointDef.lockLinearZ == false
                && jointDef.lockAngularXY == false) {
            return b3_nullJointId;
        }

        if (lockGround == null) {
            lockGround = body(b3_staticBody, new b3Pos());
        }
        jointDef.base.bodyIdA = lockGround;
        jointDef.base.bodyIdB = bodyId;
        jointDef.base.localFrameA.q = b3InvMulQuat(b3Body_GetRotation(lockGround), frameQ);
        jointDef.base.localFrameA.p = b3Body_GetLocalPoint(lockGround, b3Body_GetWorldCenter(bodyId));
        jointDef.base.localFrameB.q = b3InvMulQuat(b3Body_GetRotation(bodyId), frameQ);
        jointDef.base.localFrameB.p = b3Body_GetLocalCenter(bodyId);

        return b3CreateMotionLockJoint(world, jointDef);
    }
}
