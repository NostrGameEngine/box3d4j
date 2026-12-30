// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_ApplyForceToCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMotionLockJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotionLockJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3Joint_GetLinearSeparation;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MotionLockJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Far Motion Lock sample from Box3D.
 */
final class FarMotionLock extends LiveSample {
    private static final int COUNT = 4;
    private float offsetKilometers;
    private int stepIndex;
    private final b3BodyId[] bodyIds = new b3BodyId[COUNT];
    private final b3JointId[] jointIds = new b3JointId[COUNT];
    private final float[] maxSeparation = new float[COUNT];
    private b3BodyId groundId;

    static SampleScene create(WorldDebugHooks hooks) {
        return new FarMotionLock(hooks).scene("far-motion-lock");
    }

    private FarMotionLock(WorldDebugHooks hooks) {
        super(hooks);
        build();
        controls.add(SampleControl.decimal(
                "offsetKilometers", "Offset (km)", () -> offsetKilometers, (Float value) -> {
                    offsetKilometers = value;
                    build();
                }, 0, 10000, 10, 0));
    }

    private void build() {
        if (groundId != null) {
            for (b3BodyId id : bodyIds) {
                b3DestroyBody(id);
            }
            b3DestroyBody(groundId);
        }
        // Every coordinate is an integer number of meters so the ground's float anchors are exact at 1e7
        float offset = 1000.0f * offsetKilometers;
        b3Pos base = new b3Pos(offset, offset, offset);

        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.name = "ground";
        groundId = b3CreateBody(world, groundDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.enableSleep = false;

        for (int i = 0; i < COUNT; ++i) {
            b3Pos anchor = b3OffsetPos(base, new b3Vec3(-6.0f + 4.0f * i, 0.0f, 0.0f));
            bodyDef.position =
                    b3OffsetPos(anchor, b3Neg((i == 2 ? new b3Vec3(0.5f, 0.5f, 0.5f) : b3Vec3_zero)));
            bodyIds[i] = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyIds[i], shapeDef, box.base);

            b3MotionLockJointDef jointDef = b3DefaultMotionLockJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = bodyIds[i];
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(groundId, anchor);
            jointDef.base.localFrameB.p = (i == 2 ? new b3Vec3(0.5f, 0.5f, 0.5f) : b3Vec3_zero);
            jointDef.lockLinearX = (i == 0 || i == 2);
            jointDef.lockLinearY = (i != 3);
            jointDef.lockLinearZ = (i >= 2);
            jointDef.lockAngularXY = (i == 3);
            jointIds[i] = b3CreateMotionLockJoint(world, jointDef);

            maxSeparation[i] = 0.0f;
        }

        stepIndex = 0;
        focus(bodyIds[0]);
    }

    @Override
    void before(float dt) {
        if (dt > 0) {
            float push = 2 * (float) Math.cos(stepIndex++ / 60.0f);
            for (b3BodyId id : bodyIds) {
                b3Body_ApplyForceToCenter(id, new b3Vec3(push, 0, -push), true);
            }
        }
    }

    @Override
    void after(float dt) {
        for (int i = 0; i < COUNT; i++) {
            maxSeparation[i] = Math.max(maxSeparation[i], b3Joint_GetLinearSeparation(jointIds[i]));
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        for (int i = 0; i < COUNT; i++) {
            sink.text(b3Body_GetPosition(bodyIds[i]), "Max gap " + maxSeparation[i], b3_colorWhite);
        }
    }
}
