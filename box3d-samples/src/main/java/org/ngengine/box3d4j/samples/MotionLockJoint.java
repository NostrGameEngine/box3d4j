// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_ApplyAngularImpulse;
import static org.ngengine.box3d4j.B3.b3Body_ApplyLinearImpulseToCenter;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetMassData;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMotionLockJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultMotionLockJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3Joint_GetLinearSeparation;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MulSM;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MassData;
import org.ngengine.box3d4j.b3MotionLockJointDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Motion Lock Joint sample from Box3D.
 */
final class MotionLockJoint extends LiveSample {
    private static final int COUNT = 4;
    private final b3BodyId[] bodyIds = new b3BodyId[COUNT];
    private final b3JointId[] jointIds = new b3JointId[COUNT];
    private b3BodyId sphereId;

    static SampleScene create(WorldDebugHooks hooks) {
        return new MotionLockJoint(hooks).scene("motion-lock-joint");
    }

    private MotionLockJoint(WorldDebugHooks hooks) {
        super(hooks);

        b3BodyId groundId = ground(20.0f);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(1.0f, 0.5f, 0.25f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.enableSleep = false;

        for (int i = 0; i < COUNT; ++i) {
            b3Pos position = new b3Pos(-9.0f + 6.0f * i, 4.0f, 0.0f);
            bodyDef.name = new String[] {"point-point", "point-line x", "point-plane xz", "planar xy"}[i];
            bodyDef.position = position;
            bodyIds[i] = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyIds[i], shapeDef, box.base);

            b3MotionLockJointDef jointDef = b3DefaultMotionLockJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = bodyIds[i];
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(groundId, position);
            jointDef.base.collideConnected = true;
            jointDef.lockLinearX = (i == 0);
            jointDef.lockLinearY = (i != 3);
            jointDef.lockLinearZ = (i != 2);
            jointDef.lockAngularXY = (i == 3);
            jointIds[i] = b3CreateMotionLockJoint(world, jointDef);
        }

        {
            b3Pos position = new b3Pos(0.0f, 8.0f, 6.0f);
            bodyDef.name = "spin z";
            bodyDef.position = position;
            b3BodyId platformId = b3CreateBody(world, bodyDef);
            b3BoxHull platform = b3MakeBoxHull(2.0f, 0.05f, 0.5f);
            b3CreateHullShape(platformId, shapeDef, platform.base);

            b3MassData massData = b3Body_GetMassData(platformId);
            massData.inertia = b3MulSM(1.0f / massData.mass, massData.inertia);
            massData.mass = 1.0f;
            b3Body_SetMassData(platformId, massData);

            b3MotionLockJointDef jointDef = b3DefaultMotionLockJointDef();
            jointDef.base.bodyIdA = groundId;
            jointDef.base.bodyIdB = platformId;
            jointDef.base.localFrameA.p = b3Body_GetLocalPoint(groundId, position);
            jointDef.lockLinearX = true;
            jointDef.lockLinearY = true;
            jointDef.lockLinearZ = true;
            jointDef.lockAngularXY = true;
            b3CreateMotionLockJoint(world, jointDef);

            bodyDef.name = null;
            bodyDef.position = new b3Pos(0.0f, 9.0f, 6.0f);
            sphereId = b3CreateBody(world, bodyDef);
            b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.5f);
            b3CreateSphereShape(sphereId, shapeDef, sphere);

            massData = b3Body_GetMassData(sphereId);
            massData.inertia = b3MulSM(10.0f / massData.mass, massData.inertia);
            massData.mass = 10.0f;
            b3Body_SetMassData(sphereId, massData);
        }
        focus(bodyIds[0]);
        controls.add(SampleControl.action("impulse", "Apply impulse", () -> {
            for (b3BodyId id : bodyIds) {
                b3Body_ApplyLinearImpulseToCenter(id, new b3Vec3(5, 5, 5), true);
                b3Body_ApplyAngularImpulse(id, new b3Vec3(2, 2, 2), true);
            }
        }));
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        for (int i = 0; i < COUNT; i++) {
            sink.text(b3Body_GetPosition(bodyIds[i]), "Gap " + b3Joint_GetLinearSeparation(jointIds[i]),
                    b3_colorWhite);
        }
        b3Pos p = b3Body_GetPosition(sphereId);
        sink.text(p, "Gap " + (p.y - 8.55f), b3_colorWhite);
    }
}
