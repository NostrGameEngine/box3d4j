// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3ComputeQuatBetweenUnitVectors;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3Joint_GetAngularSeparation;
import static org.ngengine.box3d4j.B3.b3Joint_GetLinearSeparation;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Bricard Linkage sample from Box3D.
 */
final class BricardLinkage extends LiveSample {
    private final b3BodyId[] bodyIds = new b3BodyId[6];
    private final b3JointId[] jointIds = new b3JointId[6];

    static SampleScene create(WorldDebugHooks hooks) {
        return new BricardLinkage(hooks).scene("bricard-linkage", 1.0f / 60, 16);
    }

    private BricardLinkage(WorldDebugHooks hooks) {
        super(hooks);

        ground(20.0f);

        float a = 2.0f;
        float h = 0.1f;
        b3Vec3 origin = new b3Vec3(-0.5f * a, 4.0f, -0.5f * a);

        b3Vec3[] vertices = {
                new b3Vec3(0.0f, 0.0f, 0.0f),
                new b3Vec3(a, 0.0f, 0.0f),
                new b3Vec3(a, a, 0.0f),
                new b3Vec3(a, a, a),
                new b3Vec3(0.0f, a, a),
                new b3Vec3(0.0f, 0.0f, a),
        };

        b3Vec3[] axes = {
                b3Vec3_axisY,
                b3Vec3_axisZ,
                b3Vec3_axisX,
                b3Vec3_axisY,
                b3Vec3_axisZ,
                b3Vec3_axisX,
        };

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.filter.groupIndex = -1;

        b3Vec3[] centers = new b3Vec3[6];
        for (int i = 0; i < 6; ++i) {
            b3Vec3 p1 = vertices[i];
            b3Vec3 p2 = vertices[(i + 1) % 6];
            centers[i] = b3MulSV(0.5f, b3Add(p1, p2));

            b3Vec3 d = b3Sub(p2, p1);
            b3Vec3 extents = new b3Vec3(d.x != 0.0f ? 0.5f * a + h : h, d.y != 0.0f ? 0.5f * a + h : h,
                    d.z != 0.0f ? 0.5f * a + h : h);

            bodyDef.type = i == 0 ? b3_staticBody : b3_dynamicBody;
            b3Vec3 c = b3Add(origin, centers[i]);
            bodyDef.position = new b3Pos(c.x, c.y, c.z);
            bodyIds[i] = b3CreateBody(world, bodyDef);

            b3BoxHull box = b3MakeBoxHull(extents.x, extents.y, extents.z);
            b3CreateHullShape(bodyIds[i], shapeDef, box.base);
        }

        // Hinge i sits at vertex i between the bar ending there and the bar starting there
        for (int i = 0; i < 6; ++i) {
            int prev = (i + 5) % 6;
            b3Quat q = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisZ, axes[i]);

            b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
            jointDef.base.bodyIdA = bodyIds[prev];
            jointDef.base.bodyIdB = bodyIds[i];
            jointDef.base.localFrameA.p = b3Sub(vertices[i], centers[prev]);
            jointDef.base.localFrameA.q = q;
            jointDef.base.localFrameB.p = b3Sub(vertices[i], centers[i]);
            jointDef.base.localFrameB.q = q;
            jointDef.base.drawScale = 0.5f;
            jointDef.base.constraintHertz = 240.0f;
            jointDef.enableMotor = false;
            jointDef.maxMotorTorque = 1000.0f;
            jointIds[i] = b3CreateRevoluteJoint(world, jointDef);
        }
        focus(bodyIds[1]);
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        float linear = 0;
        float angular = 0;
        for (b3JointId id : jointIds) {
            linear = Math.max(linear, b3Joint_GetLinearSeparation(id));
            angular = Math.max(angular, b3Joint_GetAngularSeparation(id));
        }
        sink.text(new b3Pos(0, 7, 0), "Separation " + linear + " m, " + angular + " rad", b3_colorWhite);
    }
}
