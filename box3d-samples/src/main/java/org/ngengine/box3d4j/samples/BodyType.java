package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_Disable;
import static org.ngengine.box3d4j.B3.b3Body_Enable;
import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetType;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreatePrismaticJoint;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultPrismaticJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MakeTransformedBoxHull;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_kinematicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3PrismaticJointDef;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct default-state setup port of Bodies / Body Type from {@code sample_bodies.cpp}.
 */
public final class BodyType {
    private BodyType() {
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
        b3BodyId ground = addGround(world, 20.0f);
        int[] type = { b3_dynamicBody };
        boolean[] enabled = { true };

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(-2.0f, 3.0f, 0.0f);
        bodyDef.name = "attach1";
        b3BodyId attachment = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1.0f;
        b3CreateHullShape(attachment, shapeDef, b3MakeBoxHull(0.5f, 2.0f, 0.5f).base);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = type[0];
        bodyDef.isEnabled = enabled[0];
        bodyDef.position = new b3Pos(3.0f, 3.0f, 0.0f);
        bodyDef.name = "attach2";
        b3BodyId secondAttachment = b3CreateBody(world, bodyDef);
        shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1.0f;
        b3CreateHullShape(secondAttachment, shapeDef, b3MakeBoxHull(0.5f, 2.0f, 0.5f).base);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = type[0];
        bodyDef.isEnabled = enabled[0];
        bodyDef.position = new b3Pos(-4.0f, 5.0f, 0.0f);
        bodyDef.name = "platform";
        b3BodyId platform = b3CreateBody(world, bodyDef);
        b3BoxHull platformBox = b3MakeTransformedBoxHull(0.5f, 4.0f, 0.5f,
                new b3Transform(new b3Vec3(4.0f, 0.0f, 0.0f),
                        b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI)));
        shapeDef = b3DefaultShapeDef();
        shapeDef.density = 2.0f;
        b3CreateHullShape(platform, shapeDef, platformBox.base);

        b3RevoluteJointDef revoluteDef = b3DefaultRevoluteJointDef();
        b3Pos pivot = new b3Pos(-2.0f, 5.0f, 0.0f);
        revoluteDef.base.bodyIdA = attachment;
        revoluteDef.base.bodyIdB = platform;
        revoluteDef.base.localFrameA.p = b3Body_GetLocalPoint(attachment, pivot);
        revoluteDef.base.localFrameB.p = b3Body_GetLocalPoint(platform, pivot);
        revoluteDef.maxMotorTorque = 50.0f;
        revoluteDef.enableMotor = true;
        b3CreateRevoluteJoint(world, revoluteDef);

        pivot = new b3Pos(3.0f, 5.0f, 0.0f);
        revoluteDef.base.bodyIdA = secondAttachment;
        revoluteDef.base.bodyIdB = platform;
        revoluteDef.base.localFrameA.p = b3Body_GetLocalPoint(secondAttachment, pivot);
        revoluteDef.base.localFrameB.p = b3Body_GetLocalPoint(platform, pivot);
        b3CreateRevoluteJoint(world, revoluteDef);

        b3PrismaticJointDef prismaticDef = b3DefaultPrismaticJointDef();
        b3Pos anchor = new b3Pos(0.0f, 5.0f, 0.0f);
        prismaticDef.base.bodyIdA = ground;
        prismaticDef.base.bodyIdB = platform;
        prismaticDef.base.localFrameA.p = b3Body_GetLocalPoint(ground, anchor);
        prismaticDef.base.localFrameB.p = b3Body_GetLocalPoint(platform, anchor);
        prismaticDef.maxMotorForce = 1000.0f;
        prismaticDef.motorSpeed = 0.0f;
        prismaticDef.enableMotor = true;
        prismaticDef.lowerTranslation = -10.0f;
        prismaticDef.upperTranslation = 10.0f;
        prismaticDef.enableLimit = true;
        b3CreatePrismaticJoint(world, prismaticDef);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(-3.0f, 8.0f, 0.0f);
        bodyDef.name = "crate1";
        b3BodyId payload = b3CreateBody(world, bodyDef);
        shapeDef = b3DefaultShapeDef();
        shapeDef.density = 2.0f;
        b3CreateHullShape(payload, shapeDef, b3MakeBoxHull(0.75f, 0.75f, 0.75f).base);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = type[0];
        bodyDef.isEnabled = enabled[0];
        bodyDef.position = new b3Pos(2.0f, 8.0f, 0.0f);
        bodyDef.name = "crate2";
        b3BodyId secondPayload = b3CreateBody(world, bodyDef);
        shapeDef = b3DefaultShapeDef();
        shapeDef.density = 2.0f;
        b3CreateHullShape(secondPayload, shapeDef, b3MakeBoxHull(0.75f, 0.75f, 0.75f).base);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = type[0];
        bodyDef.isEnabled = enabled[0];
        bodyDef.position = new b3Pos(8.0f, 0.2f, 0.0f);
        bodyDef.name = "debris";
        b3BodyId touchingBody = b3CreateBody(world, bodyDef);
        shapeDef = b3DefaultShapeDef();
        shapeDef.density = 2.0f;
        b3CreateCapsuleShape(touchingBody, shapeDef,
                new b3Capsule(new b3Vec3(), new b3Vec3(1.0f, 0.0f, 0.0f), 0.25f));

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = type[0];
        bodyDef.isEnabled = enabled[0];
        bodyDef.position = new b3Pos(-8.0f, 12.0f, 0.0f);
        bodyDef.gravityScale = 0.0f;
        bodyDef.name = "floater";
        b3BodyId floatingBody = b3CreateBody(world, bodyDef);
        shapeDef = b3DefaultShapeDef();
        shapeDef.density = 2.0f;
        b3CreateSphereShape(floatingBody, shapeDef,
                new b3Sphere(new b3Vec3(0.0f, 0.5f, 0.0f), 0.25f));
        float speed = 3.0f;
        SampleScene.StepHook stepHook = (float timeStep) -> {
            if (type[0] != b3_kinematicBody) {
                return;
            }
            b3Pos p = b3Body_GetPosition(platform);
            b3Vec3 v = b3Body_GetLinearVelocity(platform);
            if ((p.x < -14.0f && v.x < 0.0f) || (p.x > 6.0f && v.x > 0.0f)) {
                v.x = -v.x;
                b3Body_SetLinearVelocity(platform, v);
            }
        };
        SampleControl bodyType = SampleControl.choice("body-type", "Body Type",
                new String[] { "Static", "Kinematic", "Dynamic" },
                () -> type[0], (int choice) -> {
                    type[0] = choice;
                    b3Body_SetType(platform, choice);
                    b3Body_SetType(secondAttachment, choice);
                    b3Body_SetType(secondPayload, choice);
                    b3Body_SetType(touchingBody, choice);
                    b3Body_SetType(floatingBody, choice);
                    if (choice == b3_kinematicBody) {
                        b3Body_SetLinearVelocity(platform, new b3Vec3(-speed, 0.0f, 0.0f));
                        b3Body_SetAngularVelocity(platform, new b3Vec3());
                        b3Body_SetLinearVelocity(secondAttachment, new b3Vec3());
                        b3Body_SetAngularVelocity(secondAttachment, new b3Vec3());
                    }
                });
        SampleControl enable = SampleControl.toggle("enable", "Enable", () -> enabled[0], (Boolean value) -> {
            enabled[0] = value;
            if (value) {
                b3Body_Enable(attachment);
                b3Body_Enable(secondPayload);
                b3Body_Enable(floatingBody);
            } else {
                b3Body_Disable(attachment);
                b3Body_Disable(secondPayload);
                b3Body_Disable(floatingBody);
            }
        });
        return new SampleScene("body-type", world, platform, stepHook, List.of(bodyType, enable));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static b3BodyId addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
        return ground;
    }
}
