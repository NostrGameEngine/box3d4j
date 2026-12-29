package org.box3d4j.samples;

import org.box3d4j.*;

import java.util.List;

import static org.box3d4j.B3.*;

/** Direct setup and per-step port of Bodies / Disable from {@code sample_bodies.cpp}. */
public final class DisableBody {
    private static final int LINK_COUNT = 4;

    private DisableBody() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        addGround(world, 20.0f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        float linkRadius = 0.1f;
        float linkLength = 5.0f * linkRadius;
        b3Capsule capsule = new b3Capsule(new b3Vec3(),
            new b3Vec3(0.0f, -linkLength, 0.0f), linkRadius);
        b3BodyId[] bodyIds = new b3BodyId[LINK_COUNT];
        b3BodyId parent = null;
        for (int link = 0; link < LINK_COUNT; ++link) {
            bodyDef.position = new b3Pos(0.0f, (LINK_COUNT - link) * linkLength + 1.0f, 0.0f);
            bodyDef.type = parent == null ? b3_kinematicBody : b3_dynamicBody;
            b3BodyId child = b3CreateBody(world, bodyDef);
            b3CreateCapsuleShape(child, shapeDef, capsule);
            bodyIds[link] = child;
            if (parent != null) {
                b3WeldJointDef jointDef = b3DefaultWeldJointDef();
                jointDef.base.bodyIdA = parent;
                jointDef.base.bodyIdB = child;
                jointDef.base.localFrameA.p = new b3Vec3(0.0f, -linkLength, 0.0f);
                jointDef.angularHertz = 10.0f;
                jointDef.angularDampingRatio = 1.0f;
                b3CreateWeldJoint(world, jointDef);
            }
            parent = child;
        }

        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(3.0f, 3.0f, 0.0f);
        b3BodyId ball = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(ball, shapeDef, new b3Sphere(new b3Vec3(), 0.5f));

        b3BodyId impulseBody = bodyIds[2];
        SampleControl linkEnabled = SampleControl.toggle("enable-link", "Enable Link",
            () -> b3Body_IsEnabled(impulseBody), value -> {
                if (value) b3Body_Enable(impulseBody);
                else b3Body_Disable(impulseBody);
            });
        SampleControl ballEnabled = SampleControl.toggle("enable-ball", "Enable Ball",
            () -> b3Body_IsEnabled(ball), value -> {
                if (value) b3Body_Enable(ball);
                else b3Body_Disable(ball);
            });
        return new SampleScene("disable-body", world, impulseBody,
            timeStep -> b3Body_ApplyLinearImpulseToCenter(impulseBody,
                new b3Vec3(0.0f, 0.1f, 0.0f), true),
            List.of(linkEnabled, ballEnabled));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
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
