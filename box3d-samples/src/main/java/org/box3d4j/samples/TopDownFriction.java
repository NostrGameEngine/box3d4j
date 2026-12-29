package org.box3d4j.samples;

import org.box3d4j.*;

import java.util.List;

import static org.box3d4j.B3.*;

/** Direct dense setup and explosion control port of Joints / Top Down Friction. */
public final class TopDownFriction {
    private TopDownFriction() {
    }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3ShapeDef wallDef = b3DefaultShapeDef();
        b3CreateHullShape(ground, wallDef, box(10.0f, 0.5f, 4.0f, 0.0f, 0.0f, 0.0f));
        b3CreateHullShape(ground, wallDef, box(0.5f, 10.0f, 4.0f, -10.0f, 10.0f, 0.0f));
        b3CreateHullShape(ground, wallDef, box(0.5f, 10.0f, 4.0f, 10.0f, 10.0f, 0.0f));
        b3CreateHullShape(ground, wallDef, box(10.0f, 0.5f, 4.0f, 0.0f, 20.0f, 0.0f));

        b3MotorJointDef jointDef = b3DefaultMotorJointDef();
        jointDef.base.bodyIdA = ground;
        jointDef.base.collideConnected = true;
        jointDef.maxVelocityForce = 1000.0f;
        jointDef.maxVelocityTorque = 1000.0f;
        b3Capsule capsule = new b3Capsule(new b3Vec3(-0.25f, 0.0f, 0.0f),
            new b3Vec3(0.25f, 0.0f, 0.0f), 0.25f);
        b3Sphere sphere = new b3Sphere(new b3Vec3(), 0.35f);
        b3BoxHull cube = b3MakeBoxHull(0.35f, 0.35f, 0.35f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.gravityScale = 0.0f;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.restitution = 0.8f;
        b3BodyId focus = null;
        float x = -5.0f, y = 15.0f;
        int n = 10;
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                bodyDef.position = new b3Pos(x, y, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                if (focus == null) focus = body;
                int remainder = (n * i + j) % 4;
                if (remainder == 0) b3CreateCapsuleShape(body, shapeDef, capsule);
                else if (remainder == 1) b3CreateSphereShape(body, shapeDef, sphere);
                else b3CreateHullShape(body, shapeDef, cube.base);
                jointDef.base.bodyIdB = body;
                b3CreateMotorJoint(world, jointDef);
                x += 1.0f;
            }
            x = -5.0f;
            y -= 1.0f;
        }
        SampleControl explode = SampleControl.action("explode", "Explode", () -> {
            b3ExplosionDef def = b3DefaultExplosionDef();
            def.position = new b3Pos(0.0f, 10.0f, 0.0f);
            def.radius = 10.0f;
            def.falloff = 5.0f;
            def.impulsePerArea = 10000.0f;
            b3World_Explode(world, def);
        });
        return new SampleScene("top-down-friction", world, focus, null, List.of(explode));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static b3HullData box(float hx, float hy, float hz, float x, float y, float z) {
        return b3MakeTransformedBoxHull(hx, hy, hz,
            new b3Transform(new b3Vec3(x, y, z), b3Quat_identity)).base;
    }
}
