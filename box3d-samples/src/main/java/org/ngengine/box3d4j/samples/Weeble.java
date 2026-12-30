package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AddMM;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalPointVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetLocalRotationalInertia;
import static org.ngengine.box3d4j.B3.b3Body_GetMass;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldPoint;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldPointVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetAwake;
import static org.ngengine.box3d4j.B3.b3Body_SetMassData;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultExplosionDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Steiner;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3World_Explode;
import static org.ngengine.box3d4j.B3.b3_colorAzure;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3ExplosionDef;
import org.ngengine.box3d4j.b3MassData;
import org.ngengine.box3d4j.b3Matrix3;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct setup port of Bodies / Weeble from {@code sample_bodies.cpp}.
 */
public final class Weeble {
    private Weeble() {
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
        addGround(world, 30.0f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 3.0f, 0.0f);
        b3BodyId weeble = b3CreateBody(world, bodyDef);

        b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, -1.0f, 0.0f),
                new b3Vec3(0.0f, 1.0f, 0.0f), 1.0f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.rollingResistance = 0.1f;
        b3CreateCapsuleShape(weeble, shapeDef, capsule);

        float mass = b3Body_GetMass(weeble);
        b3Matrix3 inertia = b3Body_GetLocalRotationalInertia(weeble);
        b3Vec3 offset = new b3Vec3(0.0f, -1.5f, 0.0f);
        b3MassData massData = new b3MassData();
        massData.mass = mass;
        massData.center = offset;
        massData.inertia = b3AddMM(inertia, b3Steiner(mass, offset));
        b3Body_SetMassData(weeble, massData);
        b3Pos explosionPosition = new b3Pos(0.0f, -0.1f, 0.0f);
        float explosionRadius = 8.0f;
        float[] explosionMagnitude = { 20000.0f };
        SampleControl teleport = SampleControl.action("teleport", "Teleport", () -> {
            b3Body_SetTransform(weeble, new b3Pos(0.0f, 5.0f, 0.0f),
                    b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.95f * B3_PI));
            b3Body_SetAwake(weeble, true);
        });
        SampleControl explode = SampleControl.action("explode", "Explode", () -> {
            b3ExplosionDef def = b3DefaultExplosionDef();
            def.position = explosionPosition;
            def.radius = explosionRadius;
            def.falloff = 0.1f;
            def.impulsePerArea = explosionMagnitude[0];
            b3World_Explode(world, def);
        });
        SampleControl magnitude = SampleControl.decimal("magnitude", "Magnitude",
                () -> explosionMagnitude[0], (Float value) -> explosionMagnitude[0] = value,
                -100000.0f, 100000.0f, 5000.0f);
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            sink.sphere(new b3WorldTransform(explosionPosition, b3Quat_identity),
                    new b3Sphere(new b3Vec3(), explosionRadius), b3_colorAzure);
            b3Vec3 localPoint = new b3Vec3(0.0f, 2.0f, 0.0f);
            b3Pos worldPoint = b3Body_GetWorldPoint(weeble, localPoint);
            b3Vec3 localVelocity = b3Body_GetLocalPointVelocity(weeble, localPoint);
            b3Vec3 worldVelocity = b3Body_GetWorldPointVelocity(weeble, worldPoint);
            b3Vec3 offsetVelocity = new b3Vec3(0.05f, 0.0f, 0.0f);
            b3Pos offsetPoint = b3OffsetPos(worldPoint, offsetVelocity);
            sink.line(worldPoint, b3OffsetPos(worldPoint, localVelocity), b3_colorRed);
            sink.line(offsetPoint, b3OffsetPos(offsetPoint, worldVelocity), b3_colorGreen);
        };
        return new SampleScene("weeble", world, weeble, null, null,
                List.of(teleport, explode, magnitude), true, null, overlay);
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
