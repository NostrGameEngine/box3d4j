package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_SetContactRecycleDistance;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3CompoundData;
import org.ngengine.box3d4j.b3CompoundDef;
import org.ngengine.box3d4j.b3CompoundHullDef;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct setup port of Compound / Simple from {@code sample_compound.cpp}.
 */
public final class SimpleCompound {
    private SimpleCompound() {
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

        float a = 4.0f;
        b3Vec3 extents = new b3Vec3(a, 0.125f * a, a);
        b3HullData box = b3MakeBoxHull(extents.x, extents.y, extents.z).base;

        b3CompoundHullDef hullDef = new b3CompoundHullDef();
        hullDef.hull = box;
        hullDef.transform = new b3Transform(
                new b3Vec3(1.0f, -0.125f * a, 0.0f),
                b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(1.0f, 0.0f, 1.0f)), 0.0f * B3_PI));
        hullDef.material = b3DefaultSurfaceMaterial();

        b3CompoundDef compoundDef = new b3CompoundDef();
        compoundDef.hulls = new b3CompoundHullDef[] { hullDef };
        compoundDef.hullCount = 1;
        b3CompoundData compound = b3CreateCompound(compoundDef);

        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(2.0f, -1.0f, 0.0f);
        groundDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, 0.25f * B3_PI);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3CreateCompoundShape(ground, b3DefaultShapeDef(), compound);
        b3DestroyCompound(compound);

        b3World_SetContactRecycleDistance(world, 0.0f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 2.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(b3Vec3_zero, 0.25f));

        SampleOverlay overlay = SampleOverlaySupport.axes(
                new b3WorldTransform(new b3Pos(0.0f, 0.01f, 0.0f), b3Quat_identity), 1.0f);
        return new SampleScene("simple-compound", world, body, null, null,
                java.util.List.of(), true, null, overlay);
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
