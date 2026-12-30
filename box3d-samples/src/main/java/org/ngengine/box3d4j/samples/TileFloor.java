package org.ngengine.box3d4j.samples;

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
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3CompoundData;
import org.ngengine.box3d4j.b3CompoundDef;
import org.ngengine.box3d4j.b3CompoundHullDef;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct setup port of Compound / Tile Floor from {@code sample_compound.cpp}.
 */
public final class TileFloor {
    private static final int GRID_COUNT = 50;

    private TileFloor() {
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
        b3HullData box = b3MakeBoxHull(a, 0.5f * a, a).base;
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundHullDef[] hulls = new b3CompoundHullDef[GRID_COUNT * GRID_COUNT];
        SampleRandom random = new SampleRandom(12345);
        int index = 0;
        for (int i = 0; i < GRID_COUNT; ++i) {
            for (int j = 0; j < GRID_COUNT; ++j) {
                b3CompoundHullDef hull = new b3CompoundHullDef();
                hull.hull = box;
                hull.transform = new b3Transform(new b3Vec3((2.0f * i - GRID_COUNT) * a,
                        random.range(-0.5f, 0.25f) * a,
                        (2.0f * j - GRID_COUNT) * a), b3Quat_identity);
                hull.material = material;
                hulls[index++] = hull;
            }
        }
        b3CompoundDef def = new b3CompoundDef();
        def.hulls = hulls;
        def.hullCount = hulls.length;
        b3CompoundData compound = b3CreateCompound(def);
        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(-2.0f, 1.0f, -3.0f);
        groundDef.rotation = b3MakeQuatFromAxisAngle(
                b3Normalize(new b3Vec3(1.0f, -1.0f, 0.5f)), 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3CreateCompoundShape(ground, b3DefaultShapeDef(), compound);
        b3DestroyCompound(compound);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(3.0f, 12.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(body, b3DefaultShapeDef(), new b3Sphere(b3Vec3_zero, 0.25f));
        SampleOverlay overlay = SampleOverlaySupport.axes(
                new b3WorldTransform(new b3Pos(0.0f, 0.01f, 0.0f), b3Quat_identity), 1.0f);
        return new SampleScene("tile-floor", world, body, null, null,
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
