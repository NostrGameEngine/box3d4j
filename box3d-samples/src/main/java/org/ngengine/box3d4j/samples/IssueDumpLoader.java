package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3SetLengthUnitsPerMeter;
import static org.ngengine.box3d4j.B3.b3World_SetGravity;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct Java expansion of data/dumps/single_box/box3d_dump.inl.
 */
public final class IssueDumpLoader {
    private IssueDumpLoader() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3SetLengthUnitsPerMeter(1.0f);
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) {
            debugHooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        b3World_SetGravity(world, new b3Vec3(0.0f, -10.0f, 0.0f));

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "cube";
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(-7.98573353e-7f, 0.499929696f, -9.86034479e-7f);
        bodyDef.rotation = new b3Quat(new b3Vec3(-4.03613463e-8f, 0.825855613f,
                4.68083634e-8f), 0.563881755f);
        bodyDef.linearVelocity = new b3Vec3(2.47239775e-8f, -1.7695136e-8f,
                8.65693384e-9f);
        bodyDef.angularVelocity = new b3Vec3(1.73163173e-8f, -4.2026933e-15f,
                -4.94549042e-8f);
        bodyDef.enableSleep = true;
        bodyDef.isAwake = true;
        b3BodyId cube = b3CreateBody(world, bodyDef);
        addDumpHull(cube, boxPoints(0.5f, 0.5f, 0.5f));

        bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        bodyDef.isAwake = false;
        b3BodyId ground = b3CreateBody(world, bodyDef);
        addDumpHull(ground, boxPoints(15.0f, 1.0f, 15.0f));
        return new SampleScene("issue-dump-loader", world, cube, null, null,
                java.util.List.of(), true, () -> b3SetLengthUnitsPerMeter(1.0f));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void addDumpHull(b3BodyId body, b3Vec3[] points) {
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 1000.0f;
        shapeDef.baseMaterial.friction = 0.600000024f;
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        b3CreateHullShape(body, shapeDef, hull);
        b3DestroyHull(hull);
    }

    private static b3Vec3[] boxPoints(float x, float y, float z) {
        return new b3Vec3[] {
                new b3Vec3(x, y, z), new b3Vec3(-x, y, z),
                new b3Vec3(-x, -y, z), new b3Vec3(x, -y, z),
                new b3Vec3(x, y, -z), new b3Vec3(-x, y, -z),
                new b3Vec3(-x, -y, -z), new b3Vec3(x, -y, -z)
        };
    }
}
