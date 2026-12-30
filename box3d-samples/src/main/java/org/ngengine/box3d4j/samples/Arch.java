package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Stacking / Arch from {@code sample_stacking.cpp}.
 */
public final class Arch {
    private Arch() {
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
        addGround(world, 40.0f);

        b3Vec3[] ps1 = {
                v(16.0f, 0.0f), v(14.93803712795643f, 5.133601056842984f),
                v(13.79871746027416f, 10.24928069555078f), v(12.56252963284711f, 15.34107019122473f),
                v(11.20040987372525f, 20.39856541571217f), v(9.66521217819836f, 25.40369899225096f),
                v(7.87179930638133f, 30.3179337000085f), v(5.635199558196225f, 35.03820717801641f),
                v(2.405937953536585f, 39.09554102558315f)
        };
        b3Vec3[] ps2 = {
                v(24.0f, 0.0f), v(22.33619528222415f, 6.02299846205841f),
                v(20.54936888969905f, 12.00964361211476f), v(18.60854610798073f, 17.9470321677465f),
                v(16.46769273811807f, 23.81367936585418f), v(14.05325025774858f, 29.57079353071012f),
                v(11.23551045834022f, 35.13775818285372f), v(7.752568160730571f, 40.30450679009583f),
                v(3.016931552701656f, 44.28891593799322f)
        };
        for (int i = 0; i < 9; ++i) {
            ps1[i].x *= 0.25f;
            ps1[i].y *= 0.25f;
            ps2[i].x *= 0.25f;
            ps2[i].y *= 0.25f;
        }

        float halfDepth = 0.5f;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 200.0f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3BodyId focus = null;

        for (int i = 0; i < 8; ++i) {
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3Vec3[] points = {
                    p(ps1[i], -halfDepth), p(ps2[i], -halfDepth),
                    p(ps2[i + 1], -halfDepth), p(ps1[i + 1], -halfDepth),
                    p(ps1[i], halfDepth), p(ps2[i], halfDepth),
                    p(ps2[i + 1], halfDepth), p(ps1[i + 1], halfDepth)
            };
            createHullShape(body, shapeDef, points);
            if (focus == null) {
                focus = body;
            }
        }
        for (int i = 0; i < 8; ++i) {
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3Vec3[] points = {
                    mp(ps2[i], -halfDepth), mp(ps1[i], -halfDepth),
                    mp(ps1[i + 1], -halfDepth), mp(ps2[i + 1], -halfDepth),
                    mp(ps2[i], halfDepth), mp(ps1[i], halfDepth),
                    mp(ps1[i + 1], halfDepth), mp(ps2[i + 1], halfDepth)
            };
            createHullShape(body, shapeDef, points);
        }

        b3BodyId cap = b3CreateBody(world, bodyDef);
        b3Vec3[] capPoints = {
                p(ps1[8], -halfDepth), p(ps2[8], -halfDepth), mp(ps2[8], -halfDepth), mp(ps1[8], -halfDepth),
                p(ps1[8], halfDepth), p(ps2[8], halfDepth), mp(ps2[8], halfDepth), mp(ps1[8], halfDepth)
        };
        createHullShape(cap, shapeDef, capPoints);

        b3BoxHull box = b3MakeBoxHull(2.0f, 0.5f, halfDepth);
        for (int i = 0; i < 4; ++i) {
            bodyDef.position = new b3Pos(0.0f, 0.5f + ps2[8].y + i, 0.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body, shapeDef, box.base);
        }
        return new SampleScene("arch", world, focus);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static b3Vec3 v(float x, float y) {
        return new b3Vec3(x, y, 0.0f);
    }

    private static b3Vec3 p(b3Vec3 value, float z) {
        return new b3Vec3(value.x, value.y, z);
    }

    private static b3Vec3 mp(b3Vec3 value, float z) {
        return new b3Vec3(-value.x, value.y, z);
    }

    private static void createHullShape(b3BodyId body, b3ShapeDef shapeDef, b3Vec3[] points) {
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        b3CreateHullShape(body, shapeDef, hull);
        b3DestroyHull(hull);
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }
}
