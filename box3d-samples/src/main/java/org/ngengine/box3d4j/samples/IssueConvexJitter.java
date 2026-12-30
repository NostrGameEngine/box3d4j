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
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct fixture port of Issues / Convex Jitter.
 */
public final class IssueConvexJitter {
    private static final float SCALE = 0.01f;

    private IssueConvexJitter() {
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
        addGround(world);

        b3Vec3 base1 = new b3Vec3(-459.292877f, 217.398331f, 1.00115335f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = mappedPosition(base1);
        bodyDef.rotation = new b3Quat(new b3Vec3(0.0f, -0.707106769f, 0.0f),
                0.707106769f);
        b3BodyId staticBody = b3CreateBody(world, bodyDef);
        b3Vec3[] points1 = map(new float[][] {
                { -44.8770714f, -91.6598053f, -1.92012548f }, { -92.5001831f, 51.0151291f, 15.8006573f },
                { -91.0282211f, -9.44371605f, 15.6148796f }, { 90.2375641f, 77.3870087f, 15.9356089f },
                { -85.5353241f, 91.3750992f, -1.36629653f }, { 88.9092178f, -87.2975464f, -1.86754704f },
                { 83.7932816f, -89.8572235f, 15.4168339f }, { 87.0243988f, 88.9776535f, -1.32423306f },
                { -91.6564941f, -85.4949493f, 15.3782759f }, { -90.2922516f, -87.2074127f, -1.92012548f },
                { -87.2944870f, 89.9510498f, 15.9215889f }, { 79.2338104f, 89.9690781f, 15.9724140f },
                { -91.6744461f, 81.0823212f, -1.39959598f }, { 90.3452759f, -76.4459610f, 15.4588966f },
                { -87.4021912f, -89.2263107f, 15.3677588f }, { 76.3258057f, 92.0059967f, 1.82873762f }
        });
        addHull(staticBody, b3DefaultShapeDef(), points1);

        b3Vec3 base2 = new b3Vec3(-402.321838f, 157.310364f, 16.8169250f);
        bodyDef = b3DefaultBodyDef();
        bodyDef.position = mappedPosition(base2);
        bodyDef.rotation = new b3Quat(new b3Vec3(0.0f, -0.00152086187f, 0.0f),
                0.999998868f);
        bodyDef.type = b3_dynamicBody;
        b3BodyId dynamicBody = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.rollingResistance = 0.1f;
        b3Vec3[] points2 = map(new float[][] {
                { 29.5f, 17.1488495f, .175081104f }, { 29.5f, -17.2990532f, .125f },
                { 29.4840164f, -17.3057766f, 24.0200863f }, { 29.4840164f, 17.164835f, 24.1781254f },
                { -29.134552f, 17.5529804f, .125f }, { -29.134552f, 17.5529804f, 23.7899799f },
                { -29.144104f, 16.9679585f, 24.375f }, { -29.134552f, -17.2990532f, 24.375f },
                { -29.134552f, -17.2990532f, .175081253f }, { 29.0720215f, 17.5529785f, .125f },
                { 29.085907f, 17.5629406f, 23.8120594f }, { 29.1401348f, -17.2990532f, 24.375f },
                { 29.1123581f, 16.972229f, 24.402771f }, { 29.3944912f, 17.2543602f, 24.1206398f },
                { -29.134552f, -17.2990532f, 24.075943f }, { -29.134552f, -16.9722252f, 24.402771f },
                { 29.1123619f, -16.9722271f, 24.4027729f }, { 29.5f, 17.3429642f, 24f }
        });
        addHull(dynamicBody, shapeDef, points2);
        return new SampleScene("issue-convex-jitter", world, dynamicBody);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void addGround(b3WorldId world) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(10.0f, 1.0f, 10.0f).base);
    }

    private static b3Pos mappedPosition(b3Vec3 value) {
        return new b3Pos(SCALE * value.x, SCALE * value.z + 2.0f,
                SCALE * value.y);
    }

    private static b3Vec3[] map(float[][] values) {
        b3Vec3[] points = new b3Vec3[values.length];
        for (int i = 0; i < values.length; ++i) {
            points[i] = new b3Vec3(SCALE * values[i][0], SCALE * values[i][2],
                    SCALE * values[i][1]);
        }
        return points;
    }

    private static void addHull(b3BodyId body, b3ShapeDef shapeDef, b3Vec3[] points) {
        b3HullData hull = b3CreateHull(points, points.length, points.length);
        b3CreateHullShape(body, shapeDef, hull);
        b3DestroyHull(hull);
    }
}
