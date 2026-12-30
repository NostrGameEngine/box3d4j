package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_EnableSleeping;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3CosSin;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SphericalJointDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Shared direct implementation of the deterministic stacking benchmark fixtures.
 */
final class BenchmarkStackingSupport {
    enum Kind {
        LARGE_PYRAMID, WIDE_PYRAMID, MANY_PYRAMIDS, JOINT_GRID, FALLING_BOXES, CANDY_CUPS
    }

    private BenchmarkStackingSupport() {
    }

    static SampleScene createScene(Kind kind, WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        Build build;
        switch (kind) {
            case LARGE_PYRAMID:
                build = largePyramid(world);
                break;
            case WIDE_PYRAMID:
                build = widePyramid(world);
                break;
            case MANY_PYRAMIDS:
                build = manyPyramids(world);
                break;
            case JOINT_GRID:
                build = jointGrid(world);
                break;
            case FALLING_BOXES:
                build = fallingBoxes(world);
                break;
            case CANDY_CUPS:
                build = candyCups(world);
                break;
            default:
                b3DestroyWorld(world);
                throw new IllegalArgumentException("unsupported benchmark " + kind);
        }
        SampleOverlay overlay = kind == Kind.JOINT_GRID
                ? SampleOverlaySupport.axes(
                        new b3WorldTransform(new b3Pos(0.0f, 0.1f, 0.0f), b3Quat_identity), 4.0f)
                : SampleOverlay.EMPTY;
        return new SampleScene(name(kind), world, build.focus, null, null,
                java.util.List.of(), true, build.closeHook, overlay);
    }

    static SampleResult run(Kind kind, int steps) {
        try (SampleScene scene = createScene(kind, null)) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static Build largePyramid(b3WorldId world) {
        b3World_EnableSleeping(world, false);
        addGround(world, 400.0f);
        int baseCount = 100;
        float h = 0.5f;
        float shift = h;
        b3BoxHull box = b3MakeBoxHull(h, h, h);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 100.0f;
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < baseCount; ++i) {
            float y = (2.0f * i + 1.0f) * shift;
            for (int j = i; j < baseCount; ++j) {
                float x = (i + 1.0f) * shift + 2.0f * (j - i) * shift
                        - h * baseCount;
                bodyDef.position = new b3Pos(x, y, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, box.base);
                focus = body;
            }
        }
        return new Build(focus, null);
    }

    private static Build widePyramid(b3WorldId world) {
        addGround(world, 100.0f);
        float boxSize = 2.0f;
        float separation = 0.5f;
        float half = 0.5f * boxSize;
        int height = 15;
        float h = half - 0.025f;
        b3BoxHull box = b3MakeBoxHull(h, h, h);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < height; ++i) {
            for (int j = i / 2; j < height - (i + 1) / 2; ++j) {
                for (int k = i / 2; k < height - (i + 1) / 2; ++k) {
                    float x = -height + boxSize * j + ((i & 1) != 0 ? half : 0.0f);
                    float y = 1.0f + (boxSize + separation) * i;
                    float z = -height + boxSize * k + ((i & 1) != 0 ? half : 0.0f);
                    bodyDef.position = new b3Pos(x, y, z);
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(body, shapeDef, box.base);
                    focus = body;
                }
            }
        }
        return new Build(focus, null);
    }

    private static Build manyPyramids(b3WorldId world) {
        int baseCount = 10;
        float extent = 0.5f;
        int rows = 14;
        int columns = 14;
        float groundExtent = extent * columns * (baseCount + 1.0f);
        addGround(world, groundExtent);
        float baseWidth = 2.0f * extent * baseCount;
        float baseZ = -groundExtent + 2.0f * extent;
        float deltaZ = 2.0f * (groundExtent - 2.0f * extent) / (rows - 1.0f);
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < rows; ++i) {
            for (int j = 0; j < columns; ++j) {
                float centerX = -groundExtent + j * (baseWidth + 2.0f * extent)
                        + 2.0f * extent;
                focus = addSmallPyramid(world, baseCount, extent, centerX, baseZ);
            }
            baseZ += deltaZ;
        }
        return new Build(focus, null);
    }

    private static b3BodyId addSmallPyramid(b3WorldId world, int baseCount, float extent,
            float centerX, float baseZ) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.enableSleep = false;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 100.0f;
        b3BoxHull box = b3MakeBoxHull(extent, extent, extent);
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < baseCount; ++i) {
            float y = (2.0f * i + 1.0f) * extent;
            for (int j = i; j < baseCount; ++j) {
                float x = (i + 1.0f) * extent + 2.0f * (j - i) * extent
                        + centerX - 0.5f;
                bodyDef.position = new b3Pos(x, y, baseZ);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, box.base);
                focus = body;
            }
        }
        return focus;
    }

    private static Build jointGrid(b3WorldId world) {
        b3World_EnableSleeping(world, false);
        int n = 100;
        b3BodyId[] bodies = new b3BodyId[n * n];
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.filter.categoryBits = 2L;
        shapeDef.filter.maskBits = ~2L;
        b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.4f);
        b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.enableSleep = false;
        int index = 0;
        for (int k = 0; k < n; ++k) {
            for (int i = 0; i < n; ++i) {
                bodyDef.type = i == 0 ? b3_staticBody : b3_dynamicBody;
                bodyDef.position = new b3Pos((float) k, (float) -i, 0.0f);
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateSphereShape(body, shapeDef, sphere);
                if (i > 0) {
                    jointDef.base.bodyIdA = bodies[index - 1];
                    jointDef.base.bodyIdB = body;
                    jointDef.base.localFrameA.p = new b3Vec3(0.0f, -0.5f, 0.0f);
                    jointDef.base.localFrameB.p = new b3Vec3(0.0f, 0.5f, 0.0f);
                    b3CreateSphericalJoint(world, jointDef);
                }
                if (k > 0) {
                    jointDef.base.bodyIdA = bodies[index - n];
                    jointDef.base.bodyIdB = body;
                    jointDef.base.localFrameA.p = new b3Vec3(0.5f, 0.0f, 0.0f);
                    jointDef.base.localFrameB.p = new b3Vec3(-0.5f, 0.0f, 0.0f);
                    b3CreateSphericalJoint(world, jointDef);
                }
                bodies[index++] = body;
            }
        }
        return new Build(bodies[bodies.length - 1], null);
    }

    private static Build fallingBoxes(b3WorldId world) {
        addGround(world, 100.0f);
        int levels = 50;
        float a = 0.5f;
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeCubeHull(a);
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < levels; ++i) {
            for (int j = 0; j < 8; ++j) {
                for (int k = 0; k < 8; ++k) {
                    bodyDef.position = new b3Pos(-16.0f * a + 4.0f * a * j,
                            4.0f * a * i + 5.0f * a, -16.0f * a + 4.0f * a * k);
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(body, shapeDef, box.base);
                    focus = body;
                }
            }
        }
        return new Build(focus, null);
    }

    private static Build candyCups(b3WorldId world) {
        addGround(world, 60.0f);
        int n = 16;
        int m = 16;
        b3HullData convex = createCandyCupHull(0.6f, 0.0f, 0.95f, 1.0f);
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < m; ++j) {
                for (int k = 0; k < m; ++k) {
                    bodyDef.position = new b3Pos(-10.0f + 2.5f * j,
                            1.0f * i, -10.0f + 2.5f * k);
                    b3BodyId body = b3CreateBody(world, bodyDef);
                    b3CreateHullShape(body, shapeDef, convex);
                    focus = body;
                }
            }
        }
        return new Build(focus, () -> b3DestroyHull(convex));
    }

    private static b3HullData createCandyCupHull(float radius1, float height1,
            float radius2, float height2) {
        int sides = 8;
        b3Vec3[] points = new b3Vec3[2 * sides];
        float delta = 2.0f * B3_PI / sides;
        float alpha = 0.0f;
        for (int i = 0; i < sides; ++i) {
            b3CosSin cs = b3ComputeCosSin(alpha);
            points[2 * i] = new b3Vec3(radius1 * cs.cosine, height1,
                    radius1 * cs.sine);
            points[2 * i + 1] = new b3Vec3(radius2 * cs.cosine, height2,
                    radius2 * cs.sine);
            alpha += delta;
        }
        return b3CreateHull(points, points.length, points.length);
    }

    private static b3BodyId addGround(b3WorldId world, float extent) {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "ground";
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateHullShape(ground, b3DefaultShapeDef(),
                b3MakeBoxHull(extent, 1.0f, extent).base);
        return ground;
    }

    private static String name(Kind kind) {
        switch (kind) {
            case LARGE_PYRAMID:
                return "benchmark-large-pyramid";
            case WIDE_PYRAMID:
                return "benchmark-wide-pyramid";
            case MANY_PYRAMIDS:
                return "benchmark-many-pyramids";
            case JOINT_GRID:
                return "benchmark-joint-grid";
            case FALLING_BOXES:
                return "benchmark-falling-boxes";
            case CANDY_CUPS:
                return "benchmark-candy-cups";
            default:
                throw new IllegalArgumentException("unsupported benchmark " + kind);
        }
    }

    private static final class Build {
        final b3BodyId focus;
        final SampleScene.CloseHook closeHook;

        Build(b3BodyId focus, SampleScene.CloseHook closeHook) {
            this.focus = focus;
            this.closeHook = closeHook;
        }
    }
}
