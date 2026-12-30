// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Body_GetContactData;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHeightField;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MaxInt;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Shape_GetAABB;
import static org.ngengine.box3d4j.B3.b3Shape_GetType;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_heightShape;
import static org.ngengine.box3d4j.B3.b3_meshShape;

import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3ContactData;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3HeightFieldDef;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Manifold;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Sliding contacts on the nine ghost collision profiles from Box3D.
 */
final class GhostScenarios extends LiveSample {
    private static final float GHOST_HALF_LENGTH = 20.0f;
    private static final float GHOST_HALF_WIDTH = 3.0f;
    private static final float GHOST_START_X = -16.0f;
    private static final float GHOST_RAIL_HALF_LENGTH = (0.5f * GHOST_HALF_LENGTH);
    private static final float GHOST_RAIL_HALF_WIDTH = (2.0f * GHOST_HALF_WIDTH);
    private static final float GHOST_RAIL_START_X = -5.3f;
    private static final float GHOST_CHAMFER_WIDTH = 0.05f;
    private static final float GHOST_CHAMFER_DROP = (GHOST_CHAMFER_WIDTH / 1.5f);
    private static final float GHOST_RAIL_SKIRT = 0.4f;
    private static final int GHOST_BEAM_COUNT = 20;
    private static final float GHOST_BEAM_START_X = -8.0f;
    private static final float GHOST_BEAM_PITCH = 0.75f;
    private static final float GHOST_BEAM_WIDTH = 0.4f;
    private static final float GHOST_BEAM_PIT_DEPTH = 0.8f;
    private static final float GHOST_RAIL_HEIGHT = 0.35f;
    private static final float GHOST_RAIL_THICKNESS = 0.08f;
    private static final float GHOST_BEAM_SPEED = 8.0f;
    private static final int GHOST_MAX_PROFILE_POINTS = 128;
    private static final int GHOST_FLAT = 0;
    private static final int GHOST_CONCAVE = 1;
    private static final int GHOST_CLIFF = 2;
    private static final int GHOST_CREST = 3;
    private static final int GHOST_BUMPS = 4;
    static final int GHOST_INTERNAL = 5;
    private static final int GHOST_CHAMFER = 6;
    private static final int GHOST_RAIL = 7;
    private static final int GHOST_BEAMS = 8;
    private static final int GHOST_BOX = 0;
    private static final int GHOST_HCAPSULE = 1;
    private static final int GHOST_VCAPSULE = 2;
    private static final int GHOST_SPHERE = 3;
    static final int GHOST_CYLINDER = 4;

    private static final class PeelPreset {
        final int columnCount;
        final float scaleX;
        final float startX;
        PeelPreset(int columns, float scale, float start) {
            columnCount = columns;
            scaleX = scale;
            startX = start;
        }
    }

    private static final PeelPreset[] PRESETS = {new PeelPreset(4, 0.1f, -55), new PeelPreset(4, 0.1f, -54),
            new PeelPreset(4, 0.01f, -55), new PeelPreset(16, 0.01f, -54)};
    private static final class MeshBuilder {
        b3Vec3[] vertices;
        int[] indices;
        int vertexCount;
        int indexCount;
    }

    private int course;
    private int shape;
    private int peelPreset;
    private boolean mirror;
    private boolean heightField;
    private boolean fixedRotation;
    private boolean speculative = true;
    private float cellSize = 0.25f;
    private float speed = 6;
    private float yaw;
    private float friction;
    private final b3Vec2[] profile = new b3Vec2[GHOST_MAX_PROFILE_POINTS];
    private int profileCount;
    private float halfLength;
    private float halfWidth;
    private b3BodyId groundId = new b3BodyId();
    private b3BodyId bodyId = new b3BodyId();
    private b3ShapeId shapeId;
    private final b3HullData cylinder = b3CreateCylinder(0.4f, 0.4f, -0.2f, 16);
    private final b3HullData peelCylinder = b3CreateCylinder(2, 1, -1, 16);
    private final b3BodyId[] heightBodyIds = new b3BodyId[2];
    private int heightFieldCount;
    private b3AABB contactBounds;
    private int runSteps;
    private int runGhostCount;
    private int runCount;
    private int ghostCount;
    private final b3Pos[] markers = new b3Pos[256];
    private final b3Vec3[] normals = new b3Vec3[256];
    private final b3ContactData[] contacts = new b3ContactData[8];

    static SampleScene create(WorldDebugHooks hooks) {
        return new GhostScenarios(hooks, GHOST_FLAT, GHOST_BOX, 0).scene("ghost-scenarios");
    }

    GhostScenarios(WorldDebugHooks hooks, int initialCourse, int initialShape, int preset) {
        super(hooks);
        course = initialCourse;
        shape = initialShape;
        peelPreset = preset;
        rebuild();
        controls.add(SampleControl.choice("course", "Scene",
                new String[] {
                        "Flat", "Concave", "Cliff", "Crest", "Bumps", "Internal", "Chamfer", "Rail", "Beams"},
                () -> course, (int value) -> {
                    course = value;
                    changeCourse();
                }));
        controls.add(SampleControl.choice("shape", "Body",
                new String[] {"Box", "H Capsule", "V Capsule", "Sphere", "Cylinder"},
                () -> shape, (int value) -> {
                    shape = value;
                    launch();
                }));
        controls.add(SampleControl.choice("peelPreset", "Preset",
                new String[] {"4.1:-55", "4.1:-54", "4.01:-55", "16.01:-54"},
                () -> peelPreset, (int value) -> {
                    peelPreset = value;
                    rebuild();
                }));
        controls.add(SampleControl.toggle("mirror", "Mirror", () -> mirror, (Boolean value) -> {
            mirror = value;
            rebuild();
        }));
        controls.add(
                SampleControl.toggle("heightField", "Height field", () -> heightField, (Boolean value) -> {
                    heightField = value;
                    rebuild();
                }));
        controls.add(SampleControl.decimal("cellSize", "Cell size", () -> cellSize, (Float value) -> {
            cellSize = value;
            rebuild();
        }, 0.1f, 1, 0.05f, 2));
        controls.add(SampleControl.decimal("speed", "Speed", () -> speed, (Float value) -> {
            speed = value;
            launch();
        }, 0, 15, 0.1f, 2));
        controls.add(SampleControl.decimal("yaw", "Yaw", () -> yaw, (Float value) -> {
            yaw = value;
            launch();
        }, 0, 45, 1, 0));
        controls.add(SampleControl.decimal("friction", "Friction", () -> friction, (Float value) -> {
            friction = value;
            launch();
        }, 0, 1, 0.05f, 2));
        controls.add(SampleControl.toggle(
                "fixedRotation", "Fixed rotation", () -> fixedRotation, (Boolean value) -> {
                    fixedRotation = value;
                    launch();
                }));
        controls.add(
                SampleControl.toggle("speculative", "Speculative", () -> speculative, (Boolean value) -> {
                    speculative = value;
                    launch();
                }));
        controls.add(SampleControl.action("launch", "Launch", this::launch));
        controls.add(SampleControl.action("clear", "Reset counters", this::clear));
    }

    private void changeCourse() {
        if (course == GHOST_CHAMFER || course == GHOST_BEAMS) {
            fixedRotation = true;
            speculative = course == GHOST_BEAMS;
            if (speculative) {
                speed = GHOST_BEAM_SPEED;
            }
            if (shape != GHOST_CYLINDER) {
                shape = GHOST_BOX;
            }
        }
        rebuild();
    }

    private void clear() {
        ghostCount = 0;
        runCount = 0;
        runGhostCount = 0;
    }

    private void rebuild() {
        createGhostGround();
        launch();
        clear();
    }

    int runs() {
        return runCount;
    }

    int ghosts() {
        return ghostCount;
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        for (int i = 0; i < Math.min(ghostCount, markers.length); i++) {
            sink.point(markers[i], 5, b3_colorRed);
            sink.line(markers[i], b3OffsetPos(markers[i], normals[i]), b3_colorRed);
        }
        sink.text(b3OffsetPos(b3Body_GetWorldCenter(bodyId), b3Vec3_axisY),
                "Runs " + runCount + ", ghosts " + ghostCount + " (" + runGhostCount + " this run)",
                b3_colorWhite);
    }

    private static void addGrid(MeshBuilder builder, b3Vec2[] points, int pointCount, float halfWidth,
            int zCount, boolean alternate, boolean mirror) {
        float sign = mirror ? -1.0f : 1.0f;
        int stride = zCount + 1;
        int base = builder.vertexCount;

        builder.vertices = new b3Vec3[pointCount * stride];
        for (int i = 0; i < pointCount; ++i) {
            for (int j = 0; j <= zCount; ++j) {
                float z = -halfWidth + 2.0f * halfWidth * (float) j / (float) zCount;
                builder.vertices[builder.vertexCount++] = new b3Vec3(sign * points[i].x, points[i].y, z);
            }
        }

        int triangleCount = 2 * (pointCount - 1) * zCount;
        builder.indices = new int[3 * triangleCount];
        for (int i = 0; i + 1 < pointCount; ++i) {
            for (int j = 0; j < zCount; ++j) {
                int a = base + i * stride + j;
                int b = a + 1;
                int c = a + stride + 1;
                int d = a + stride;

                int[] corners = {a, b, c, c, d, a};

                // Alternate the diagonal like cooked level geometry
                if (alternate && (((i + j) & 1) != 0)) {
                    corners = new int[] {a, b, d, b, c, d};
                }

                for (int k = 0; k < 6; k += 3) {
                    builder.indices[builder.indexCount++] = corners[k];
                    builder.indices[builder.indexCount++] = mirror ? corners[k + 2] : corners[k + 1];
                    builder.indices[builder.indexCount++] = mirror ? corners[k + 1] : corners[k + 2];
                }
            }
        }
    }

    private static void addStrip(
            MeshBuilder builder, b3Vec2[] profile, int count, float cellSize, float zCell, boolean mirror) {
        int pointCount = 1;
        for (int k = 0; k + 1 < count; ++k) {
            b3Vec2 a = profile[k];
            b3Vec2 b = profile[k + 1];
            float length = (float) Math.sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y));
            pointCount += b3MaxInt(1, (int) (float) Math.ceil(length / cellSize - 0.01f));
        }

        b3Vec2[] points = new b3Vec2[pointCount];
        int index = 0;
        points[index++] = profile[0];
        for (int k = 0; k + 1 < count; ++k) {
            b3Vec2 a = profile[k];
            b3Vec2 b = profile[k + 1];
            float length = (float) Math.sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y));
            int n = b3MaxInt(1, (int) (float) Math.ceil(length / cellSize - 0.01f));
            for (int s = 1; s <= n; ++s) {
                float t = (float) s / (float) n;
                points[index++] = new b3Vec2(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y));
            }
        }

        int zCount = b3MaxInt(1, (int) (float) Math.ceil(2.0f * GHOST_HALF_WIDTH / zCell - 0.01f));
        addGrid(builder, points, pointCount, GHOST_HALF_WIDTH, zCount, true, mirror);
    }

    private static void addRail(MeshBuilder builder, b3Vec2[] section, int count, float halfLength,
            float cellSize, boolean mirror) {
        float sign = mirror ? -1.0f : 1.0f;
        int xCount = b3MaxInt(1, (int) (float) Math.ceil(2.0f * halfLength / cellSize - 0.01f));
        int stride = xCount + 1;

        int pointCount = 1;
        for (int k = 0; k + 1 < count; ++k) {
            float dz = section[k + 1].x - section[k].x;
            float dy = section[k + 1].y - section[k].y;
            pointCount += b3MaxInt(
                    1, (int) (float) Math.ceil((float) Math.sqrt(dz * dz + dy * dy) / cellSize - 0.01f));
        }

        builder.vertices = new b3Vec3[pointCount * stride];
        int index = 0;
        for (int k = 0; k < count; ++k) {
            int n = 1;
            if (k + 1 < count) {
                float dz = section[k + 1].x - section[k].x;
                float dy = section[k + 1].y - section[k].y;
                n = b3MaxInt(
                        1, (int) (float) Math.ceil((float) Math.sqrt(dz * dz + dy * dy) / cellSize - 0.01f));
            }

            // The last point only closes the final segment
            int last = k + 1 < count ? n : 1;
            for (int s = 0; s < last; ++s) {
                float t = k + 1 < count ? (float) s / (float) n : 0.0f;
                b3Vec2 a = section[k];
                b3Vec2 b = k + 1 < count ? section[k + 1] : a;
                float z = a.x + t * (b.x - a.x);
                float y = a.y + t * (b.y - a.y);
                for (int j = 0; j <= xCount; ++j) {
                    float x = -halfLength + 2.0f * halfLength * (float) j / (float) xCount;
                    builder.vertices[index++] = new b3Vec3(sign * x, y, z);
                }
            }
        }

        builder.vertexCount = index;

        int triangleCount = 2 * (pointCount - 1) * xCount;
        builder.indices = new int[3 * triangleCount];
        builder.indexCount = 0;
        for (int i = 0; i + 1 < pointCount; ++i) {
            for (int j = 0; j < xCount; ++j) {
                int a = i * stride + j;
                int b = a + 1;
                int c = a + stride + 1;
                int d = a + stride;

                int[] corners = {a, d, c, c, b, a};
                if (((i + j) & 1) != 0) {
                    corners = new int[] {a, d, b, d, c, b};
                }

                for (int k = 0; k < 6; k += 3) {
                    builder.indices[builder.indexCount++] = corners[k];
                    builder.indices[builder.indexCount++] = mirror ? corners[k + 2] : corners[k + 1];
                    builder.indices[builder.indexCount++] = mirror ? corners[k + 1] : corners[k + 2];
                }
            }
        }
    }

    private static float evaluateRail(float z, float cellZ) {
        if (z < -0.5f * cellZ) {
            return 0.0f;
        }

        return z < 0.5f * cellZ ? GHOST_RAIL_HEIGHT : -GHOST_RAIL_SKIRT;
    }

    private void addMesh(MeshBuilder builder, boolean frictionless) {
        b3MeshDef meshDef = new b3MeshDef();
        meshDef.vertices = builder.vertices;
        meshDef.indices = builder.indices;
        meshDef.vertexCount = builder.vertexCount;
        meshDef.triangleCount = builder.indexCount / 3;
        meshDef.weldVertices = true;
        meshDef.weldTolerance = 0.001f;
        meshDef.identifyEdges = true;

        b3MeshData mesh = b3CreateMesh(meshDef, null, 0);

        b3Vec3 scale = mirror ? new b3Vec3(-1.0f, 1.0f, 1.0f) : b3Vec3_one;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        if (frictionless) {
            shapeDef.baseMaterial.friction = 0.0f;
        }
        b3CreateMeshShape(groundId, shapeDef, mesh, scale);

        builder.vertexCount = 0;
        builder.indexCount = 0;
    }

    private void pushProfile(float x, float y) {
        if (profileCount < GHOST_MAX_PROFILE_POINTS) {
            profile[profileCount++] = new b3Vec2(x, y);
        }
    }

    private float evaluateProfile(float x) {
        int count = profileCount;
        for (int k = 0; k + 1 < count; ++k) {
            if (x <= profile[k + 1].x) {
                float dx = profile[k + 1].x - profile[k].x;
                float t = dx > 0.0f ? b3ClampFloat((x - profile[k].x) / dx, 0.0f, 1.0f) : 1.0f;
                return profile[k].y + t * (profile[k + 1].y - profile[k].y);
            }
        }

        return profile[count - 1].y;
    }

    private static int getCellCount(float length, float cellSize) {
        return b3MaxInt(1, (int) (float) Math.ceil(length / cellSize - 0.01f));
    }

    private void addHeightField(
            float x0, float x1, int cellCountX, float halfWidth, int cellCountZ, boolean frictionless) {
        float minHeight = Float.MAX_VALUE;
        float maxHeight = -Float.MAX_VALUE;
        for (int k = 0; k < profileCount; ++k) {
            minHeight = b3MinFloat(minHeight, profile[k].y);
            maxHeight = b3MaxFloat(maxHeight, profile[k].y);
        }

        int countX = cellCountX + 1;
        int countZ = cellCountZ + 1;
        float cellX = (x1 - x0) / (float) cellCountX;
        float cellZ = 2.0f * halfWidth / (float) cellCountZ;

        // The mirror turns the body half way around y, which also reverses z
        boolean rail = course == GHOST_RAIL;
        float[] heights = new float[countX * countZ];
        for (int row = 0; row < countZ; ++row) {
            float z = mirror ? halfWidth - cellZ * (float) row : -halfWidth + cellZ * (float) row;
            for (int column = 0; column < countX; ++column) {
                float x = mirror ? x1 - cellX * (float) column : x0 + cellX * (float) column;
                heights[row * countX + column] = rail ? evaluateRail(z, cellZ) : evaluateProfile(x);
            }
        }

        b3HeightFieldDef def = new b3HeightFieldDef();
        def.heights = heights;
        def.scale = new b3Vec3(cellX, 1.0f, cellZ);
        def.countX = countX;
        def.countZ = countZ;
        def.globalMinimumHeight = minHeight;
        def.globalMaximumHeight = maxHeight;
        b3HeightFieldData heightField = b3CreateHeightField(def);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        if (mirror) {
            bodyDef.position = new b3Pos(x1, 0.0f, halfWidth);
            bodyDef.rotation = new b3Quat(b3Vec3_axisY, 0);
        } else {
            bodyDef.position = new b3Pos(x0, 0.0f, -halfWidth);
        }

        b3BodyId bodyId = b3CreateBody(world, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        if (frictionless) {
            shapeDef.baseMaterial.friction = 0.0f;
        }
        b3CreateHeightFieldShape(bodyId, shapeDef, heightField);

        heightBodyIds[heightFieldCount] = bodyId;
        heightFieldCount += 1;
    }

    private void createGhostGround() {
        if (groundId.index1 != 0) {
            b3DestroyBody(groundId);
        }

        for (int i = 0; i < heightFieldCount; ++i) {
            b3DestroyBody(heightBodyIds[i]);
        }

        heightFieldCount = 0;

        b3BodyDef bodyDef = b3DefaultBodyDef();
        groundId = b3CreateBody(world, bodyDef);

        boolean rail = course == GHOST_RAIL;
        float h = rail ? GHOST_RAIL_HALF_LENGTH : GHOST_HALF_LENGTH;
        profileCount = 0;
        halfLength = h;
        this.halfWidth = rail ? GHOST_RAIL_HALF_WIDTH : GHOST_HALF_WIDTH;

        switch (course) {
            case GHOST_CONCAVE: {
                float slope = 8.0f * B3_PI / 180.0f;
                pushProfile(-h, h * (float) Math.tan(slope));
                pushProfile(0.0f, 0.0f);
                pushProfile(h, 0.0f);
            } break;

            case GHOST_CLIFF:
                // A height field cannot hold a vertical wall, so there the drop takes one cell
                pushProfile(-h, 3.0f);
                pushProfile(0.0f, 3.0f);
                pushProfile(heightField ? cellSize : 0.0f, 0.0f);
                pushProfile(h, 0.0f);
                break;

            case GHOST_CREST:
                pushProfile(-h, 0.0f);
                pushProfile(-10.0f, 0.0f);
                pushProfile(0.0f, 1.0f);
                pushProfile(10.0f, 0.0f);
                pushProfile(h, 0.0f);
                break;

            case GHOST_BUMPS:
                // Gentle folds of a few degrees, the range that only flat edge suppression misses
                for (int i = 0; i <= 80; ++i) {
                    float x = -h + 0.5f * (float) i;
                    float y = x < -10.0f ? 0.0f : 0.05f * (1.0f - (float) Math.cos(B3_PI * x));
                    pushProfile(x, y);
                }
                break;

            case GHOST_INTERNAL:
                // PEEL's curved mesh: 32 rows 4 m apart, each step up 1.25 times the last, sliding toward +x
                for (int i = 31; i >= 0; --i) {
                    pushProfile(62.0f - 4.0f * (float) i, 1.0f + 0.1f * (float) Math.pow(1.25f, (float) i));
                }
                break;

            case GHOST_CHAMFER:
                // Flat tops at y = 0 with a chamfered notch every meter. A body crossing a notch overhangs
                // both chamfers while its bottom rests on the convex top edges.
                pushProfile(-h, 0.0f);
                for (int i = 0; i < 30; ++i) {
                    float x = -8.0f + (float) i;
                    pushProfile(x, 0.0f);
                    pushProfile(x + GHOST_CHAMFER_WIDTH, -GHOST_CHAMFER_DROP);
                    pushProfile(x + 2.0f * GHOST_CHAMFER_WIDTH, -GHOST_CHAMFER_DROP);
                    pushProfile(x + 3.0f * GHOST_CHAMFER_WIDTH, 0.0f);
                }
                pushProfile(h, 0.0f);
                break;

            case GHOST_RAIL:
                // Cross section in zy, from the floor up the inner wall, over the top and down the outer
                // skirt
                pushProfile(-this.halfWidth, 0.0f);
                pushProfile(0.0f, 0.0f);
                pushProfile(0.0f, GHOST_RAIL_HEIGHT);
                pushProfile(GHOST_RAIL_THICKNESS, GHOST_RAIL_HEIGHT);
                pushProfile(GHOST_RAIL_THICKNESS, -GHOST_RAIL_SKIRT);
                break;

            case GHOST_BEAMS: {
                // A height field cannot hold the vertical pit walls, so there each wall takes one cell
                float wallRun = heightField ? GHOST_CHAMFER_WIDTH : 0.0f;
                pushProfile(-h, 0.0f);
                for (int i = 0; i + 1 < GHOST_BEAM_COUNT; ++i) {
                    float pitLeft = GHOST_BEAM_START_X + GHOST_BEAM_PITCH * (float) i + GHOST_BEAM_WIDTH;
                    float pitRight = GHOST_BEAM_START_X + GHOST_BEAM_PITCH * (float) (i + 1);
                    pushProfile(pitLeft - GHOST_CHAMFER_WIDTH, 0.0f);
                    pushProfile(pitLeft, -GHOST_CHAMFER_DROP);
                    pushProfile(pitLeft + wallRun, -GHOST_BEAM_PIT_DEPTH);
                    pushProfile(pitRight - wallRun, -GHOST_BEAM_PIT_DEPTH);
                    pushProfile(pitRight, -GHOST_CHAMFER_DROP);
                    pushProfile(pitRight + GHOST_CHAMFER_WIDTH, 0.0f);
                }
                pushProfile(h, 0.0f);
            } break;

            default:
                pushProfile(-h, 0.0f);
                pushProfile(h, 0.0f);
                break;
        }

        MeshBuilder builder = new MeshBuilder();

        float groundHalfWidth = this.halfWidth;
        int cellCountZ = getCellCount(2.0f * groundHalfWidth, cellSize);

        if (heightField) {
            if (course == GHOST_INTERNAL) {
                // One grid line per profile row, as in the mesh
                PeelPreset preset = PRESETS[peelPreset];
                int zCount = preset.columnCount - 1;
                this.halfWidth = 20.0f * preset.scaleX * (float) zCount;
                float x0 = profile[0].x;
                float x1 = profile[profileCount - 1].x;
                addHeightField(x0, x1, profileCount - 1, this.halfWidth, zCount, true);

                b3BoxHull box = b3MakeOffsetBoxHull(140.0f, 1.0f, 30.0f, new b3Vec3(65.0f, -1.0f, 0.0f));
                b3ShapeDef shapeDef = b3DefaultShapeDef();
                b3CreateHullShape(groundId, shapeDef, box.base);
            } else if (course == GHOST_CHAMFER || course == GHOST_BEAMS) {
                // One cell per chamfer puts every notch vertex on the grid
                addHeightField(-h, h, getCellCount(2.0f * h, GHOST_CHAMFER_WIDTH), groundHalfWidth,
                        cellCountZ, false);
            } else {
                addHeightField(-h, h, getCellCount(2.0f * h, cellSize), groundHalfWidth, cellCountZ, false);
            }
        } else if (course == GHOST_RAIL) {
            addRail(builder, profile, profileCount, h, cellSize, mirror);
            addMesh(builder, false);
        } else if (course == GHOST_INTERNAL) {
            // The mesh has no friction and the ground plane under it does, as in PEEL
            PeelPreset preset = PRESETS[peelPreset];
            int zCount = preset.columnCount - 1;
            float halfWidth = 20.0f * preset.scaleX * (float) zCount;
            addGrid(builder, profile, profileCount, halfWidth, zCount, false, mirror);
            this.halfWidth = halfWidth;
            addMesh(builder, true);

            b3BoxHull box = b3MakeOffsetBoxHull(140.0f, 1.0f, 30.0f, new b3Vec3(65.0f, -1.0f, 0.0f));
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateHullShape(groundId, shapeDef, box.base);
        } else {
            addStrip(builder, profile, profileCount, cellSize, cellSize, mirror);
            addMesh(builder, false);
        }
    }

    private void launch() {
        if (bodyId.index1 != 0) {
            b3DestroyBody(bodyId);
        }

        // PEEL drops its bodies from rest, sized in meters rather than tenths
        boolean peel = course == GHOST_INTERNAL;
        float boxHalf = peel ? 1.0f : 0.2f;
        float capsuleRadius = peel ? 1.0f : 0.2f;
        float capsuleHalf = peel ? 2.0f : 0.4f;
        float sphereRadius = peel ? 1.0f : 0.25f;

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.enableContactRecycling = false;
        b3Quat yaw = b3MakeQuatFromAxisAngle(b3Vec3_axisY, this.yaw * B3_PI / 180.0f);

        if (peel) {
            bodyDef.position = new b3Pos(PRESETS[peelPreset].startX, 80.0f, 0.0f);
            bodyDef.rotation = yaw;
        } else if (course == GHOST_RAIL) {
            // Dropped across the rail top, pitched so a box face sweeps into the rail edge at an angle. The
            // real contact is edge on edge and perpendicular to the rail, a face normal there leans along the
            // rail and catches the body. Found in the Conveyor Circuit sample.
            b3Quat pitch = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 60.0f * B3_PI / 180.0f);
            bodyDef.position = new b3Pos(GHOST_RAIL_START_X, GHOST_RAIL_HEIGHT + 0.45f, -0.15f);
            bodyDef.rotation = b3MulQuat(pitch, yaw);
            bodyDef.linearVelocity = new b3Vec3(speed, 0.0f, 0.0f);
        } else {
            int segment = 0;
            for (int k = 0; k + 1 < profileCount; ++k) {
                if (profile[k].x <= GHOST_START_X && GHOST_START_X < profile[k + 1].x) {
                    segment = k;
                    break;
                }
            }

            b3Vec2 a = profile[segment];
            b3Vec2 b = profile[segment + 1];
            float length = (float) Math.sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y));
            b3Vec2 d = new b3Vec2((b.x - a.x) / length, (b.y - a.y) / length);
            b3Vec2 n = new b3Vec2(-d.y, d.x);
            float y = a.y + (GHOST_START_X - a.x) * d.y / d.x;

            float lift = boxHalf;
            if (shape == GHOST_SPHERE) {
                lift = sphereRadius;
            } else if (shape == GHOST_VCAPSULE) {
                lift = capsuleHalf + capsuleRadius;
            }
            lift += 0.01f;

            bodyDef.position = new b3Pos(GHOST_START_X + lift * n.x, y + lift * n.y, 0.0f);
            b3Quat slope = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, (float) Math.atan2(d.y, d.x));
            bodyDef.rotation = b3MulQuat(slope, yaw);
            bodyDef.linearVelocity = new b3Vec3(speed * d.x, speed * d.y, 0.0f);
        }

        bodyDef.fixedRotation = fixedRotation;
        bodyDef.enableSleep = false;
        bodyDef.name = "slider";
        bodyId = b3CreateBody(world, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = friction;
        shapeDef.enableSpeculativeContact = speculative;

        switch (shape) {
            case GHOST_BOX: {
                b3BoxHull box = peel ? b3MakeBoxHull(1.0f, 1.0f, 1.0f) : b3MakeBoxHull(0.4f, 0.2f, 0.4f);
                shapeId = b3CreateHullShape(bodyId, shapeDef, box.base);
            } break;

            case GHOST_HCAPSULE: {
                b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, 0.0f, -capsuleHalf),
                        new b3Vec3(0.0f, 0.0f, capsuleHalf), capsuleRadius);
                shapeId = b3CreateCapsuleShape(bodyId, shapeDef, capsule);
            } break;

            case GHOST_VCAPSULE: {
                b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, -capsuleHalf, 0.0f),
                        new b3Vec3(0.0f, capsuleHalf, 0.0f), capsuleRadius);
                shapeId = b3CreateCapsuleShape(bodyId, shapeDef, capsule);
            } break;

            case GHOST_SPHERE: {
                b3Sphere sphere = new b3Sphere(b3Vec3_zero, sphereRadius);
                shapeId = b3CreateSphereShape(bodyId, shapeDef, sphere);
            } break;

            default:
                shapeId = b3CreateHullShape(bodyId, shapeDef, peel ? peelCylinder : cylinder);
                break;
        }

        contactBounds = b3Shape_GetAABB(shapeId);
        focus(bodyId);
        runGhostCount = 0;
        runSteps = 0;
    }

    private float segmentAngle(int k) {
        b3Vec2 a = profile[k];
        b3Vec2 b = profile[k + 1];
        return (float) Math.atan2(b.x - a.x, a.y - b.y);
    }

    private boolean isGhost(b3Vec3 normal, float xMin, float xMax, float zMin, float zMax) {
        float tolerance = 5.0f * B3_PI / 180.0f;
        float sinTolerance = (float) Math.sin(tolerance);
        if (b3AbsFloat(normal.z) > sinTolerance) {
            // The manifold must reach the side it leans off
            float margin = 0.05f;
            boolean atSide =
                    normal.z < 0.0f ? zMin < -this.halfWidth + margin : zMax > this.halfWidth - margin;
            if (atSide == false) {
                return true;
            }
        }

        // A normal leaning off a side has a short projection, which leaves little room to lean along the edge
        float planarLength = (float) Math.sqrt(normal.x * normal.x + normal.y * normal.y);
        if (planarLength < sinTolerance) {
            return false;
        }

        int body = shape;
        boolean chamferScene = course == GHOST_CHAMFER || course == GHOST_BEAMS;
        boolean chamferHull = chamferScene && (body == GHOST_BOX || body == GHOST_CYLINDER);

        float lower = B3_PI;
        float upper = -B3_PI;
        int segmentCount = profileCount - 1;
        for (int k = 0; k < segmentCount; ++k) {
            float x0 = b3MinFloat(profile[k].x, profile[k + 1].x);
            float x1 = b3MaxFloat(profile[k].x, profile[k + 1].x);
            if (x1 < xMin || xMax < x0) {
                continue;
            }

            // A flat hull bottom resting on the top edges must keep its own normal, so for a hull only the
            // tops count. A round body's normal comes from the closest ground feature, which can be a top
            // edge.
            if (chamferHull && (profile[k].y < 0.0f || profile[k + 1].y < 0.0f)) {
                continue;
            }

            float angle = segmentAngle(k);
            lower = b3MinFloat(lower, angle);
            upper = b3MaxFloat(upper, angle);
        }

        float angle = (float) Math.atan2(normal.y, normal.x);
        float deviation = b3MaxFloat(lower - angle, angle - upper);
        if (deviation <= 0.0f) {
            return false;
        }

        // Measure the lean outside the span in 3D so a steep side normal is not over counted
        return deviation > 0.5f * B3_PI || planarLength * (float) Math.sin(deviation) > sinTolerance;
    }

    @Override
    void after(float dt) {
        b3Pos center = b3Body_GetWorldCenter(bodyId);
        boolean done = center.x > halfLength - 1.0f || center.y < -3.0f;
        if (course == GHOST_INTERNAL) {
            // Run out onto the ground plane, or give up on a body knocked off the side
            done = center.x > 100.0f || center.y < -3.0f || runSteps > 900;
        }

        if (done) {
            runCount += 1;
            launch();
            center = b3Body_GetWorldCenter(bodyId);
        }

        runSteps += 1;

        b3AABB bounds = contactBounds;
        float xMin = (float) bounds.lowerBound.x - 0.1f;
        float xMax = (float) bounds.upperBound.x + 0.1f;
        contactBounds = b3Shape_GetAABB(shapeId);

        int ghostCount = 0;

        int contactCount = b3Body_GetContactData(bodyId, contacts, 8);
        for (int i = 0; i < contactCount; ++i) {
            boolean bodyIsA = contacts[i].shapeIdA.index1 == shapeId.index1;
            b3ShapeId otherId = bodyIsA ? contacts[i].shapeIdB : contacts[i].shapeIdA;
            int otherType = b3Shape_GetType(otherId);
            if (otherType != b3_meshShape && otherType != b3_heightShape) {
                continue;
            }

            for (int j = 0; j < contacts[i].manifoldCount; ++j) {
                b3Manifold manifold = contacts[i].manifolds[j];

                // Speculative points that never pushed are harmless
                float impulse = 0.0f;
                for (int k = 0; k < manifold.pointCount; ++k) {
                    impulse += manifold.points[k].totalNormalImpulse;
                }

                if (manifold.pointCount == 0 || impulse <= 0.0f) {
                    continue;
                }

                float zMin = Float.MAX_VALUE;
                float zMax = -Float.MAX_VALUE;
                for (int k = 0; k < manifold.pointCount; ++k) {
                    b3Vec3 anchor = bodyIsA ? manifold.points[k].anchorA : manifold.points[k].anchorB;
                    float z = (float) center.z + anchor.z;
                    zMin = b3MinFloat(zMin, z);
                    zMax = b3MaxFloat(zMax, z);
                }

                b3Vec3 normal = bodyIsA ? b3Neg(manifold.normal) : manifold.normal;
                if (course == GHOST_RAIL) {
                    // The rail is the same all along x, so no valid normal leans along it
                    if (b3AbsFloat(normal.x) <= (float) Math.sin(5.0f * B3_PI / 180.0f)) {
                        continue;
                    }
                } else if (isGhost(normal, xMin, xMax, zMin, zMax) == false) {
                    continue;
                }

                int index = (this.ghostCount + ghostCount) % markers.length;
                b3Vec3 anchor = bodyIsA ? manifold.points[0].anchorA : manifold.points[0].anchorB;
                markers[index] = b3OffsetPos(center, anchor);
                normals[index] = normal;
                ghostCount++;
            }
        }

        runGhostCount += ghostCount;
        this.ghostCount += ghostCount;
    }
}
