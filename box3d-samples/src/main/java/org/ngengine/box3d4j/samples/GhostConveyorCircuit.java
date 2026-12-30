// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_EnableContactRecycling;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_GetWorldCenter;
import static org.ngengine.box3d4j.B3.b3Body_SetAngularVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MaxInt;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Shape_SetMeshMaterial;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3ToPos;
import static org.ngengine.box3d4j.B3.b3ToVec3;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorCadetBlue;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorLightSteelBlue;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorSilver;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_nullBodyId;

import java.util.Arrays;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;

/**
 * A closed conveyor with a spiral lift, banked chute and velocity materials binned by heading.
 */
final class GhostConveyorCircuit extends GhostSample {
    private static final int SLIDE_MATERIAL = 1;
    private static final int FIRST_BELT_MATERIAL = 2;
    private static final int YAW_BIN_COUNT = 128;
    private static final int MATERIAL_COUNT = FIRST_BELT_MATERIAL + YAW_BIN_COUNT;
    private static final int SEGMENT_COUNT = 4;
    private static final int SLIDE_SEGMENT = 3;
    private static final int PROFILE_SEGMENT_COUNT = 7;
    private static final int FLOOR_SEGMENT = 3;
    private static final float LIFT_TURNS = 2.5f;
    private static final float SLIDE_TURNS = 1.5f;
    private static final float RADIUS = 4.5f;
    private static final float STRAIGHT_LENGTH = 16.0f;
    private static final float HALF_WIDTH = 1.0f;
    private static final float RAIL_HEIGHT = 0.35f;
    private static final float RAIL_THICKNESS = 0.08f;
    private static final float SKIRT_DEPTH = 0.4f;
    private static final float BASE_HEIGHT = 1.0f;
    private static final float LIFT_HEIGHT = 5.0f;
    private static final float BUMP_START = 5.0f;
    private static final float BUMP_END = 11.0f;
    private static final float BUMP_LENGTH = 1.0f;
    private static final float BUMP_HEIGHT = 0.06f;
    private static final float ESCALATOR_RISE = 1.5f;
    private static final float STEP_LENGTH = 1.5f;
    private static final float STEP_HEIGHT = 0.15f;
    private static final float DROP_LENGTH = 2.5f;
    private static final float TROUGH_BLEND_LENGTH = 2.0f;
    private static final float FLOOR_ARC_ANGLE = 55.0f * B3_DEG_TO_RAD;
    private static final float BANK_ANGLE = 20.0f * B3_DEG_TO_RAD;
    private static final float BANK_RAMP_FRACTION = 0.2f;
    private static final float SPAWN_DISTANCE = 3.0f;
    private static final float HEAT_BIN_LENGTH = 1.0f;
    private static final int TRACK_WINDOW = 6;
    private static final class Segment {
        final float length;
        final float curvature;
        Segment(float length, float curvature) {
            this.length = length;
            this.curvature = curvature;
        }
    }

    private final Segment[] segments = {new Segment(STRAIGHT_LENGTH, 0),
            new Segment(2 * B3_PI * RADIUS * LIFT_TURNS, 1 / RADIUS), new Segment(STRAIGHT_LENGTH, 0),
            new Segment(2 * B3_PI * RADIUS * SLIDE_TURNS, 1 / RADIUS)};
    private final float[] segmentStart = new float[4];
    private float totalLength;
    private b3Vec3[] stations;
    private b3Vec3[] tangents;
    private b3Vec3[] laterals;
    private b3Vec3[] ups;
    private b3Vec3[] lipPoints;
    private float[] stationDistances;
    private float[] troughs;
    private b3BodyId groundId = new b3BodyId();
    private b3ShapeId shapeId;
    private b3MeshData mesh;
    private final b3HullData cylinderHull = b3CreateCylinder(0.4f, 0.25f, -0.2f, 16);
    private final b3BodyId[] bodyIds = new b3BodyId[300];
    private final b3Pos[] contactCenters = new b3Pos[300];
    private final int[] bodyStations = new int[300];
    private int bodyCount;
    private int spawnIndex;
    private int spawnTimer;
    private int bodyType;
    private int heatBinCount;
    private int recycleCount;
    private int[] binGhosts;
    private int targetCount = 120;
    private int spawnInterval = 15;
    private float beltSpeed = 5;
    private float slideFriction = 0.01f;
    private boolean contactRecycling = true;
    private boolean drawFlow = true;
    private boolean drawHeat;

    static SampleScene create(WorldDebugHooks hooks) {
        return new GhostConveyorCircuit(hooks).scene("ghost-conveyor-circuit");
    }

    private GhostConveyorCircuit(WorldDebugHooks hooks) {
        super(hooks);
        ground(30);
        cellSize = 0.4f;
        toleranceDegrees = 10;
        drawGhosts = false;
        for (int i = 0; i < segments.length; i++) {
            segmentStart[i] = totalLength;
            totalLength += segments[i].length;
        }
        createCircuit();
        controls.add(SampleControl.decimal("cellSize", "Cell size", () -> (float) cellSize, (Float value) -> {
            cellSize = value;
            destroyCircuit();
            createCircuit();
        }, 0.1f, 0.5f, 0.05f, 2));
        controls.add(SampleControl.decimal("beltSpeed", "Belt speed", () -> beltSpeed, (Float value) -> {
            beltSpeed = value;
            updateMaterials();
        }, 0, 6, 0.1f, 2));
        controls.add(SampleControl.decimal(
                "slideFriction", "Slide friction", () -> slideFriction, (Float value) -> {
                    slideFriction = value;
                    updateMaterials();
                }, 0, 0.2f, 0.001f, 3));
        controls.add(SampleControl.decimal(
                "targetCount", "Body count", () -> (float) targetCount, (Float value) -> {
                    targetCount = value.intValue();
                    while (bodyCount > targetCount) {
                        b3DestroyBody(bodyIds[--bodyCount]);
                    }
                }, 1, 300, 1, 0));
        controls.add(SampleControl.decimal(
                "spawnInterval", "Spawn interval", () -> (float) spawnInterval, (Float value) -> {
                    spawnInterval = value.intValue();
                }, 1, 60, 1, 0));
        controls.add(SampleControl.choice("bodyType", "Bodies",
                new String[] {"Mixed", "Box", "Capsule", "Sphere", "Cylinder"},
                () -> bodyType, (int value) -> {
                    bodyType = value;
                    destroyBodies();
                }));
        controls.add(SampleControl.toggle(
                "contactRecycling", "Contact recycling", () -> contactRecycling, (Boolean value) -> {
                    contactRecycling = value;
                    for (int i = 0; i < bodyCount; i++) {
                        b3Body_EnableContactRecycling(bodyIds[i], contactRecycling);
                    }
                }));
        controls.add(SampleControl.toggle(
                "drawFlow", "Draw flow", () -> drawFlow, (Boolean value) -> drawFlow = value));
        controls.add(SampleControl.toggle(
                "drawHeat", "Draw heat", () -> drawHeat, (Boolean value) -> drawHeat = value));
        controls.add(SampleControl.action("respawn", "Respawn", this::destroyBodies));
        diagnostics();
    }

    private static float smoothStep(float x) {
        x = b3ClampFloat(x, 0.0f, 1.0f);
        return x * x * (3.0f - 2.0f * x);
    }

    private float getSlideStart() {
        return segmentStart[SLIDE_SEGMENT];
    }

    private float evaluateHeight(float s) {
        float lift0 = segmentStart[1];
        float lift1 = segmentStart[2];
        float slide0 = getSlideStart();

        if (s < lift0) {
            if (BUMP_START <= s && s <= BUMP_END) {
                float phase = 2.0f * B3_PI * (s - BUMP_START) / BUMP_LENGTH;
                return 0.5f * BUMP_HEIGHT * (1.0f - (float) Math.cos(phase));
            }

            return 0.0f;
        }

        if (s < lift1) {
            return LIFT_HEIGHT * smoothStep((s - lift0) / (lift1 - lift0));
        }

        // Constant grade between parabolic blends, so every step sits on the same slope. The top blend
        // levels out at the lip so belt speed bodies fly off the edge instead of following the drop, and
        // it shares its length with the trough blend so the steps stay on the flat channel floor.
        if (s < slide0) {
            float t = s - lift1;
            float length = slide0 - lift1;
            float blend = TROUGH_BLEND_LENGTH;
            float grade = ESCALATOR_RISE / (length - blend);

            float height = LIFT_HEIGHT;
            if (t < blend) {
                height += 0.5f * grade * t * t / blend;
            } else if (t < length - blend) {
                height += grade * (t - 0.5f * blend);
            } else {
                float r = length - t;
                height += ESCALATOR_RISE - 0.5f * grade * r * r / blend;
            }

            int stepCount = (int) ((length - 2.0f * blend) / STEP_LENGTH);
            float stepStart = 0.5f * (length - stepCount * STEP_LENGTH);
            if (stepStart <= t && t <= stepStart + stepCount * STEP_LENGTH) {
                float phase = 2.0f * B3_PI * (t - stepStart) / STEP_LENGTH;
                height += 0.5f * STEP_HEIGHT * (1.0f - (float) Math.cos(phase));
            }

            return height;
        }

        // Steepest at the top so slow bodies leaving the belt keep moving, level at the bottom. The drop
        // sheds the escalator rise and flattens out where the base curve takes over.
        float u = (s - slide0) / segments[SLIDE_SEGMENT].length;
        float height = LIFT_HEIGHT * (1.0f - 1.5f * u + 0.5f * u * u * u);

        float x = (s - slide0) / DROP_LENGTH;
        if (x < 1.0f) {
            height += ESCALATOR_RISE * (1.0f - (float) Math.sin(0.5f * B3_PI * x));
        }

        return height;
    }

    private float evaluateTrough(float s) {
        float slide0 = getSlideStart();
        if (s >= slide0) {
            return 1.0f;
        }

        float entry = (s - (slide0 - TROUGH_BLEND_LENGTH)) / TROUGH_BLEND_LENGTH;
        float exit = 1.0f - s / TROUGH_BLEND_LENGTH;
        return smoothStep(b3MaxFloat(entry, exit));
    }

    private float evaluateBank(float s) {
        float slide0 = getSlideStart();
        if (s < slide0) {
            return 0.0f;
        }

        float u = (s - slide0) / segments[SLIDE_SEGMENT].length;
        return BANK_ANGLE * smoothStep(b3MinFloat(u, 1.0f - u) / BANK_RAMP_FRACTION);
    }

    private b3Vec2 evaluateProfile(int segment, float alpha, float trough) {
        float inner = HALF_WIDTH;
        float outer = HALF_WIDTH + RAIL_THICKNESS;

        b3Vec2[] channel = {
                new b3Vec2(-outer, -SKIRT_DEPTH),
                new b3Vec2(-outer, RAIL_HEIGHT),
                new b3Vec2(-inner, RAIL_HEIGHT),
                new b3Vec2(-inner, 0.0f),
                new b3Vec2(inner, 0.0f),
                new b3Vec2(inner, RAIL_HEIGHT),
                new b3Vec2(outer, RAIL_HEIGHT),
                new b3Vec2(outer, -SKIRT_DEPTH),
        };

        // The lips sit at the top of the arc
        b3Vec2[] troughCorners = {
                new b3Vec2(-outer, -SKIRT_DEPTH),
                new b3Vec2(-outer, inner),
                new b3Vec2(-inner, inner),
                new b3Vec2(),
                new b3Vec2(),
                new b3Vec2(inner, inner),
                new b3Vec2(outer, inner),
                new b3Vec2(outer, -SKIRT_DEPTH),
        };

        b3Vec2 a = channel[segment];
        b3Vec2 b = channel[segment + 1];
        b3Vec2 p = new b3Vec2(a.x + alpha * (b.x - a.x), a.y + alpha * (b.y - a.y));

        b3Vec2 q;
        if (FLOOR_SEGMENT - 1 <= segment && segment <= FLOOR_SEGMENT + 1) {
            float[] angles = {-0.5f * B3_PI, -FLOOR_ARC_ANGLE, FLOOR_ARC_ANGLE, 0.5f * B3_PI};
            int i = segment - (FLOOR_SEGMENT - 1);
            float angle = angles[i] + alpha * (angles[i + 1] - angles[i]);
            q = new b3Vec2(inner * (float) Math.sin(angle), inner * (1.0f - (float) Math.cos(angle)));
        } else {
            b3Vec2 ta = troughCorners[segment];
            b3Vec2 tb = troughCorners[segment + 1];
            q = new b3Vec2(ta.x + alpha * (tb.x - ta.x), ta.y + alpha * (tb.y - ta.y));
        }

        return new b3Vec2(p.x + trough * (q.x - p.x), p.y + trough * (q.y - p.y));
    }

    private float getProfileLength(int segment, float trough) {
        int sampleCount = 8;
        float length = 0.0f;
        b3Vec2 a = evaluateProfile(segment, 0.0f, trough);
        for (int i = 1; i <= sampleCount; ++i) {
            b3Vec2 b = evaluateProfile(segment, (float) i / (float) sampleCount, trough);
            length += (float) Math.sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y));
            a = b;
        }

        return length;
    }

    private b3Vec3 evaluateCenter(float s) {
        float x = -0.5f * STRAIGHT_LENGTH;
        float z = -RADIUS;
        float yaw = 0.0f;
        float remaining = s;

        for (int i = 0; i < SEGMENT_COUNT && remaining > 0.0f; ++i) {
            float ds = b3MinFloat(remaining, segments[i].length);
            float k = segments[i].curvature;
            if (k == 0.0f) {
                x += ds * (float) Math.cos(yaw);
                z += ds * (float) Math.sin(yaw);
            } else {
                float yaw1 = yaw + k * ds;
                x += ((float) Math.sin(yaw1) - (float) Math.sin(yaw)) / k;
                z -= ((float) Math.cos(yaw1) - (float) Math.cos(yaw)) / k;
                yaw = yaw1;
            }

            remaining -= ds;
        }

        return new b3Vec3(x, BASE_HEIGHT + evaluateHeight(s), z);
    }

    private void buildStations() {
        int count = b3MaxInt(32, (int) (float) Math.ceil(totalLength / cellSize));
        stations = new b3Vec3[count];
        stationDistances = new float[count];
        tangents = new b3Vec3[count];
        laterals = new b3Vec3[count];
        ups = new b3Vec3[count];
        troughs = new float[count];

        for (int k = 0; k < count; ++k) {
            float s = totalLength * (float) k / (float) count;
            stationDistances[k] = s;
            stations[k] = evaluateCenter(s);
            troughs[k] = evaluateTrough(s);
        }

        // The chord across each station bisects a crease, so the rails stay square to the belt
        for (int k = 0; k < count; ++k) {
            b3Vec3 next = stations[(k + 1) % count];
            b3Vec3 prev = stations[(k + count - 1) % count];
            b3Vec3 t = b3Normalize(b3Sub(next, prev));
            b3Vec3 l = b3Normalize(b3Cross(t, b3Vec3_axisY));
            b3Vec3 u = b3Cross(l, t);

            float bank = evaluateBank(stationDistances[k]);
            float c = (float) Math.cos(bank);
            float s = (float) Math.sin(bank);
            tangents[k] = t;
            laterals[k] = b3Sub(b3MulSV(c, l), b3MulSV(s, u));
            ups[k] = b3Add(b3MulSV(c, u), b3MulSV(s, l));
        }
    }

    private b3SurfaceMaterial makeMaterial(int index) {
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        if (index == 0) {
            material.friction = 0.2f;
            material.customColor = b3_colorCadetBlue;
            return material;
        }

        if (index == SLIDE_MATERIAL) {
            material.friction = slideFriction;
            material.customColor = b3_colorSilver;
            return material;
        }

        // Horizontal is enough, the solver projects tangent velocity onto the contact plane
        float yaw = -B3_PI + 2.0f * B3_PI * (float) (index - FIRST_BELT_MATERIAL) / (float) YAW_BIN_COUNT;
        material.friction = 0.8f;
        material.tangentVelocity =
                new b3Vec3(beltSpeed * (float) Math.cos(yaw), 0.0f, beltSpeed * (float) Math.sin(yaw));
        material.customColor = b3_colorLightSteelBlue;
        return material;
    }

    private int getStationMaterial(int station, int profileSegment) {
        boolean slide = stationDistances[station] >= getSlideStart();
        if (slide && FLOOR_SEGMENT - 1 <= profileSegment && profileSegment <= FLOOR_SEGMENT + 1) {
            return SLIDE_MATERIAL;
        }

        if (slide == false && profileSegment == FLOOR_SEGMENT) {
            int stationCount = stations.length;
            b3Vec3 direction = b3Sub(stations[(station + 1) % stationCount], stations[station]);
            float yaw = (float) Math.atan2(direction.z, direction.x);
            int bin = (int) (float) Math.floor((yaw + B3_PI) / (2.0f * B3_PI) * YAW_BIN_COUNT + 0.5f);
            return FIRST_BELT_MATERIAL + bin % YAW_BIN_COUNT;
        }

        return 0;
    }

    private void createCircuit() {
        buildStations();

        // The last row repeats the first station and welds to it, closing the loop
        int stationCount = stations.length;

        // Every station shares one column layout, sized for the longer of the two sections
        int[] columnCounts = new int[PROFILE_SEGMENT_COUNT];
        int columnTotal = 0;
        for (int j = 0; j < PROFILE_SEGMENT_COUNT; ++j) {
            float length = b3MaxFloat(getProfileLength(j, 0.0f), getProfileLength(j, 1.0f));
            columnCounts[j] = b3MaxInt(1, (int) (float) Math.ceil(length / cellSize - 0.01f));
            columnTotal += columnCounts[j];
        }

        int stride = columnTotal + 1;

        b3Vec3[] vertices = new b3Vec3[(stationCount + 1) * stride];
        int[] indices = new int[stationCount * columnTotal * 6];
        byte[] materialIndices = new byte[stationCount * columnTotal * 2];
        int vertex = 0;
        int index = 0;
        int face = 0;

        lipPoints = new b3Vec3[stationCount];
        for (int k = 0; k <= stationCount; ++k) {
            int station = k % stationCount;
            b3Vec3 center = stations[station];
            b3Vec3 lateral = laterals[station];
            b3Vec3 up = ups[station];
            float trough = troughs[station];

            b3Vec2 p = evaluateProfile(0, 0.0f, trough);
            vertices[vertex++] = b3MulAdd(b3MulAdd(center, p.x, lateral), p.y, up);

            for (int j = 0; j < PROFILE_SEGMENT_COUNT; ++j) {
                for (int i = 1; i <= columnCounts[j]; ++i) {
                    p = evaluateProfile(j, (float) i / (float) columnCounts[j], trough);
                    vertices[vertex++] = b3MulAdd(b3MulAdd(center, p.x, lateral), p.y, up);
                }
            }

            if (k < stationCount) {
                p = evaluateProfile(1, 0.0f, trough);
                lipPoints[k] = b3MulAdd(b3MulAdd(center, p.x, lateral), p.y, up);
            }
        }

        for (int k = 0; k < stationCount; ++k) {
            int column = 0;
            for (int j = 0; j < PROFILE_SEGMENT_COUNT; ++j) {
                int material = getStationMaterial(k, j);

                for (int i = 0; i < columnCounts[j]; ++i, ++column) {
                    int a = k * stride + column;
                    int b = a + 1;
                    int c = a + stride + 1;
                    int d = a + stride;

                    // Air is on the left of the profile direction
                    b3Vec3 expected = b3Cross(b3Sub(vertices[b], vertices[a]), tangents[k]);

                    int[] corners = {a, b, c, c, d, a};
                    if (((k + column) & 1) != 0) {
                        int[] flipped = {a, b, d, b, c, d};
                        corners = flipped;
                    }

                    for (int n = 0; n < 6; n += 3) {
                        b3Vec3 v1 = vertices[corners[n]];
                        b3Vec3 v2 = vertices[corners[n + 1]];
                        b3Vec3 v3 = vertices[corners[n + 2]];
                        boolean reversed = b3Dot(b3Cross(b3Sub(v2, v1), b3Sub(v3, v1)), expected) < 0.0f;

                        indices[index++] = corners[n];
                        indices[index++] = reversed ? corners[n + 2] : corners[n + 1];
                        indices[index++] = reversed ? corners[n + 1] : corners[n + 2];
                        materialIndices[face++] = (byte) material;
                    }
                }
            }
        }

        b3MeshDef meshDef = new b3MeshDef();
        meshDef.vertices = vertices;
        meshDef.indices = indices;
        meshDef.materialIndices = materialIndices;
        meshDef.vertexCount = (int) vertices.length;
        meshDef.triangleCount = (int) (indices.length / 3);
        meshDef.weldVertices = true;
        meshDef.weldTolerance = 0.001f;
        meshDef.identifyEdges = true;

        mesh = b3CreateMesh(meshDef, null, 0);

        b3SurfaceMaterial[] materials = new b3SurfaceMaterial[MATERIAL_COUNT];
        for (int i = 0; i < MATERIAL_COUNT; ++i) {
            materials[i] = makeMaterial(i);
        }

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "circuit";
        groundId = b3CreateBody(world, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.materials = materials;
        shapeDef.materialCount = MATERIAL_COUNT;
        shapeId = b3CreateMeshShape(groundId, shapeDef, mesh, b3Vec3_one);

        track(mesh);

        heatBinCount = b3MaxInt(1, (int) (totalLength / HEAT_BIN_LENGTH + 0.5f));
        binGhosts = new int[heatBinCount];

        // Station indices changed, so every body needs a fresh search
        for (int i = 0; i < bodyCount; ++i) {
            bodyStations[i] = B3_NULL_INDEX;
        }

        clear();
    }

    private void destroyCircuit() {
        if (groundId.index1 != 0) {
            b3DestroyBody(groundId);
            groundId = b3_nullBodyId;
        }

        if (mesh != null) {
            b3DestroyMesh(mesh);
            mesh = null;
        }
    }

    private void updateMaterials() {
        for (int i = 1; i < MATERIAL_COUNT; ++i) {
            b3Shape_SetMeshMaterial(shapeId, makeMaterial(i), i);
        }
    }

    private b3Pos getSpawnPosition() {
        b3Vec3 center = evaluateCenter(SPAWN_DISTANCE);
        float lateral = random.range(-0.6f, 0.6f);
        return b3ToPos(new b3Vec3(center.x, center.y + 1.2f, center.z + lateral));
    }

    private void spawnBody() {
        int type = bodyType == 0 ? 1 + spawnIndex % (5 - 1) : bodyType;
        spawnIndex += 1;

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = getSpawnPosition();
        bodyDef.rotation = random.quaternion();

        // A jammed body would fall asleep on a moving belt
        bodyDef.enableSleep = false;
        bodyDef.enableContactRecycling = contactRecycling;
        b3BodyId bodyId = b3CreateBody(world, bodyDef);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.friction = 0.6f;

        // Round bodies would roll back down the helix without it
        shapeDef.baseMaterial.rollingResistance = 0.3f;

        switch (type) {
            case 1: {
                float halfLength = (spawnIndex & 1) != 0 ? 0.4f : 0.25f;
                b3BoxHull box = b3MakeBoxHull(halfLength, 0.15f, 0.25f);
                b3CreateHullShape(bodyId, shapeDef, box.base);
            } break;

            case 2: {
                b3Capsule capsule =
                        new b3Capsule(new b3Vec3(-0.3f, 0.0f, 0.0f), new b3Vec3(0.3f, 0.0f, 0.0f), 0.15f);
                b3CreateCapsuleShape(bodyId, shapeDef, capsule);
            } break;

            case 3: {
                b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.25f);
                b3CreateSphereShape(bodyId, shapeDef, sphere);
            } break;

            default:
                b3CreateHullShape(bodyId, shapeDef, cylinderHull);
                break;
        }

        bodyIds[bodyCount] = bodyId;
        bodyStations[bodyCount] = B3_NULL_INDEX;
        bodyCount += 1;
    }

    private void destroyBodies() {
        for (int i = 0; i < bodyCount; ++i) {
            b3DestroyBody(bodyIds[i]);
        }

        bodyCount = 0;
        spawnIndex = 0;
        spawnTimer = 0;
    }

    private int findStation(b3Vec3 point, int hint) {
        int count = stations.length;
        int best = 0;
        float bestDistanceSquared = Float.MAX_VALUE;

        if (hint != B3_NULL_INDEX) {
            for (int offset = -TRACK_WINDOW; offset <= TRACK_WINDOW; ++offset) {
                int k = (hint + offset + count) % count;
                float distanceSquared = b3LengthSquared(b3Sub(point, stations[k]));
                if (distanceSquared < bestDistanceSquared) {
                    bestDistanceSquared = distanceSquared;
                    best = k;
                }
            }

            if (bestDistanceSquared < 4.0f) {
                return best;
            }
        }

        for (int k = 0; k < count; ++k) {
            float distanceSquared = b3LengthSquared(b3Sub(point, stations[k]));
            if (distanceSquared < bestDistanceSquared) {
                bestDistanceSquared = distanceSquared;
                best = k;
            }
        }

        return best;
    }

    private int getHeatBin(int station) {
        return (int) ((long) station * heatBinCount / (long) stations.length);
    }

    @Override
    void before(float dt) {
        // Contacts are computed at the start of the step and anchors stay relative to that body position.
        // A fast body moves past the margin within a step, so the end position would query the wrong
        // triangles.
        for (int i = 0; i < bodyCount; ++i) {
            contactCenters[i] = b3Body_GetWorldCenter(bodyIds[i]);
        }
    }

    @Override
    void after(float dt) {
        for (int i = 0; i < bodyCount; ++i) {
            b3BodyId bodyId = bodyIds[i];
            b3Pos position = b3Body_GetPosition(bodyId);

            // Off the belt and on the ground, so drop it back in at the start
            if (position.y < BASE_HEIGHT - 0.5f) {
                b3Body_SetTransform(bodyId, getSpawnPosition(), random.quaternion());
                b3Body_SetLinearVelocity(bodyId, b3Vec3_zero);
                b3Body_SetAngularVelocity(bodyId, b3Vec3_zero);
                bodyStations[i] = B3_NULL_INDEX;
                recycleCount += 1;
                continue;
            }

            bodyStations[i] = findStation(b3ToVec3(contactCenters[i]), bodyStations[i]);
            binGhosts[getHeatBin(bodyStations[i])] += countGhosts(bodyId, contactCenters[i]);
        }

        spawnTimer += 1;
        if (bodyCount < targetCount && spawnTimer >= spawnInterval) {
            spawnBody();
            spawnTimer = 0;
        }
    }

    @Override
    void clear() {
        super.clear();
        Arrays.fill(binGhosts, 0);
        recycleCount = 0;
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        super.draw(sink);
        for (int i = 0; i < stations.length; i++) {
            if (drawFlow && i % 5 == 0) {
                b3Vec3 p = b3MulAdd(stations[i], 0.2f, ups[i]);
                sink.line(new b3Pos(p), new b3Pos(b3MulAdd(p, 0.5f, tangents[i])),
                        stationDistances[i] < getSlideStart() ? b3_colorGreen : b3_colorOrange);
            }
            if (drawHeat && binGhosts[getHeatBin(i)] > 0) {
                sink.point(new b3Pos(lipPoints[i]), 5, b3_colorRed);
            }
        }
        sink.text(new b3Pos(0, 9, 0), bodyCount + " bodies, " + recycleCount + " recycled", b3_colorWhite);
    }
}
