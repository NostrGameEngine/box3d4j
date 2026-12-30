package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_GetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3Body_SetLinearVelocity;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of Issues / s&amp;box Ghost Collisions.
 */
public final class IssueSBoxGhostCollisions {
    public static final float SRC = 0.0254f;
    public static final float BODY_HALF_WIDTH = 16.0f * SRC;
    public static final float BODY_HALF_HEIGHT = 36.0f * SRC;

    private IssueSBoxGhostCollisions() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(worldDef);
        }
        b3WorldId world = b3CreateWorld(worldDef);
        State state = new State(world);
        state.createFloorChunk(0, -256.0f, 0.0f);
        state.createFloorChunk(1, 0.0f, 256.0f);
        state.createCharacter();
        List<SampleControl> controls = List.of(
                SampleControl.decimal("walk-speed-x", "Walk Speed X (inch/s)",
                        () -> state.walkSpeedX / SRC, (Float value) -> state.walkSpeedX = value * SRC,
                        100, 400, 10, 0),
                SampleControl.decimal("walk-speed-z", "Walk Speed Z (inch/s)",
                        () -> state.walkSpeedZ / SRC, (Float value) -> state.walkSpeedZ = value * SRC,
                        10, 100, 5, 0),
                SampleControl.action("reset-counters", "Reset Counters", state::resetCounters));
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            for (int i = 0; i < state.launchMarkerCount; ++i) {
                sink.point(state.launchMarkers[i], 8.0f, b3_colorRed);
            }
            b3Pos position = b3Body_GetPosition(state.character);
            b3Vec3 velocity = b3Body_GetLinearVelocity(state.character);
            sink.text(position, String.format(java.util.Locale.ROOT,
                    "ghost launches: %d, worst: %.2f m/s; vertical: %.2f m/s",
                    state.launchCount, state.maxLaunchSpeed, velocity.y), b3_colorWhite);
        };
        return new SampleScene("issue-sbox-ghost-collisions", world, state.character,
                state::beforeStep, state::afterStep, controls, true, state::close, overlay);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static final class State {
        private static final int HALF_WIDTH_U = 64;
        private static final int TILE_SIZE_U = 32;
        private static final float BEAM_PITCH_U = 22.0f;
        private static final float BEAM_WIDTH_U = 12.0f;
        private static final float CHAMFER_WIDTH_U = 1.5f;
        private static final float CHAMFER_DROP_U = 1.0f;
        private static final float PIT_DEPTH_U = 24.0f;
        private static final int BEAM_COUNT = 9;
        private static final float BEAM_REGION_0 = -94.0f;
        private static final float BEAM_REGION_1 = 94.0f;
        private static final float WALK_RANGE_X = 3.5f;
        private static final float WALK_RANGE_Z = 0.5f;
        private static final float LAUNCH_THRESHOLD = 0.5f;

        final b3WorldId world;
        final b3MeshData[] meshes = new b3MeshData[2];
        final b3BodyId character = new b3BodyId();
        final b3Pos[] launchMarkers = new b3Pos[64];
        float walkDirectionX = 1.0f;
        float walkDirectionZ = 1.0f;
        float walkSpeedX = 350.0f * SRC;
        float walkSpeedZ = 20.0f * SRC;
        int launchCount;
        float maxLaunchSpeed;
        boolean wasLaunched;
        int launchMarkerCount;

        State(b3WorldId world) {
            this.world = world;
        }

        void createCharacter() {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.position = new b3Pos(-WALK_RANGE_X, BODY_HALF_HEIGHT + 0.1f, 0);
            bodyDef.fixedRotation = true;
            bodyDef.enableSleep = false;
            bodyDef.enableContactRecycling = false;
            bodyDef.gravityScale = 2.03f;
            bodyDef.name = "character";
            copy(character, b3CreateBody(world, bodyDef));
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            shapeDef.baseMaterial.friction = 0.0f;
            shapeDef.baseMaterial.restitution = 0.0f;
            float volume = 8.0f * BODY_HALF_WIDTH * BODY_HALF_HEIGHT * BODY_HALF_WIDTH;
            shapeDef.density = 500.0f / volume;
            shapeDef.enableSpeculativeContact = false;
            b3CreateHullShape(character, shapeDef,
                    b3MakeBoxHull(BODY_HALF_WIDTH, BODY_HALF_HEIGHT, BODY_HALF_WIDTH).base);
        }

        void beforeStep(float timeStep) {
            b3Pos position = b3Body_GetPosition(character);
            if (position.x > WALK_RANGE_X) {
                walkDirectionX = -1.0f;
            } else if (position.x < -WALK_RANGE_X) {
                walkDirectionX = 1.0f;
            }
            if (position.z > WALK_RANGE_Z) {
                walkDirectionZ = -1.0f;
            } else if (position.z < -WALK_RANGE_Z) {
                walkDirectionZ = 1.0f;
            }
            b3Vec3 velocity = b3Body_GetLinearVelocity(character);
            velocity.x = walkDirectionX * walkSpeedX;
            velocity.z = walkDirectionZ * walkSpeedZ;
            b3Body_SetLinearVelocity(character, velocity);
        }

        void afterStep(float timeStep) {
            b3Pos position = b3Body_GetPosition(character);
            b3Vec3 velocity = b3Body_GetLinearVelocity(character);
            boolean grounded = position.y < BODY_HALF_HEIGHT + 0.01f + 4.0f * SRC;
            boolean launched = velocity.y > LAUNCH_THRESHOLD;
            if (grounded && launched && !wasLaunched) {
                ++launchCount;
                maxLaunchSpeed = b3MaxFloat(maxLaunchSpeed, velocity.y);
                if (launchMarkerCount < launchMarkers.length) {
                    launchMarkers[launchMarkerCount++] = position.copy();
                }
            }
            wasLaunched = launched;
        }

        void resetCounters() {
            launchCount = 0;
            maxLaunchSpeed = 0.0f;
            launchMarkerCount = 0;
        }

        void close() {
            for (b3MeshData mesh : meshes) {
                if (mesh != null) {
                    b3DestroyMesh(mesh);
                }
            }
        }

        void createFloorChunk(int chunk, float x0, float x1) {
            ArrayList<b3Vec3> vertices = new ArrayList<>();
            ArrayList<Integer> indices = new ArrayList<>();
            float[][] slabSpans = { { -256.0f, BEAM_REGION_0 }, { BEAM_REGION_1, 256.0f } };
            for (float[] slab : slabSpans) {
                float[] span = clipSpan(slab[0], slab[1], x0, x1);
                if (span == null) {
                    continue;
                }
                for (float tileX = span[0]; tileX < span[1]; tileX += TILE_SIZE_U) {
                    float tileX1 = b3MinFloat(tileX + TILE_SIZE_U, span[1]);
                    for (int tileZ = -HALF_WIDTH_U; tileZ < HALF_WIDTH_U; tileZ += TILE_SIZE_U) {
                        int hash = hash(((int) tileX * 73856093) ^ (tileZ * 19349663)
                                ^ (chunk * (int) 2654435761L));
                        float[] cells = { 4.0f, 8.0f, 16.0f };
                        emitPatch(vertices, indices, tileX, tileX1, tileZ, tileZ + TILE_SIZE_U,
                                0.0f, cells[Integer.remainderUnsigned(hash, 3)]);
                    }
                }
            }

            float pitTop = -CHAMFER_DROP_U;
            float pitBottom = -PIT_DEPTH_U;
            for (int k = 0; k < BEAM_COUNT; ++k) {
                float beamX = BEAM_REGION_0 + BEAM_PITCH_U * k;
                boolean pitLeft = k > 0;
                boolean pitRight = k < BEAM_COUNT - 1;
                float top0 = pitLeft ? beamX + CHAMFER_WIDTH_U : beamX;
                float top1 = pitRight ? beamX + BEAM_WIDTH_U - CHAMFER_WIDTH_U : beamX + BEAM_WIDTH_U;
                float[] span = clipSpan(top0, top1, x0, x1);
                if (span != null) {
                    emitPatch(vertices, indices, span[0], span[1], -HALF_WIDTH_U,
                            HALF_WIDTH_U, 0.0f, 8.0f);
                }
                if (pitLeft && beamX >= x0 && beamX < x1) {
                    emitSlope(vertices, indices, beamX, pitTop, beamX + CHAMFER_WIDTH_U, 0.0f, 8.0f);
                }
                if (pitRight && beamX + BEAM_WIDTH_U > x0 && beamX + BEAM_WIDTH_U <= x1) {
                    emitSlope(vertices, indices, beamX + BEAM_WIDTH_U, pitTop,
                            beamX + BEAM_WIDTH_U - CHAMFER_WIDTH_U, 0.0f, 8.0f);
                }
                if (pitRight) {
                    float pitLeftX = beamX + BEAM_WIDTH_U;
                    float pitRightX = beamX + BEAM_PITCH_U;
                    if (pitLeftX >= x0 && pitLeftX < x1) {
                        emitWall(vertices, indices, pitLeftX, pitBottom, pitTop, 1, 16.0f);
                    }
                    if (pitRightX > x0 && pitRightX <= x1) {
                        emitWall(vertices, indices, pitRightX, pitBottom, pitTop, -1, 16.0f);
                    }
                    span = clipSpan(pitLeftX, pitRightX, x0, x1);
                    if (span != null) {
                        emitPatch(vertices, indices, span[0], span[1],
                                -HALF_WIDTH_U, HALF_WIDTH_U, pitBottom, 16.0f);
                    }
                }
            }

            b3MeshDef meshDef = new b3MeshDef();
            meshDef.vertices = vertices.toArray(new b3Vec3[0]);
            meshDef.indices = indices.stream().mapToInt(Integer::intValue).toArray();
            meshDef.vertexCount = meshDef.vertices.length;
            meshDef.triangleCount = meshDef.indices.length / 3;
            meshDef.weldVertices = true;
            meshDef.weldTolerance = 0.005f;
            meshDef.identifyEdges = true;
            meshes[chunk] = b3CreateMesh(meshDef, null, 0);
            b3BodyId body = b3CreateBody(world, b3DefaultBodyDef());
            b3CreateMeshShape(body, b3DefaultShapeDef(), meshes[chunk], b3Vec3_one);
        }

        private static int hash(int value) {
            value ^= value >>> 16;
            value *= 0x7feb352d;
            value ^= value >>> 15;
            value *= 0x846ca68b;
            value ^= value >>> 16;
            return value;
        }

        private static float[] clipSpan(float a0, float a1, float c0, float c1) {
            float out0 = b3MaxFloat(a0, c0);
            float out1 = b3MinFloat(a1, c1);
            return out1 - out0 > 0.01f ? new float[] { out0, out1 } : null;
        }

        private static void emitTriangle(ArrayList<b3Vec3> vertices, ArrayList<Integer> indices,
                b3Vec3 a, b3Vec3 b, b3Vec3 c) {
            int base = vertices.size();
            vertices.add(a);
            vertices.add(b);
            vertices.add(c);
            indices.add(base);
            indices.add(base + 1);
            indices.add(base + 2);
        }

        private static void emitPatch(ArrayList<b3Vec3> vertices, ArrayList<Integer> indices,
                float x0, float x1, float z0, float z1, float y, float cell) {
            if (x1 - x0 < 0.01f) {
                return;
            }
            int countX = (int) ((x1 - x0) / cell + 0.99f);
            int countZ = (int) ((z1 - z0) / cell + 0.99f);
            for (int x = 0; x < countX; ++x) {
                for (int z = 0; z < countZ; ++z) {
                    float cellX0 = x0 + (x1 - x0) * x / countX;
                    float cellX1 = x0 + (x1 - x0) * (x + 1) / countX;
                    float cellZ0 = z0 + (z1 - z0) * z / countZ;
                    float cellZ1 = z0 + (z1 - z0) * (z + 1) / countZ;
                    b3Vec3 a = new b3Vec3(SRC * cellX0, SRC * y, SRC * cellZ0);
                    b3Vec3 b = new b3Vec3(SRC * cellX1, SRC * y, SRC * cellZ0);
                    b3Vec3 c = new b3Vec3(SRC * cellX1, SRC * y, SRC * cellZ1);
                    b3Vec3 d = new b3Vec3(SRC * cellX0, SRC * y, SRC * cellZ1);
                    if (((x + z) & 1) != 0) {
                        emitTriangle(vertices, indices, a, d, c);
                        emitTriangle(vertices, indices, a.copy(), c.copy(), b);
                    } else {
                        emitTriangle(vertices, indices, a, d, b);
                        emitTriangle(vertices, indices, b.copy(), d.copy(), c);
                    }
                }
            }
        }

        private static void emitSlope(ArrayList<b3Vec3> vertices, ArrayList<Integer> indices,
                float xLow, float yLow, float xHigh, float yHigh, float zCell) {
            int countZ = (int) (2.0f * HALF_WIDTH_U / zCell + 0.99f);
            for (int z = 0; z < countZ; ++z) {
                float z0 = -HALF_WIDTH_U + 2.0f * HALF_WIDTH_U * z / countZ;
                float z1 = -HALF_WIDTH_U + 2.0f * HALF_WIDTH_U * (z + 1) / countZ;
                b3Vec3 l0 = new b3Vec3(SRC * xLow, SRC * yLow, SRC * z0);
                b3Vec3 l1 = new b3Vec3(SRC * xLow, SRC * yLow, SRC * z1);
                b3Vec3 h0 = new b3Vec3(SRC * xHigh, SRC * yHigh, SRC * z0);
                b3Vec3 h1 = new b3Vec3(SRC * xHigh, SRC * yHigh, SRC * z1);
                emitTriangle(vertices, indices, l0, l1, h1);
                emitTriangle(vertices, indices, l0.copy(), h1.copy(), h0);
            }
        }

        private static void emitWall(ArrayList<b3Vec3> vertices, ArrayList<Integer> indices,
                float x, float y0, float y1, int facing, float zCell) {
            int countZ = (int) (2.0f * HALF_WIDTH_U / zCell + 0.99f);
            for (int z = 0; z < countZ; ++z) {
                float z0 = -HALF_WIDTH_U + 2.0f * HALF_WIDTH_U * z / countZ;
                float z1 = -HALF_WIDTH_U + 2.0f * HALF_WIDTH_U * (z + 1) / countZ;
                b3Vec3 b0 = new b3Vec3(SRC * x, SRC * y0, SRC * z0);
                b3Vec3 b1 = new b3Vec3(SRC * x, SRC * y0, SRC * z1);
                b3Vec3 t0 = new b3Vec3(SRC * x, SRC * y1, SRC * z0);
                b3Vec3 t1 = new b3Vec3(SRC * x, SRC * y1, SRC * z1);
                if (facing > 0) {
                    emitTriangle(vertices, indices, b0, b1, t1);
                    emitTriangle(vertices, indices, b0.copy(), t1.copy(), t0);
                } else {
                    emitTriangle(vertices, indices, b0, t0, t1);
                    emitTriangle(vertices, indices, b0.copy(), t1.copy(), b1);
                }
            }
        }

        private static void copy(b3BodyId target, b3BodyId source) {
            target.index1 = source.index1;
            target.world0 = source.world0;
            target.generation = source.generation;
        }
    }
}
