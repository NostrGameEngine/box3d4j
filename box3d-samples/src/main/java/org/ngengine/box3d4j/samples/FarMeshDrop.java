package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3World_GetBodyEvents;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of World / Far Mesh Drop and shared CreateMeshDrop fixture.
 */
public final class FarMeshDrop {
    static final float OFFSET_KILOMETERS = 1000.0f;
    static final int GRID_COUNT = 20;

    private FarMeshDrop() {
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
        b3Pos base = new b3Pos(1000.0f * OFFSET_KILOMETERS, 0.0f,
                1000.0f * OFFSET_KILOMETERS);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = base.copy();
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3MeshData mesh = b3CreateWaveMesh(40, 40, 1.0f, 0.5f, 0.1f, 0.2f);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.filter.categoryBits = 1;
        b3CreateMeshShape(ground, shapeDef, mesh, b3Vec3_one);

        b3HullData box = b3MakeBoxHull(0.02f, 0.2f, 0.04f).base;
        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        shapeDef = b3DefaultShapeDef();
        shapeDef.baseMaterial.rollingResistance = 0.1f;
        shapeDef.filter.categoryBits = 2;
        shapeDef.filter.maskBits = 1;
        SampleRandom random = new SampleRandom((int) 3963634789L);
        b3BodyId focus = new b3BodyId();
        for (int i = 0; i < GRID_COUNT; ++i) {
            for (int j = 0; j < GRID_COUNT; ++j) {
                b3Vec3 linearVelocity = random.uniform(-1.0f, 1.0f);
                b3Vec3 angularVelocity = random.uniform(-5.0f, 5.0f);
                bodyDef.position = new b3Pos(base.x + 0.5f * (i - 0.5f * GRID_COUNT),
                        base.y + 5.0f, base.z + 0.5f * (j - 0.5f * GRID_COUNT));
                bodyDef.linearVelocity = linearVelocity;
                bodyDef.angularVelocity = angularVelocity;
                b3BodyId body = b3CreateBody(world, bodyDef);
                b3CreateHullShape(body, shapeDef, box);
                if (i == 0 && j == 0) {
                    copy(focus, body);
                }
            }
        }

        State state = new State();
        SampleScene.StepHook afterStep = (float timeStep) -> {
            ++state.stepCount;
            if (!state.failed && state.stepCount >= 300
                    && b3World_GetBodyEvents(world).moveCount > 0) {
                state.failed = true;
            }
        };
        return new SampleScene("far-mesh-drop", world, focus, null, afterStep,
                List.of(), true, () -> b3DestroyMesh(mesh));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void copy(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static final class State {
        int stepCount;
        boolean failed;
    }
}
