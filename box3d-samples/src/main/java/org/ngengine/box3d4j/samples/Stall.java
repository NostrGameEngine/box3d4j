package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateRock;
import static org.ngengine.box3d4j.B3.b3CreateTorusMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3GetStallThreshold;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3SetStallThreshold;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct setup port of Continuous / Stall from {@code sample_continuous.cpp}.
 */
public final class Stall {
    private Stall() {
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
        addGround(world, 500.0f);

        b3MeshData mesh = b3CreateTorusMesh(200, 200, 2.0f, 1.0f);
        b3BodyDef torusDef = b3DefaultBodyDef();
        torusDef.name = "torus";
        torusDef.position.y = 2.0f;
        b3BodyId torus = b3CreateBody(world, torusDef);
        b3CreateMeshShape(torus, b3DefaultShapeDef(), mesh, b3Vec3_one);
        b3DestroyMesh(mesh);

        float savedThreshold = b3GetStallThreshold();
        b3SetStallThreshold(0.001f);
        State state = new State();
        b3BodyId focus = new b3BodyId();
        launch(world, state, focus);
        SampleControl launch = SampleControl.action("launch", "Launch", () -> launch(world, state, focus));
        return new SampleScene("stall", world, focus, null, null, List.of(launch), true,
                () -> b3SetStallThreshold(savedThreshold));
    }

    private static void launch(b3WorldId world, State state, b3BodyId focus) {
        if (b3Body_IsValid(state.bullet)) {
            b3DestroyBody(state.bullet);
        }
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.isBullet = true;
        bodyDef.name = "rock";
        bodyDef.position = new b3Pos(0.0f, 1.0f, -10.0f);
        bodyDef.linearVelocity = new b3Vec3(0.0f, 0.0f, 600.0f);
        bodyDef.angularVelocity = new b3Vec3(0.0f, 0.0f, 20.0f);
        state.bullet = b3CreateBody(world, bodyDef);
        b3HullData rock = b3CreateRock(0.25f);
        b3CreateHullShape(state.bullet, b3DefaultShapeDef(), rock);
        b3DestroyHull(rock);
        copyId(focus, state.bullet);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static void addGround(b3WorldId world, float extent) {
        b3BodyDef def = b3DefaultBodyDef();
        def.name = "ground";
        def.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, def);
        b3CreateHullShape(ground, b3DefaultShapeDef(), b3MakeBoxHull(extent, 1.0f, extent).base);
    }

    private static final class State {
        b3BodyId bullet = new b3BodyId();
    }
}
