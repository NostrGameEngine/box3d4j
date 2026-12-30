package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreatePlatformMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of Issues / s&amp;box mover.
 */
public final class IssueSBoxMover {
    private IssueSBoxMover() {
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

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(-10.0f, 0.0f, -10.0f);
        b3BodyId terrainBody = b3CreateBody(world, bodyDef);
        b3HeightFieldData heightField = b3CreateGrid(40, 40,
                new b3Vec3(0.5f, 1.0f, 0.5f), false);
        b3CreateHeightFieldShape(terrainBody, b3DefaultShapeDef(), heightField);
        b3MeshData gridMesh = b3CreateGridMesh(40, 40, 0.5f, 1, true);

        bodyDef = b3DefaultBodyDef();
        b3BodyId platformBody = b3CreateBody(world, bodyDef);
        b3MeshData boxMesh = b3CreatePlatformMesh(new b3Vec3(0.0f, 0.5f, 0.0f),
                1.0f, 2.0f, 5.0f);
        b3CreateMeshShape(platformBody, b3DefaultShapeDef(), boxMesh, b3Vec3_one);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(0.0f, 3.5f, 0.0f);
        bodyDef.fixedRotation = true;
        bodyDef.enableContactRecycling = false;
        b3BodyId mover = b3CreateBody(world, bodyDef);
        b3CreateHullShape(mover, b3DefaultShapeDef(),
                b3MakeBoxHull(0.25f, 1.0f, 0.25f).base);

        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            b3Pos origin = new b3Pos(0.0f, 1.1f, 0.0f);
            sink.line(origin, new b3Pos(3.0f, 1.1f, 0.0f), b3_colorRed);
            sink.line(origin, new b3Pos(0.0f, 4.1f, 0.0f), b3_colorGreen);
            sink.line(origin, new b3Pos(0.0f, 1.1f, 3.0f), b3_colorBlue);
        };
        SampleScene.CloseHook close = () -> {
            b3DestroyMesh(boxMesh);
            b3DestroyHeightField(heightField);
            b3DestroyMesh(gridMesh);
        };
        return new SampleScene("issue-sbox-mover", world, mover, null, null,
                java.util.List.of(), true, close, overlay);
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
