package org.box3d4j.samples;

import org.box3d4j.*;

import java.util.List;

import static org.box3d4j.B3.*;

/** Direct setup port of Mesh / Hollow Box. */
public final class HollowBox {
    private HollowBox() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);

        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3MeshData mesh = b3CreateHollowBoxMesh(new b3Vec3(),
            new b3Vec3(10.0f, 10.0f, 10.0f));
        b3CreateMeshShape(ground, b3DefaultShapeDef(), mesh, b3Vec3_one);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.gravityScale = 0.0f;
        bodyDef.enableSleep = false;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyId focus = new b3BodyId();

        b3HullData cylinder = b3CreateCylinder(1.0f, 0.25f, 0.0f, 8);
        b3Pos[] cylinderPositions = {
            new b3Pos(0.0f, -10.2f, 0.0f), new b3Pos(0.0f, 9.2f, 0.0f),
            new b3Pos(-9.8f, 0.0f, 0.0f), new b3Pos(9.8f, 0.0f, 0.0f),
            new b3Pos(0.0f, 0.0f, -9.8f), new b3Pos(0.0f, 0.0f, 9.8f)
        };
        for (int i = 0; i < cylinderPositions.length; ++i) {
            bodyDef.position = cylinderPositions[i];
            b3BodyId body = b3CreateBody(world, bodyDef);
            if (i == 0) copyId(focus, body);
            b3CreateHullShape(body, shapeDef, cylinder);
        }
        b3DestroyHull(cylinder);

        b3Capsule capsule = new b3Capsule(new b3Vec3(),
            new b3Vec3(0.0f, 1.0f, 0.0f), 0.25f);
        b3Pos[] capsulePositions = {
            new b3Pos(0.0f, -10.2f, 2.0f), new b3Pos(0.0f, 9.2f, 2.0f),
            new b3Pos(0.0f, -9.9f, 4.0f), new b3Pos(0.0f, 8.9f, 4.0f),
            new b3Pos(-9.8f, 2.0f, 0.0f), new b3Pos(9.8f, 2.0f, 0.0f),
            new b3Pos(0.0f, 2.0f, -9.8f), new b3Pos(0.0f, 2.0f, 9.8f)
        };
        for (b3Pos position : capsulePositions) {
            bodyDef.position = position;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateCapsuleShape(body, shapeDef, capsule);
        }

        return new SampleScene("hollow-box", world, focus, null, null,
            List.of(), true, () -> b3DestroyMesh(mesh),
            SampleOverlaySupport.axes(
                new b3WorldTransform(new b3Pos(0.0f, 0.01f, 0.0f), b3Quat_identity), 1.0f));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }
}
