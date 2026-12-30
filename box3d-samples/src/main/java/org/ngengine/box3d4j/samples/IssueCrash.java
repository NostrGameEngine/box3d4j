package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWeldJoint;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWeldJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3WeldJointDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of Issues / Crash.
 */
public final class IssueCrash {
    private IssueCrash() {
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
        bodyDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3MeshData gridMesh = b3CreateGridMesh(20, 20, 2.0f, 0, true);
        b3CreateMeshShape(ground, b3DefaultShapeDef(), gridMesh, b3Vec3_one);

        bodyDef = b3DefaultBodyDef();
        bodyDef.type = b3_dynamicBody;
        bodyDef.position = new b3Pos(2.0f, 4.0f, 0.0f);
        b3BodyId body1 = b3CreateBody(world, bodyDef);
        b3HullData box = b3MakeBoxHull(0.5f, 0.5f, 0.5f).base;
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateHullShape(body1, shapeDef, box);
        bodyDef.position = new b3Pos(-2.0f, 4.0f, 0.0f);
        b3BodyId body2 = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body2, shapeDef, box);

        SampleControl addJoint = SampleControl.action("add-joint", "Add Joint", () -> {
            b3WeldJointDef jointDef = b3DefaultWeldJointDef();
            jointDef.base.bodyIdA = body1;
            jointDef.base.bodyIdB = body2;
            b3CreateWeldJoint(world, jointDef);
        });
        return new SampleScene("issue-crash", world, body1, null, null,
                List.of(addJoint), true, () -> b3DestroyMesh(gridMesh));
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
