package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGridMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3Vec3_one;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct port of World / Far Ragdolls.
 */
public final class FarRagdolls {
    static final int COUNT = 20;
    static final float OFFSET_KILOMETERS = 1000.0f;

    private FarRagdolls() {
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
        b3Pos base = new b3Pos(1000.0f * OFFSET_KILOMETERS, 0.0f, 0.0f);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = offset(base, 0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3MeshData groundMesh = b3CreateGridMesh(20, 20, 1.0f, 1, true);
        b3CreateMeshShape(ground, b3DefaultShapeDef(), groundMesh, b3Vec3_one);

        Human[] humans = new Human[COUNT];
        for (int i = 0; i < COUNT; ++i) {
            b3Vec3 localOffset = new b3Vec3(
                    0.15f * (i - 0.5f * COUNT),
                    2.0f + 0.25f * i,
                    0.15f * (0.5f * COUNT - i));
            humans[i] = new Human();
            humans[i].create(world,
                    new b3Pos(base.x + localOffset.x, base.y + localOffset.y,
                            base.z + localOffset.z),
                    10.0f, 0.5f, 0.7f, i, null, false);
        }
        return new SampleScene("far-ragdolls", world, humans[0].pelvis(), null, null,
                List.of(), true, () -> b3DestroyMesh(groundMesh));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static b3Pos offset(b3Pos base, float x, float y, float z) {
        return new b3Pos(base.x + x, base.y + y, base.z + z);
    }
}
