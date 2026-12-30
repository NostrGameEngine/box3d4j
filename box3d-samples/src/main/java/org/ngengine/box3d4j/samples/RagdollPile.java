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
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct debug-build fixture port of Ragdoll / Pile (eight humans).
 */
public final class RagdollPile {
    private static final int COUNT = 8;

    private RagdollPile() {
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
        b3BodyDef groundDef = b3DefaultBodyDef();
        groundDef.position = new b3Pos(0.0f, -1.0f, 0.0f);
        b3BodyId ground = b3CreateBody(world, groundDef);
        b3MeshData mesh = b3CreateGridMesh(20, 20, 1.0f, 1, true);
        b3CreateMeshShape(ground, b3DefaultShapeDef(), mesh, b3Vec3_one);
        Human[] humans = new Human[COUNT];
        for (int i = 0; i < COUNT; ++i) {
            humans[i] = new Human();
            humans[i].create(world, new b3Pos(0.1f * i, 2.0f + 0.5f * i,
                    -0.1f * i), 10.0f, 0.5f, 0.7f, i, null, false);
        }
        b3BodyId focus = humans[0].pelvis();
        return new SampleScene("ragdoll-pile", world, focus, null, null,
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
}
