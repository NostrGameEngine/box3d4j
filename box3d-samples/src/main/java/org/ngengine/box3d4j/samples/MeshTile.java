package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;

import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3CompoundData;
import org.ngengine.box3d4j.b3CompoundDef;
import org.ngengine.box3d4j.b3CompoundMeshDef;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct setup port of Compound / Mesh Tile from {@code sample_compound.cpp}.
 */
public final class MeshTile {
    private MeshTile() {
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
        float a = 4.0f;
        b3MeshData box = b3CreateBoxMesh(b3Vec3_zero, new b3Vec3(a, 0.5f * a, a), true);
        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3CompoundMeshDef[] meshes = new b3CompoundMeshDef[4];
        SampleRandom random = new SampleRandom(12345);
        int index = 0;
        for (int i = 0; i < 2; ++i) {
            for (int j = 0; j < 2; ++j) {
                b3CompoundMeshDef mesh = new b3CompoundMeshDef();
                mesh.meshData = box;
                mesh.transform = new b3Transform(new b3Vec3((2.0f * i - 2.0f) * a,
                        random.range(-0.5f, 0.25f) * a, (2.0f * j - 2.0f) * a), b3Quat_identity);
                mesh.scale = b3Vec3_one;
                mesh.materials = new b3SurfaceMaterial[] { material };
                mesh.materialCount = 1;
                meshes[index++] = mesh;
            }
        }
        b3CompoundDef def = new b3CompoundDef();
        def.meshes = meshes;
        def.meshCount = meshes.length;
        b3CompoundData compound = b3CreateCompound(def);
        b3DestroyMesh(box);
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3CreateCompoundShape(ground, b3DefaultShapeDef(), compound);
        b3DestroyCompound(compound);
        SampleOverlay overlay = SampleOverlaySupport.axes(
                new b3WorldTransform(new b3Pos(0.0f, 0.01f, 0.0f), b3Quat_identity), 1.0f);
        return new SampleScene("mesh-tile", world, ground, null, null,
                java.util.List.of(), true, null, overlay);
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
