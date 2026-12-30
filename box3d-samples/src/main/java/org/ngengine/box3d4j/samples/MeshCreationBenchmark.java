package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;

import java.util.List;
import java.util.Locale;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct construction-loop port of Mesh / Creation Benchmark.
 */
public final class MeshCreationBenchmark {
    private MeshCreationBenchmark() {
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
        State state = new State();
        return new SampleScene("mesh-creation-benchmark", world, new b3BodyId(),
                (float timeStep) -> state.step(), null, List.of(), false);
    }

    public static Result run(int steps) {
        State state = new State();
        int count = Math.max(1, steps);
        for (int i = 0; i < count; ++i) {
            state.step();
        }
        return new Result(state.triangleCount, state.meshes.length);
    }

    private static final class State {
        final ObjMeshLoader.TempMesh[] meshes = new ObjMeshLoader.TempMesh[4];
        int triangleCount;

        State() {
            for (int i = 0; i < meshes.length; ++i) {
                meshes[i] = ObjMeshLoader.load(String.format(Locale.ROOT,
                        "data/meshes/voxel_mesh_%02d.obj", i + 1), 0.01f, true);
            }
        }

        void step() {
            int total = 0;
            for (ObjMeshLoader.TempMesh source : meshes) {
                b3MeshDef def = new b3MeshDef();
                def.vertices = source.vertices;
                def.vertexCount = source.vertices.length;
                def.indices = source.indices;
                def.triangleCount = source.indices.length / 3;
                def.materialIndices = source.materialIndices;
                def.useMedianSplit = true;
                def.identifyEdges = false;
                def.weldVertices = true;
                def.weldTolerance = 0.0015f;
                b3MeshData mesh = b3CreateMesh(def, null, 0);
                total += mesh.triangleCount;
                b3DestroyMesh(mesh);
            }
            triangleCount = total;
        }
    }

    public static final class Result {
        public final int triangleCount;
        public final int meshCount;

        Result(int triangleCount, int meshCount) {
            this.triangleCount = triangleCount;
            this.meshCount = meshCount;
        }

        public String toLine() {
            return String.format(Locale.ROOT, "mesh-creation-benchmark %d %d",
                    triangleCount, meshCount);
        }
    }
}
