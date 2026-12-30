package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3GetHeight;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_colorAliceBlue;
import static org.ngengine.box3d4j.B3.b3_colorAqua;
import static org.ngengine.box3d4j.B3.b3_colorAquamarine;
import static org.ngengine.box3d4j.B3.b3_colorAzure;
import static org.ngengine.box3d4j.B3.b3_colorBeige;
import static org.ngengine.box3d4j.B3.b3_colorBisque;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorBlueViolet;
import static org.ngengine.box3d4j.B3.b3_colorBurlywood;
import static org.ngengine.box3d4j.B3.b3_colorCadetBlue;
import static org.ngengine.box3d4j.B3.b3_colorChartreuse;
import static org.ngengine.box3d4j.B3.b3_colorChocolate;
import static org.ngengine.box3d4j.B3.b3_colorCoral;
import static org.ngengine.box3d4j.B3.b3_colorCornflowerBlue;
import static org.ngengine.box3d4j.B3.b3_colorCrimson;
import static org.ngengine.box3d4j.B3.b3_colorCyan;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorRed;

import java.util.ArrayDeque;
import java.util.List;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3MeshNode;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct live/headless port of Mesh / Viewer and its BVH-level diagnostics.
 */
public final class MeshViewer {
    private MeshViewer() {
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
        State state = new State(world);
        List<SampleControl> controls = List.of(
                SampleControl.choice("index", "Mesh",
                        new String[] { "voxel 01", "voxel 02", "voxel 03", "voxel 04" },
                        () -> state.meshIndex, state::setMeshIndex),
                SampleControl.choice("split", "Tree split",
                        new String[] { "median split", "sah binning" },
                        () -> state.medianSplit ? 0 : 1, state::setSplit),
                SampleControl.toggle("concave-edges", "Concave edges",
                        () -> state.concaveEdges, state::setConcaveEdges),
                SampleControl.toggle("weld-vertices", "Weld vertices",
                        () -> state.weldVertices, state::setWeldVertices),
                SampleControl.decimal("tolerance", "Weld tolerance (mm)",
                        () -> state.weldToleranceMillimeters, state::setTolerance,
                        0.0f, 10.0f, 0.1f, 1),
                SampleControl.decimal("draw-level", "Draw BVH level",
                        () -> (float) state.drawLevel, state::setDrawLevel,
                        -1.0f, 32.0f, 1.0f));
        return new SampleScene("mesh-viewer", world, state.bodyId, null, null,
                controls, true, state::close, state::draw);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    static final class State {
        final b3WorldId world;
        final b3BodyId bodyId = new b3BodyId();
        final int[] degenerateTriangles = new int[64];
        ObjMeshLoader.TempMesh tempMesh;
        b3MeshData mesh;
        float area;
        float weldToleranceMillimeters = 1.5f;
        int meshIndex;
        int drawLevel = -1;
        int height;
        boolean medianSplit = true;
        boolean concaveEdges = true;
        boolean weldVertices = true;

        State(b3WorldId world) {
            this.world = world;
            loadMesh();
        }

        void setMeshIndex(int value) {
            meshIndex = Math.max(0, Math.min(3, value));
            loadMesh();
        }

        void setSplit(int value) {
            medianSplit = value == 0;
            loadMesh();
        }

        void setConcaveEdges(boolean value) {
            concaveEdges = value;
            loadMesh();
        }

        void setWeldVertices(boolean value) {
            weldVertices = value;
            loadMesh();
        }

        void setTolerance(float value) {
            weldToleranceMillimeters = value;
            loadMesh();
        }

        void setDrawLevel(float value) {
            drawLevel = Math.max(-1, Math.min(height, Math.round(value)));
        }

        private void loadMesh() {
            if (b3Body_IsValid(bodyId)) {
                b3DestroyBody(bodyId);
            }
            if (mesh != null) {
                b3DestroyMesh(mesh);
            }
            copyId(bodyId, b3CreateBody(world, b3DefaultBodyDef()));
            tempMesh = ObjMeshLoader.load(String.format(java.util.Locale.ROOT,
                    "data/meshes/voxel_mesh_%02d.obj", meshIndex + 1), 0.01f, true);
            b3MeshDef def = new b3MeshDef();
            def.vertices = tempMesh.vertices;
            def.vertexCount = tempMesh.vertices.length;
            def.indices = tempMesh.indices;
            def.triangleCount = tempMesh.indices.length / 3;
            def.materialIndices = tempMesh.materialIndices;
            def.useMedianSplit = medianSplit;
            def.identifyEdges = concaveEdges;
            def.weldVertices = weldVertices;
            def.weldTolerance = 0.001f * weldToleranceMillimeters;
            java.util.Arrays.fill(degenerateTriangles, 0);
            mesh = b3CreateMesh(def, degenerateTriangles, degenerateTriangles.length);
            b3CreateMeshShape(bodyId, b3DefaultShapeDef(), mesh, b3Vec3_one);
            area = mesh.surfaceArea;
            height = b3GetHeight(mesh);
            drawLevel = Math.max(-1, Math.min(height, drawLevel));
        }

        void draw(SampleOverlay.Sink sink) {
            BoxHullSample.axes(sink);
            drawNodes(sink);
            for (int i = 0; i < mesh.degenerateCount; ++i) {
                int triangleIndex = degenerateTriangles[i];
                int i1 = tempMesh.indices[3 * triangleIndex];
                int i2 = tempMesh.indices[3 * triangleIndex + 1];
                int i3 = tempMesh.indices[3 * triangleIndex + 2];
                b3Vec3 v1 = tempMesh.vertices[i1];
                b3Vec3 v2 = tempMesh.vertices[i2];
                b3Vec3 v3 = tempMesh.vertices[i3];
                b3Pos p1 = toPos(v1);
                b3Pos p2 = toPos(v2);
                b3Pos p3 = toPos(v3);
                b3Pos center = toPos(b3MulSV(1.0f / 3.0f, b3Add(v1, b3Add(v2, v3))));
                b3Vec3 offset = new b3Vec3(0.01f, 0.01f, 0.01f);
                sink.point(p1, 10.0f, b3_colorRed);
                sink.point(p2, 10.0f, b3_colorGreen);
                sink.point(p3, 10.0f, b3_colorBlue);
                sink.point(center, 10.0f, b3_colorCyan);
                sink.text(b3OffsetPos(center, offset), Integer.toString(triangleIndex),
                        b3_colorOrange);
                sink.text(b3OffsetPos(p1, offset), Integer.toString(i1), b3_colorRed);
                sink.text(b3OffsetPos(p2, offset), Integer.toString(i2), b3_colorGreen);
                sink.text(b3OffsetPos(p3, offset), Integer.toString(i3), b3_colorBlue);
            }
        }

        private void drawNodes(SampleOverlay.Sink sink) {
            if (drawLevel < 0 || mesh.nodes.length == 0) {
                return;
            }
            ArrayDeque<NodeLevel> queue = new ArrayDeque<>();
            queue.add(new NodeLevel(0, 0));
            while (!queue.isEmpty()) {
                NodeLevel current = queue.remove();
                if (current.level > drawLevel) {
                    break;
                }
                b3MeshNode node = mesh.nodes[current.index];
                if (current.level == drawLevel) {
                    drawBounds(sink, node, color(current.level));
                }
                if (!node.isLeaf()) {
                    queue.add(new NodeLevel(current.index + 1, current.level + 1));
                    queue.add(new NodeLevel(current.index + node.childOffset,
                            current.level + 1));
                }
            }
        }

        void close() {
            b3DestroyMesh(mesh);
        }
    }

    private static void drawBounds(SampleOverlay.Sink sink, b3MeshNode node, int color) {
        b3Pos[] p = {
                new b3Pos(node.lowerBound.x, node.lowerBound.y, node.lowerBound.z),
                new b3Pos(node.upperBound.x, node.lowerBound.y, node.lowerBound.z),
                new b3Pos(node.upperBound.x, node.upperBound.y, node.lowerBound.z),
                new b3Pos(node.lowerBound.x, node.upperBound.y, node.lowerBound.z),
                new b3Pos(node.lowerBound.x, node.lowerBound.y, node.upperBound.z),
                new b3Pos(node.upperBound.x, node.lowerBound.y, node.upperBound.z),
                new b3Pos(node.upperBound.x, node.upperBound.y, node.upperBound.z),
                new b3Pos(node.lowerBound.x, node.upperBound.y, node.upperBound.z)
        };
        int[][] edges = { { 0, 1 }, { 1, 2 }, { 2, 3 }, { 3, 0 }, { 4, 5 }, { 5, 6 }, { 6, 7 }, { 7, 4 },
                { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 } };
        for (int[] edge : edges) {
            sink.line(p[edge[0]], p[edge[1]], color);
        }
    }

    private static int color(int level) {
        int[] colors = { b3_colorAliceBlue, b3_colorAqua, b3_colorAquamarine,
                b3_colorAzure, b3_colorBeige, b3_colorBisque, b3_colorBlueViolet,
                b3_colorBurlywood, b3_colorCadetBlue, b3_colorChartreuse,
                b3_colorChocolate, b3_colorCoral, b3_colorCornflowerBlue,
                b3_colorCrimson, b3_colorCyan };
        return colors[level % colors.length];
    }

    private static b3Pos toPos(b3Vec3 value) {
        return new b3Pos(value.x, value.y, value.z);
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }

    private static final class NodeLevel {
        final int index;
        final int level;

        NodeLevel(int index, int level) {
            this.index = index;
            this.level = level;
        }
    }
}
