package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.b3Body_SetTransform;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateBoxMesh;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeDebugColor;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3World_GetBounds;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3_colorSteelBlue;
import static org.ngengine.box3d4j.B3.b3_colorTan;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_debugMaterialMatte;
import static org.ngengine.box3d4j.B3.b3_debugMaterialMetallic;
import static org.ngengine.box3d4j.B3.b3_debugMaterialSoft;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.jme3.asset.DesktopAssetManager;
import com.jme3.material.RenderState;
import com.jme3.math.ColorRGBA;
import com.jme3.math.Triangle;
import com.jme3.math.Vector2f;
import com.jme3.math.Vector3f;
import com.jme3.renderer.Camera;
import com.jme3.renderer.queue.RenderQueue;
import com.jme3.scene.Geometry;
import com.jme3.scene.Mesh;
import com.jme3.scene.Node;
import com.jme3.scene.Spatial;
import com.jme3.scene.VertexBuffer;
import java.nio.FloatBuffer;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3Mesh;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.samples.BenchmarkLargePyramid;
import org.ngengine.box3d4j.samples.BoxHullSample;
import org.ngengine.box3d4j.samples.FarStack;
import org.ngengine.box3d4j.samples.HeightField;
import org.ngengine.box3d4j.samples.HelloWorld;
import org.ngengine.box3d4j.samples.IssueHullCrash;
import org.ngengine.box3d4j.samples.MeshViewer;
import org.ngengine.box3d4j.samples.MoverOverlap;
import org.ngengine.box3d4j.samples.RayCurtain;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;
import org.ngengine.box3d4j.samples.SimpleCompound;
import org.ngengine.box3d4j.samples.TriangleAndHull;
import org.junit.jupiter.api.Test;

final class DebugSceneRendererTest {
    @Test
    void completedPhysicsSnapshotsInterpolateWithoutReadingTheWorldAgain() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        b3WorldDef worldDef = b3DefaultWorldDef();
        renderer.hooks().applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, b3DefaultShapeDef(),
                    new b3Sphere(new b3Vec3(), 0.5f));
            renderer.render(world);
            Node shapes = (Node) root.getChild("Box3D shapes");
            Spatial shape = shapes.getChild(0);
            assertEquals(0.0f, shape.getLocalTranslation().x, 1.0e-6f);

            b3Body_SetTransform(body, new b3Pos(10.0f, 0.0f, 0.0f), b3Quat_identity);
            renderer.capture(world, SampleOverlay.EMPTY);
            renderer.present(0.5f);
            assertEquals(5.0f, shape.getLocalTranslation().x, 1.0e-5f);

            for (int step = 2; step <= 6; step++) {
                b3Body_SetTransform(body, new b3Pos(10.0f * step, 0.0f, 0.0f), b3Quat_identity);
                renderer.capture(world, SampleOverlay.EMPTY);
                renderer.present(0.0f);
                assertEquals(10.0f * (step - 1), shape.getLocalTranslation().x, 1.0e-5f);
            }
            renderer.present(1.0f);
            assertEquals(60.0f, shape.getLocalTranslation().x, 1.0e-5f);
        } finally {
            b3DestroyWorld(world);
            renderer.present(1.0f);
        }
    }

    @Test
    void physicsThreadShapeDestructionIsAppliedOnlyByPresentationThread() throws Exception {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        b3WorldDef worldDef = b3DefaultWorldDef();
        renderer.hooks().applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateSphereShape(body, b3DefaultShapeDef(),
                    new b3Sphere(new b3Vec3(), 0.5f));
            renderer.render(world);
            assertEquals(1, renderer.renderedShapeCount());

            Thread physics = new Thread(() -> b3DestroyBody(body), "test-physics");
            physics.start();
            physics.join();
            assertEquals(1, renderer.renderedShapeCount(),
                    "destroy callback must only enqueue scene-graph work");
            renderer.present(1.0f);
            assertEquals(0, renderer.renderedShapeCount());
        } finally {
            b3DestroyWorld(world);
            renderer.present(1.0f);
        }
    }

    @Test
    void referenceGridIsCenteredOnTheHorizontalXZPlane() {
        Geometry grid = Box3D4JDebugger.createReferenceGrid(new DesktopAssetManager(true));
        assertEquals(-20.0f, grid.getLocalTranslation().x);
        assertEquals(0.05f, grid.getLocalTranslation().y);
        assertEquals(-20.0f, grid.getLocalTranslation().z);
        assertEquals(0.0f, grid.getLocalRotation().getX());
        assertEquals(0.0f, grid.getLocalRotation().getY());
        assertEquals(0.0f, grid.getLocalRotation().getZ());
        assertEquals(1.0f, grid.getLocalRotation().getW());

        FloatBuffer positions = (FloatBuffer) grid.getMesh()
                .getBuffer(VertexBuffer.Type.Position).getData();
        float minX = Float.POSITIVE_INFINITY;
        float maxX = Float.NEGATIVE_INFINITY;
        float minZ = Float.POSITIVE_INFINITY;
        float maxZ = Float.NEGATIVE_INFINITY;
        for (int i = 0; i < positions.limit(); i += 3) {
            float x = positions.get(i);
            float y = positions.get(i + 1);
            float z = positions.get(i + 2);
            assertEquals(0.0f, y, "the Grid mesh is natively horizontal in jMonkeyEngine");
            minX = Math.min(minX, x);
            maxX = Math.max(maxX, x);
            minZ = Math.min(minZ, z);
            maxZ = Math.max(maxZ, z);
        }
        assertEquals(-20.0f, minX + grid.getLocalTranslation().x);
        assertEquals(20.0f, maxX + grid.getLocalTranslation().x);
        assertEquals(-20.0f, minZ + grid.getLocalTranslation().z);
        assertEquals(20.0f, maxZ + grid.getLocalTranslation().z);
    }

    @Test
    void cameraFitFacesThinScenesAlongTheirNarrowAxis() {
        Vector3f planarZ = Box3D4JDebugger.fitDirection(new Vector3f(100.0f, 100.0f, 1.0f));
        assertTrue(planarZ.z > 0.95f);
        Vector3f planarX = Box3D4JDebugger.fitDirection(new Vector3f(1.0f, 100.0f, 100.0f));
        assertTrue(planarX.x > 0.95f);
        Vector3f volume = Box3D4JDebugger.fitDirection(new Vector3f(20.0f, 20.0f, 20.0f));
        assertTrue(volume.x > 0.5f && volume.z > 0.5f);
    }

    @Test
    void cameraDepthRangeTracksSceneInsteadOfUsingAHugeFixedRatio() {
        Vector2f large = Box3D4JDebugger.depthRange(205.0f, 71.0f);
        assertTrue(large.x > 100.0f);
        assertTrue(large.y / large.x < 3.0f,
                "a fitted Large Pyramid should use most of the depth buffer precision");

        Vector2f inside = Box3D4JDebugger.depthRange(1.0f, 71.0f);
        assertEquals(0.1f, inside.x);
        assertTrue(inside.y > 90.0f, "zooming into the scene must not clip its far side");
    }

    @Test
    void projectionCentersTheSceneBesideTheSidebarAndKeepsTheGridVisible() {
        Camera camera = new Camera(1280, 800);
        camera.setParallelProjection(false);
        camera.setLocation(new Vector3f(0, 0, 10));
        camera.lookAt(Vector3f.ZERO, Vector3f.UNIT_Y);
        Vector2f range = Box3D4JDebugger.depthRange(10.0f, 1.0f);
        Box3D4JDebugger.configureProjection(camera, 920.0f, range);
        Vector3f center = camera.getScreenCoordinates(Vector3f.ZERO);
        assertEquals(460.0f, center.x, 0.001f);
        assertEquals(400.0f, center.y, 0.001f);
        assertTrue(range.x < 1.0f);
        assertTrue(range.y > 10.0f + (float) Math.sqrt(20 * 20 + 20 * 20));
    }

    @Test
    void largePyramidSharesMeshesAndUsesHardwareInstancing() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        try (SampleScene scene = BenchmarkLargePyramid.createScene(renderer.hooks())) {
            renderer.render(scene.worldId());
            assertEquals(5051, renderer.renderedShapeCount());
            assertEquals(2, renderer.cachedMeshCount());
            assertEquals(2, renderer.instancedBatchCount());
        }
    }

    @Test
    void smallScenesUseValidInstancedGeometryToo() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        try (SampleScene scene = HelloWorld.createScene(renderer.hooks())) {
            renderer.render(scene.worldId());
            assertEquals(2, renderer.renderedShapeCount());
            assertEquals(2, renderer.instancedBatchCount());
            b3AABB bounds = renderer.recommendedViewBounds(scene.worldId(), scene.viewBounds());
            assertTrue(bounds.upperBound.x - bounds.lowerBound.x < 5.0f,
                    "camera fitting must ignore the large static tutorial floor");
            assertEquals(0.0f, bounds.lowerBound.y, 0.001f, "the landing must stay in view");
        }
    }

    @Test
    void statePaletteUsesDistinctColorsAndPhongResponses() {
        assertTrue(DebugSceneRenderer.viewerColor(
                b3MakeDebugColor(b3_colorTan, b3_debugMaterialSoft)).r > 0.8f);
        assertTrue(DebugSceneRenderer.viewerColor(
                b3MakeDebugColor(b3_colorSteelBlue, b3_debugMaterialMetallic)).b > 0.7f);
        assertTrue(DebugSceneRenderer.phongSpecular(b3_debugMaterialMetallic).r > DebugSceneRenderer
                .phongSpecular(b3_debugMaterialMatte).r);
        assertTrue(DebugSceneRenderer.phongShininess(b3_debugMaterialMetallic) > DebugSceneRenderer
                .phongShininess(b3_debugMaterialMatte));
    }

    @Test
    void largePyramidFallsBackToSoftwareBatchesWithoutMeshInstancing() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root, false);
        try (SampleScene scene = BenchmarkLargePyramid.createScene(renderer.hooks())) {
            renderer.render(scene.worldId());
            assertEquals(5051, renderer.renderedShapeCount());
            assertEquals(2, renderer.cachedMeshCount());
            assertEquals(0, renderer.instancedBatchCount());
            assertEquals(2, renderer.softwareBatchCount());
        }
    }

    @Test
    void hullFacesBecomeRenderableTriangles() {
        Mesh mesh = DebugSceneRenderer.hullMesh(b3MakeBoxHull(1.0f, 2.0f, 3.0f).base);
        assertEquals(Mesh.Mode.Triangles, mesh.getMode());
        assertEquals(12, mesh.getTriangleCount());
        assertEquals(24, mesh.getVertexCount());
        assertNotNull(mesh.getBuffer(VertexBuffer.Type.Normal));
        Triangle triangle = new Triangle();
        FloatBuffer vertexNormals = mesh.getFloatBuffer(VertexBuffer.Type.Normal);
        int[] triangleIndices = new int[3];
        for (int i = 0; i < mesh.getTriangleCount(); ++i) {
            mesh.getTriangle(i, triangle);
            Vector3f normal = triangle.get2().subtract(triangle.get1()).cross(
                    triangle.get3().subtract(triangle.get1()));
            Vector3f center = triangle.get1().add(triangle.get2()).addLocal(triangle.get3())
                    .divideLocal(3.0f);
            assertTrue(normal.dot(center) > 0.0f, "triangle " + i + " must face outwards");
            mesh.getTriangle(i, triangleIndices);
            int normalIndex = 3 * triangleIndices[0];
            Vector3f lightingNormal = new Vector3f(vertexNormals.get(normalIndex),
                    vertexNormals.get(normalIndex + 1), vertexNormals.get(normalIndex + 2));
            assertTrue(normal.dot(lightingNormal) > 0.0f,
                    "triangle " + i + " lighting normal must match its winding");
        }
    }

    @Test
    void meshConversionPreservesTrianglesAndAppliesScale() {
        b3MeshData source = b3CreateBoxMesh(new b3Vec3(), new b3Vec3(1.0f, 2.0f, 3.0f), true);
        Mesh mesh = DebugSceneRenderer.meshMesh(new b3Mesh(source, new b3Vec3(-2.0f, 0.5f, 3.0f)));
        assertEquals(source.triangleCount, mesh.getTriangleCount());
        assertEquals(3 * source.triangleCount, mesh.getVertexCount());
        assertNotNull(mesh.getBuffer(VertexBuffer.Type.Normal));
        assertTrue(mesh.getBound().getVolume() > 0.0f);
    }

    @Test
    void heightFieldConversionSkipsHoles() {
        b3HeightFieldData solid = b3CreateGrid(5, 6, new b3Vec3(1.0f, 2.0f, 1.0f), false);
        b3HeightFieldData holes = b3CreateGrid(5, 6, new b3Vec3(1.0f, 2.0f, 1.0f), true);
        Mesh solidMesh = DebugSceneRenderer.heightFieldMesh(solid);
        Mesh holesMesh = DebugSceneRenderer.heightFieldMesh(holes);
        assertEquals(40, solidMesh.getTriangleCount());
        assertTrue(holesMesh.getTriangleCount() < solidMesh.getTriangleCount());
    }

    @Test
    void sampleOverlayKeepsBillboardTextAndGeometryOutsideHardwareInstancing() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        try (SampleScene scene = HelloWorld.createScene(renderer.hooks())) {
            renderer.render(scene.worldId(), (org.ngengine.box3d4j.samples.SampleOverlay.Sink sink) -> {
                sink.hull(b3WorldTransform_identity.copy(), b3MakeBoxHull(.5f, .5f, .5f).base,
                        b3_colorWhite);
                sink.text(new b3Pos(1.0f, 2.0f, 3.0f), "contact\nseparation", b3_colorWhite, 0.1f);
            });
            Node overlays = (Node) root.getChild("Sample overlays");
            com.jme3.font.BitmapText label = (com.jme3.font.BitmapText) overlays.getChild("sample-label");
            assertNotNull(label);
            assertEquals("contact\nseparation", label.getText());
            assertEquals(0.1f, label.getSize());
            Geometry hull = (Geometry) ((Node) overlays.getChild("sample-hull")).getChild(0);
            assertEquals(Boolean.FALSE, hull.getMaterial().getParam("UseInstancing").getValue(),
                    "standalone overlays have no instance-transform vertex attributes");
            Geometry bodyHull = (Geometry) root.getChild("hull");
            assertEquals(Boolean.TRUE, bodyHull.getMaterial().getParam("UseInstancing").getValue(),
                    "overlay materials must not mutate the cached body material");
        }
    }

    @Test
    void liveSampleHooksCreateMeshAndCompoundSpatials() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        Node shapes = (Node) root.getChild("Box3D shapes");

        try (SampleScene scene = RayCurtain.createScene(renderer.hooks())) {
            renderer.render(scene.worldId());
            assertEquals(4, renderer.renderedShapeCount());
            assertTrue(containsNamed(shapes, "mesh"));
        }

        renderer.clear();
        try (SampleScene scene = SimpleCompound.createScene(renderer.hooks())) {
            renderer.render(scene.worldId());
            assertEquals(2, renderer.renderedShapeCount());
            assertTrue(containsNamed(shapes, "compound-hull"));
        }

        renderer.clear();
        try (SampleScene scene = HeightField.createScene(renderer.hooks())) {
            renderer.render(scene.worldId());
            assertEquals(1, renderer.renderedShapeCount());
            assertTrue(containsNamed(shapes, "height-field"));
        }
    }

    @Test
    void liveShapesUseOpaquePhongMaterialsWithDepthAndBackFaceCulling() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        try (SampleScene scene = SimpleCompound.createScene(renderer.hooks())) {
            renderer.render(scene.worldId());
            Geometry geometry = firstGeometry(root.getChild("Box3D shapes"));
            assertNotNull(geometry);
            assertEquals(RenderQueue.Bucket.Opaque, geometry.getQueueBucket());
            assertNotNull(geometry.getMaterial().getParam("Diffuse"));
            assertEquals(1.0f, ((ColorRGBA) geometry.getMaterial().getParam("Diffuse")
                    .getValue()).a);
            assertEquals(RenderState.BlendMode.Off,
                    geometry.getMaterial().getAdditionalRenderState().getBlendMode());
            assertTrue(geometry.getMaterial().getAdditionalRenderState().isDepthTest());
            assertTrue(geometry.getMaterial().getAdditionalRenderState().isDepthWrite());
            assertEquals(RenderState.FaceCullMode.Back,
                    geometry.getMaterial().getAdditionalRenderState().getFaceCullMode());
        }
    }

    @Test
    void sampleOwnedMoverOverlaysRenderWithoutChangingTheWorld() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        try (SampleScene scene = MoverOverlap.createScene(renderer.hooks())) {
            scene.controls().stream().filter(control -> "sphere".equals(control.id))
                    .findFirst().orElseThrow().activate();
            scene.step();
            renderer.render(scene.worldId(), scene.overlay());
            Node overlays = (Node) root.getChild("Sample overlays");
            assertEquals(2, overlays.getQuantity());
            assertTrue(containsNamed(overlays, "sample-capsule"));
            assertEquals(3, b3World_GetCounters(scene.worldId()).bodyCount);
            assertEquals(3, b3World_GetCounters(scene.worldId()).shapeCount);
        }
    }

    @Test
    void sampleOwnedHullOverlaysUseOpaquePhongGeometry() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        try (SampleScene scene = BoxHullSample.createScene(renderer.hooks())) {
            renderer.render(scene.worldId(), scene.overlay());
            Node overlays = (Node) root.getChild("Sample overlays");
            assertEquals(2, overlays.getQuantity());
            assertTrue(containsNamed(overlays, "sample-hull"));
            Geometry geometry = firstGeometry(overlays);
            assertNotNull(geometry);
            assertEquals(RenderQueue.Bucket.Opaque, geometry.getQueueBucket());
            assertNotNull(geometry.getMaterial().getParam("Diffuse"));
            assertEquals(RenderState.FaceCullMode.Back,
                    geometry.getMaterial().getAdditionalRenderState().getFaceCullMode());
            assertEquals(0, b3World_GetCounters(scene.worldId()).bodyCount);
        }
    }

    @Test
    void manifoldOverlaysRenderOpaqueTrianglesHullsAndContactDebugging() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        try (SampleScene scene = TriangleAndHull.createScene(renderer.hooks())) {
            renderer.render(scene.worldId(), scene.overlay());
            Node overlays = (Node) root.getChild("Sample overlays");
            assertTrue(containsNamed(overlays, "sample-triangle"));
            assertTrue(containsNamed(overlays, "sample-hull"));
            assertEquals(2, overlays.getQuantity());
            Geometry geometry = firstGeometry(overlays);
            assertNotNull(geometry);
            assertEquals(RenderQueue.Bucket.Opaque, geometry.getQueueBucket());
            assertNotNull(geometry.getMaterial().getParam("Diffuse"));
            assertEquals(RenderState.BlendMode.Off,
                    geometry.getMaterial().getAdditionalRenderState().getBlendMode());
            assertEquals(RenderState.FaceCullMode.Back,
                    geometry.getMaterial().getAdditionalRenderState().getFaceCullMode());
            assertNotNull(geometry.getMesh().getBuffer(VertexBuffer.Type.Normal));
            assertEquals(0, b3World_GetCounters(scene.worldId()).bodyCount);
            assertEquals(0, b3World_GetCounters(scene.worldId()).shapeCount);
        }
    }

    @Test
    void meshViewerBvhSelectionUploadsAxesAndNodeBounds() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        try (SampleScene scene = MeshViewer.createScene(renderer.hooks())) {
            scene.controls().stream().filter(control -> "draw-level".equals(control.id))
                    .findFirst().orElseThrow().adjust(1);
            renderer.render(scene.worldId(), scene.overlay());
            Geometry lines = (Geometry) root.getChild("Box3D debug lines");
            assertNotNull(lines);
            assertTrue(lines.getMesh().getVertexCount() >= 30,
                    "three axes and twelve root-bound edges must be uploaded");
            assertTrue(containsNamed(root.getChild("Box3D shapes"), "mesh"));
        }
    }

    @Test
    void largeWorldRenderingRebasesGeometryAndPreservesPickingCoordinates() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        try (SampleScene scene = FarStack.createScene(renderer.hooks())) {
            scene.controls().stream().filter(control -> "10000km".equals(control.id))
                    .findFirst().orElseThrow().activate();
            renderer.render(scene.worldId());
            b3AABB bounds = b3World_GetBounds(scene.worldId());
            b3Pos center = new b3Pos(
                    0.5f * (bounds.lowerBound.x + bounds.upperBound.x),
                    0.5f * (bounds.lowerBound.y + bounds.upperBound.y),
                    0.5f * (bounds.lowerBound.z + bounds.upperBound.z));
            Vector3f viewCenter = renderer.worldToView(center);
            assertEquals(0.0f, viewCenter.x, 1.0e-6f);
            b3Pos restored = renderer.viewToWorld(viewCenter);
            assertEquals(center.x, restored.x, Math.ulp(center.x));
            assertEquals(center.y, restored.y, 1.0e-6f);
            assertEquals(center.z, restored.z, 1.0e-6f);

            Node shapes = (Node) root.getChild("Box3D shapes");
            assertEquals(7, renderer.renderedShapeCount());
            for (Spatial shape : shapes.getChildren()) {
                if (!shape.getName().startsWith("shape-")) {
                    continue;
                }
                assertTrue(Math.abs(shape.getLocalTranslation().x) < 20.0f,
                        "large-world geometry must remain in a precise local render frame");
            }
        }
    }

    @Test
    void failedIssueHullRendersOriginalPointsAndAxesWithoutPhysicsBodies() {
        Node root = new Node("root");
        DebugSceneRenderer renderer = new DebugSceneRenderer(new DesktopAssetManager(true), root);
        try (SampleScene scene = IssueHullCrash.createScene(renderer.hooks())) {
            renderer.render(scene.worldId(), scene.overlay());
            Geometry lines = (Geometry) root.getChild("Box3D debug lines");
            assertTrue(lines.getMesh().getVertexCount() >= 36,
                    "five failed hull points plus three axes must be visible");
            assertEquals(0, b3World_GetCounters(scene.worldId()).bodyCount);
            assertEquals(0, ((Node) root.getChild("Box3D shapes")).getQuantity());
        }
    }

    private static boolean containsNamed(Spatial spatial, String name) {
        if (name.equals(spatial.getName())) {
            return true;
        }
        if (!(spatial instanceof Node)) {
            return false;
        }
        for (Spatial child : ((Node) spatial).getChildren()) {
            if (containsNamed(child, name)) {
                return true;
            }
        }
        return false;
    }

    private static Geometry firstGeometry(Spatial spatial) {
        if (spatial instanceof Geometry) {
            return (Geometry) spatial;
        }
        if (!(spatial instanceof Node)) {
            return null;
        }
        for (Spatial child : ((Node) spatial).getChildren()) {
            Geometry geometry = firstGeometry(child);
            if (geometry != null) {
                return geometry;
            }
        }
        return null;
    }
}
