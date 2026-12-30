package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.B3_DEFAULT_MASK_BITS;
import static org.ngengine.box3d4j.B3.B3_HEIGHT_FIELD_HOLE;
import static org.ngengine.box3d4j.B3.b3AABB_Union;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3Body_GetType;
import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultDebugDraw;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldMaterial;
import static org.ngengine.box3d4j.B3.b3GetHeightFieldTriangle;
import static org.ngengine.box3d4j.B3.b3GetMeshTriangle;
import static org.ngengine.box3d4j.B3.b3IsValidAABB;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_GetAABB;
import static org.ngengine.box3d4j.B3.b3Shape_GetBody;
import static org.ngengine.box3d4j.B3.b3Shape_IsValid;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3World_Draw;
import static org.ngengine.box3d4j.B3.b3World_GetBounds;
import static org.ngengine.box3d4j.B3.b3_capsuleShape;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorDarkGray;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorLightSlateGray;
import static org.ngengine.box3d4j.B3.b3_colorLightSteelBlue;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorSteelBlue;
import static org.ngengine.box3d4j.B3.b3_colorTan;
import static org.ngengine.box3d4j.B3.b3_colorTurquoise;
import static org.ngengine.box3d4j.B3.b3_colorWheat;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_compoundShape;
import static org.ngengine.box3d4j.B3.b3_debugMaterialDead;
import static org.ngengine.box3d4j.B3.b3_debugMaterialDefault;
import static org.ngengine.box3d4j.B3.b3_debugMaterialGlossy;
import static org.ngengine.box3d4j.B3.b3_debugMaterialMatte;
import static org.ngengine.box3d4j.B3.b3_debugMaterialMetallic;
import static org.ngengine.box3d4j.B3.b3_debugMaterialSoft;
import static org.ngengine.box3d4j.B3.b3_heightShape;
import static org.ngengine.box3d4j.B3.b3_hullShape;
import static org.ngengine.box3d4j.B3.b3_meshShape;
import static org.ngengine.box3d4j.B3.b3_sphereShape;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import com.jme3.asset.AssetManager;
import com.jme3.font.BitmapText;
import com.jme3.material.Material;
import com.jme3.material.RenderState;
import com.jme3.math.ColorRGBA;
import com.jme3.math.Matrix4f;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector3f;
import com.jme3.scene.Geometry;
import com.jme3.scene.Mesh;
import com.jme3.scene.Node;
import com.jme3.scene.Spatial;
import com.jme3.scene.VertexBuffer;
import com.jme3.scene.control.BillboardControl;
import com.jme3.scene.instancing.InstancedGeometry;
import com.jme3.scene.instancing.InstancedNode;
import com.jme3.scene.shape.Cylinder;
import com.jme3.scene.shape.Sphere;
import com.jme3.util.BufferUtils;
import java.nio.FloatBuffer;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.IdentityHashMap;
import java.util.List;
import java.util.Map;
import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.function.Supplier;
import jme3tools.optimize.GeometryBatchFactory;
import org.ngengine.box3d4j.B3TaskScheduler;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3CompoundCapsule;
import org.ngengine.box3d4j.b3CompoundData;
import org.ngengine.box3d4j.b3CompoundHull;
import org.ngengine.box3d4j.b3CompoundMesh;
import org.ngengine.box3d4j.b3CompoundSphere;
import org.ngengine.box3d4j.b3DebugDraw;
import org.ngengine.box3d4j.b3DebugShape;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Mesh;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Triangle;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.WorldDebugHooks;

/**
 * Bridges Box3D's renderer-owned debug shapes to jMonkeyEngine spatials.
 */
final class DebugSceneRenderer {
    private static final int INSTANCING_THRESHOLD = 128;

    private final AssetManager assets;
    private final Node sceneRoot;
    private final boolean hardwareInstancing;
    private final Node shapeRoot;
    private final Node softwareBatchRoot = new Node("Box3D software batches");
    private final Node overlayRoot = new Node("Sample overlays");
    private final Mesh lineMesh = new Mesh();
    private final Geometry lineGeometry = new Geometry("Box3D debug lines", lineMesh);
    private final FloatList linePositions = new FloatList();
    private final FloatList lineColors = new FloatList();
    private final b3DebugDraw draw = b3DefaultDebugDraw();
    private final List<ShapeHandle> shapeHandles = new ArrayList<>();
    private final Queue<ShapeHandle> pendingDestroyedShapes = new ConcurrentLinkedQueue<>();
    private final IdentityHashMap<Object, Mesh> meshCache = new IdentityHashMap<>();
    private final Map<Integer, Material> materialCache = new HashMap<>();
    private final Map<Integer, Material> overlayMaterialCache = new HashMap<>();
    private final List<SoftwareBatch> softwareBatches = new ArrayList<>();
    private b3Pos renderOrigin = new b3Pos();
    private boolean lighting = true;
    private boolean wireframe;
    private boolean instancingActive;
    private boolean instancingDirty;
    private boolean softwareBatchDirty;

    DebugSceneRenderer(AssetManager assets, Node rootNode) {
        this(assets, rootNode, true);
    }

    DebugSceneRenderer(AssetManager assets, Node rootNode, boolean hardwareInstancing) {
        this.assets = assets;
        this.sceneRoot = rootNode;
        this.hardwareInstancing = hardwareInstancing;
        this.shapeRoot = hardwareInstancing
                ? new InstancedNode("Box3D shapes")
                : new Node("Box3D shapes");
        lineMesh.setMode(Mesh.Mode.Lines);
        Material lineMaterial = new Material(assets, "Common/MatDefs/Misc/Unshaded.j3md");
        lineMaterial.setBoolean("VertexColor", true);
        lineMaterial.getAdditionalRenderState().setLineWidth(1.5f);
        lineGeometry.setMaterial(lineMaterial);
        rootNode.attachChild(shapeRoot);
        rootNode.attachChild(softwareBatchRoot);
        rootNode.attachChild(overlayRoot);
        rootNode.attachChild(lineGeometry);

        draw.drawShapes = true;
        draw.drawJoints = true;
        // Contact visualization is intentionally opt-in: dense benchmarks can have tens of
        // thousands of contacts and turning them into debug lines every frame dwarfs rendering.
        draw.drawContacts = false;
        draw.drawBounds = false;
        draw.drawMass = false;
        draw.DrawShapeFcn = this::drawShape;
        draw.DrawSegmentFcn = (b3Pos p1, b3Pos p2, int color, Object context) -> line(p1, p2, color);
        draw.DrawTransformFcn = (b3WorldTransform transform, Object context) -> transform(transform);
        draw.DrawPointFcn = (b3Pos point, float size, int color, Object context) -> point(point, size, color);
        draw.DrawSphereFcn = (b3Pos center, float radius, int color, float alpha,
                Object context) -> wireSphere(center, radius, color);
        draw.DrawCapsuleFcn = (b3Pos p1, b3Pos p2, float radius, int color, float alpha,
                Object context) -> line(p1, p2, color);
        draw.DrawBoundsFcn = (b3AABB bounds, int color, Object context) -> bounds(bounds, color);
        draw.DrawBoxFcn = (b3Vec3 extents, b3WorldTransform transform, int color,
                Object context) -> box(extents, transform, color);
        draw.DrawStringFcn = (b3Pos point, String text, int color, Object context) -> text(point, text, color,
                0.32f);
    }

    WorldDebugHooks hooks() {
        return new WorldDebugHooks(this::createShape, this::destroyShape, this);
    }

    WorldDebugHooks hooks(B3TaskScheduler taskScheduler) {
        return new WorldDebugHooks(this::createShape, this::destroyShape, this, taskScheduler);
    }

    boolean drawsBounds() {
        return draw.drawBounds;
    }

    void setDrawBounds(boolean value) {
        draw.drawBounds = value;
    }

    b3DebugDraw options() {
        return draw;
    }

    boolean usesLighting() {
        return lighting;
    }

    void setLighting(boolean value) {
        if (lighting == value) {
            return;
        }
        lighting = value;
        refreshMaterials();
    }

    boolean isWireframe() {
        return wireframe;
    }

    void setWireframe(boolean value) {
        if (wireframe == value) {
            return;
        }
        wireframe = value;
        refreshMaterials();
    }

    void render(b3WorldId worldId) {
        render(worldId, SampleOverlay.EMPTY);
    }

    void render(b3WorldId worldId, SampleOverlay overlay) {
        capture(worldId, overlay);
        present(1.0f);
    }

    /**
     * Capture one completed physics state. Must only run while the physics lane is idle.
     */
    void capture(b3WorldId worldId, SampleOverlay overlay) {
        drainDestroyedShapes();
        b3AABB worldBounds = b3World_GetBounds(worldId);
        renderOrigin = chooseRenderOrigin(worldBounds);
        // The upstream default is a deliberately small +/-100 m debug window. This viewer fits
        // the whole selected sample, so its draw query must follow that sample in global space.
        draw.drawingBounds = b3IsValidAABB(worldBounds)
                ? worldBounds.copy()
                : b3DefaultDebugDraw().drawingBounds;
        linePositions.clear();
        lineColors.clear();
        overlayRoot.detachAllChildren();
        b3World_Draw(worldId, draw, B3_DEFAULT_MASK_BITS);
        updateInstancing();
        overlay.draw(new SampleOverlay.Sink() {
            @Override
            public void capsule(b3WorldTransform transform, b3Capsule capsule, int color) {
                Node node = new Node("sample-capsule");
                addCapsule(node, capsule);
                node.setLocalTranslation(worldToView(transform.p));
                node.setLocalRotation(new Quaternion(transform.q.v.x, transform.q.v.y,
                        transform.q.v.z, transform.q.s));
                setColor(node, color(color, 1.0f));
                overlayRoot.attachChild(node);
            }

            @Override
            public void sphere(b3WorldTransform transform, b3Sphere sphere, int color) {
                Node node = new Node("sample-sphere");
                Geometry geometry = geometry("sample-sphere",
                        new Sphere(12, 20, sphere.radius));
                geometry.setLocalTranslation(vector(sphere.center));
                node.attachChild(geometry);
                node.setLocalTranslation(worldToView(transform.p));
                node.setLocalRotation(new Quaternion(transform.q.v.x, transform.q.v.y,
                        transform.q.v.z, transform.q.s));
                setColor(node, color(color, 1.0f));
                overlayRoot.attachChild(node);
            }

            @Override
            public void hull(b3WorldTransform transform, b3HullData hull, int color) {
                Node node = new Node("sample-hull");
                node.attachChild(geometry("sample-hull", hullMesh(hull)));
                node.setLocalTranslation(worldToView(transform.p));
                node.setLocalRotation(new Quaternion(transform.q.v.x, transform.q.v.y,
                        transform.q.v.z, transform.q.s));
                setColor(node, color(color, 1.0f));
                overlayRoot.attachChild(node);
            }

            @Override
            public void triangle(b3WorldTransform transform, b3Triangle triangle, int color) {
                Node node = new Node("sample-triangle");
                node.attachChild(geometry("sample-triangle",
                        triangleMesh(java.util.List.of(triangle))));
                node.setLocalTranslation(worldToView(transform.p));
                node.setLocalRotation(new Quaternion(transform.q.v.x, transform.q.v.y,
                        transform.q.v.z, transform.q.s));
                setColor(node, color(color, 1.0f));
                overlayRoot.attachChild(node);
            }

            @Override
            public void line(b3Pos from, b3Pos to, int color) {
                DebugSceneRenderer.this.line(from, to, color);
            }

            @Override
            public void point(b3Pos position, float size, int color) {
                DebugSceneRenderer.this.point(position, size, color);
            }

            @Override
            public void text(b3Pos position, String text, int color) {
                DebugSceneRenderer.this.text(position, text, color, 0.32f);
            }

            @Override
            public void text(b3Pos position, String text, int color, float worldSize) {
                DebugSceneRenderer.this.text(position, text, color, worldSize);
            }
        });
        uploadLines();
    }

    /**
     * Present the last two completed physics states without touching the Box3D world.
     */
    void present(float alpha) {
        drainDestroyedShapes();
        float fraction = Math.max(0.0f, Math.min(1.0f, alpha));
        for (ShapeHandle handle : shapeHandles) {
            handle.present(fraction, renderOrigin);
        }
        updateInstancing();
    }

    void clear() {
        // World destruction may have queued every handle from a physics/boundary thread. Remove
        // those geometries through InstancedNode's normal per-child path before its bulk clear.
        drainDestroyedShapes();
        shapeRoot.detachAllChildren();
        softwareBatchRoot.detachAllChildren();
        shapeHandles.clear();
        pendingDestroyedShapes.clear();
        meshCache.clear();
        materialCache.clear();
        overlayMaterialCache.clear();
        instancingActive = false;
        instancingDirty = false;
        softwareBatchDirty = false;
        softwareBatches.clear();
        overlayRoot.detachAllChildren();
        linePositions.clear();
        lineColors.clear();
        renderOrigin = new b3Pos();
        uploadLines();
    }

    Vector3f worldToView(b3Pos position) {
        return new Vector3f((float) (position.x - renderOrigin.x), (float) (position.y - renderOrigin.y),
                (float) (position.z - renderOrigin.z));
    }

    b3Pos viewToWorld(Vector3f position) {
        return new b3Pos(position.x + renderOrigin.x, position.y + renderOrigin.y,
                position.z + renderOrigin.z);
    }

    static b3Pos chooseRenderOrigin(b3AABB bounds) {
        if (bounds == null || !b3IsValidAABB(bounds)) {
            return new b3Pos();
        }
        float x = 0.5f * (bounds.lowerBound.x + bounds.upperBound.x);
        float y = 0.5f * (bounds.lowerBound.y + bounds.upperBound.y);
        float z = 0.5f * (bounds.lowerBound.z + bounds.upperBound.z);
        // Keep ordinary samples in their natural world frame. Large-world samples are rebased
        // per axis so jMonkeyEngine retains sub-meter precision while Box3D remains global.
        return new b3Pos(Math.abs(x) >= 8192.0f ? x : 0.0f,
                Math.abs(y) >= 8192.0f ? y : 0.0f,
                Math.abs(z) >= 8192.0f ? z : 0.0f);
    }

    private Object createShape(b3DebugShape shape, Object context) {
        Node node = new Node("shape-" + shape.shapeId.index1);
        if (shape.type == b3_hullShape && shape.hull != null) {
            node.attachChild(geometry("hull", cachedMesh(shape.hull, () -> hullMesh(shape.hull))));
        } else if (shape.type == b3_sphereShape && shape.sphere != null) {
            Geometry sphere = geometry("sphere", new Sphere(12, 20, shape.sphere.radius));
            sphere.setLocalTranslation(vector(shape.sphere.center));
            node.attachChild(sphere);
        } else if (shape.type == b3_capsuleShape && shape.capsule != null) {
            addCapsule(node, shape.capsule);
        } else if (shape.type == b3_meshShape && shape.mesh != null) {
            node.attachChild(geometry("mesh", cachedMesh(shape.mesh, () -> meshMesh(shape.mesh))));
        } else if (shape.type == b3_heightShape && shape.heightField != null) {
            node.attachChild(geometry("height-field", cachedMesh(shape.heightField,
                    () -> heightFieldMesh(shape.heightField))));
        } else if (shape.type == b3_compoundShape && shape.compound != null) {
            addCompound(node, shape.compound);
        }
        shapeRoot.attachChild(node);
        ShapeHandle handle = new ShapeHandle(node, shape.shapeId);
        shapeHandles.add(handle);
        instancingDirty = true;
        softwareBatchDirty = true;
        return handle;
    }

    private void destroyShape(Object userShape, Object context) {
        if (userShape instanceof ShapeHandle) {
            // Shape destruction can happen inside a sample's physics step. Never mutate the
            // jME scene graph from that thread; the update thread drains this lock-free queue.
            pendingDestroyedShapes.add((ShapeHandle) userShape);
        }
    }

    private void drainDestroyedShapes() {
        ShapeHandle handle;
        boolean changed = false;
        while ((handle = pendingDestroyedShapes.poll()) != null) {
            if (!shapeHandles.remove(handle)) {
                continue;
            }
            handle.node.removeFromParent();
            changed = true;
        }
        if (changed) {
            instancingDirty = true;
            softwareBatchDirty = true;
        }
    }

    private boolean drawShape(Object userShape, b3WorldTransform transform, int color, Object context) {
        if (!(userShape instanceof ShapeHandle)) {
            return false;
        }
        ShapeHandle handle = (ShapeHandle) userShape;
        handle.capture(transform);
        setAppearance(handle, color);
        return true;
    }

    private Geometry geometry(String name, Mesh mesh) {
        Geometry geometry = new Geometry(name, mesh);
        geometry.setQueueBucket(com.jme3.renderer.queue.RenderQueue.Bucket.Opaque);
        geometry.setMaterial(material(ColorRGBA.White));
        return geometry;
    }

    private Material material(ColorRGBA color) {
        return material(color, b3_debugMaterialDefault);
    }

    private Material material(ColorRGBA color, int debugMaterial) {
        int key = colorKey(color) | (debugMaterial & 0xFF) << 24;
        Material cached = materialCache.get(key);
        if (cached != null) {
            return cached;
        }
        Material material;
        if (lighting) {
            material = new Material(assets, "Common/MatDefs/Light/Lighting.j3md");
            ColorRGBA diffuse = opaque(color);
            material.setBoolean("UseMaterialColors", true);
            material.setColor("Diffuse", diffuse);
            material.setColor("Ambient", new ColorRGBA(diffuse.r * 0.38f,
                    diffuse.g * 0.38f, diffuse.b * 0.38f, 1.0f));
            material.setColor("Specular", phongSpecular(debugMaterial));
            material.setFloat("Shininess", phongShininess(debugMaterial));
        } else {
            material = new Material(assets, "Common/MatDefs/Misc/Unshaded.j3md");
            material.setColor("Color", opaque(color));
        }
        if (hardwareInstancing) {
            material.setBoolean("UseInstancing", true);
        }
        material.getAdditionalRenderState().setBlendMode(RenderState.BlendMode.Off);
        material.getAdditionalRenderState().setFaceCullMode(RenderState.FaceCullMode.Back);
        material.getAdditionalRenderState().setDepthTest(true);
        material.getAdditionalRenderState().setDepthWrite(true);
        material.getAdditionalRenderState().setWireframe(wireframe);
        materialCache.put(key, material);
        return material;
    }

    private Mesh cachedMesh(Object key, Supplier<Mesh> factory) {
        Mesh mesh = meshCache.get(key);
        if (mesh == null) {
            mesh = factory.get();
            meshCache.put(key, mesh);
        }
        return mesh;
    }

    private void updateInstancing() {
        if (hardwareInstancing) {
            if (!shapeHandles.isEmpty() && (!instancingActive || instancingDirty)) {
                ((InstancedNode) shapeRoot).instance();
                instancingActive = true;
                instancingDirty = false;
            }
        } else {
            if (shapeHandles.size() < INSTANCING_THRESHOLD) {
                return;
            }
            updateSoftwareBatches();
            instancingActive = true;
        }
    }

    private void updateSoftwareBatches() {
        sceneRoot.updateLogicalState(0.0f);
        sceneRoot.updateGeometricState();
        if (softwareBatchDirty || softwareBatches.isEmpty()) {
            rebuildSoftwareBatches();
        }
        for (SoftwareBatch batch : softwareBatches) {
            batch.update();
        }
    }

    private void rebuildSoftwareBatches() {
        for (ShapeHandle handle : shapeHandles) {
            for (Geometry geometry : handle.geometries) {
                geometry.setCullHint(Spatial.CullHint.Inherit);
            }
        }
        softwareBatchRoot.detachAllChildren();
        softwareBatches.clear();

        IdentityHashMap<Material, List<Geometry>> groups = new IdentityHashMap<>();
        for (ShapeHandle handle : shapeHandles) {
            for (Geometry geometry : handle.geometries) {
                groups.computeIfAbsent(geometry.getMaterial(),
                        (com.jme3.material.Material ignored) -> new ArrayList<>())
                        .add(geometry);
            }
        }
        for (Map.Entry<Material, List<Geometry>> entry : groups.entrySet()) {
            SoftwareBatch batch = new SoftwareBatch(entry.getValue(), entry.getKey());
            softwareBatches.add(batch);
            softwareBatchRoot.attachChild(batch.geometry);
        }
        for (ShapeHandle handle : shapeHandles) {
            for (Geometry geometry : handle.geometries) {
                geometry.setCullHint(Spatial.CullHint.Always);
            }
        }
        softwareBatchDirty = false;
    }

    int instancedBatchCount() {
        int count = 0;
        for (Spatial child : shapeRoot.getChildren()) {
            if (child instanceof InstancedGeometry) {
                count++;
            }
        }
        return count;
    }

    int softwareBatchCount() {
        return softwareBatches.size();
    }

    int renderedShapeCount() {
        return shapeHandles.size();
    }

    int cachedMeshCount() {
        return meshCache.size();
    }

    b3AABB recommendedViewBounds(b3WorldId worldId, b3AABB fallback) {
        b3AABB movingBounds = null;
        for (ShapeHandle handle : shapeHandles) {
            if (!b3Shape_IsValid(handle.shapeId)) {
                continue;
            }
            b3BodyId bodyId = b3Shape_GetBody(handle.shapeId);
            if (!b3Body_IsValid(bodyId) || b3Body_GetType(bodyId) == b3_staticBody) {
                continue;
            }
            b3AABB bounds = b3Shape_GetAABB(handle.shapeId);
            if (!b3IsValidAABB(bounds)) {
                continue;
            }
            movingBounds = movingBounds == null ? bounds.copy() : b3AABB_Union(movingBounds, bounds);
        }
        // Include the landing height of falling bodies without fitting the entire static floor.
        if (movingBounds != null && movingBounds.lowerBound.y > 0.0f
                && movingBounds.lowerBound.y < 10.0f && fallback != null && fallback.lowerBound.y <= 0.0f) {
            movingBounds.lowerBound.y = 0.0f;
        }
        return movingBounds == null ? fallback : movingBounds;
    }

    static Mesh hullMesh(b3HullData hull) {
        List<Float> vertices = new ArrayList<>();
        List<Float> normals = new ArrayList<>();
        List<Integer> indices = new ArrayList<>();
        for (int faceIndex = 0; faceIndex < hull.faceCount; ++faceIndex) {
            int firstEdge = hull.faces[faceIndex].edge;
            int edge = firstEdge;
            List<Integer> faceVertices = new ArrayList<>();
            do {
                b3Vec3 point = hull.points[hull.edges[edge].origin];
                faceVertices.add(vertices.size() / 3);
                vertices.add(point.x);
                vertices.add(point.y);
                vertices.add(point.z);
                b3Vec3 normal = hull.planes[faceIndex].normal;
                normals.add(normal.x);
                normals.add(normal.y);
                normals.add(normal.z);
                edge = hull.edges[edge].next;
            } while (edge != firstEdge && faceVertices.size() <= hull.edgeCount);
            boolean reverse = false;
            if (faceVertices.size() >= 3) {
                b3Vec3 a = hull.points[hull.edges[firstEdge].origin];
                int secondEdge = hull.edges[firstEdge].next;
                int thirdEdge = hull.edges[secondEdge].next;
                b3Vec3 b = hull.points[hull.edges[secondEdge].origin];
                b3Vec3 c = hull.points[hull.edges[thirdEdge].origin];
                b3Vec3 cross = b3Cross(b3Sub(b, a), b3Sub(c, a));
                reverse = b3Dot(cross, hull.planes[faceIndex].normal) < 0.0f;
            }
            for (int i = 1; i + 1 < faceVertices.size(); ++i) {
                indices.add(faceVertices.get(0));
                indices.add(faceVertices.get(reverse ? i + 1 : i));
                indices.add(faceVertices.get(reverse ? i : i + 1));
            }
        }
        float[] positions = new float[vertices.size()];
        for (int i = 0; i < positions.length; ++i) {
            positions[i] = vertices.get(i);
        }
        float[] normalValues = new float[normals.size()];
        for (int i = 0; i < normalValues.length; ++i) {
            normalValues[i] = normals.get(i);
        }
        int[] triangles = new int[indices.size()];
        for (int i = 0; i < triangles.length; ++i) {
            triangles[i] = indices.get(i);
        }
        Mesh mesh = new Mesh();
        mesh.setMode(Mesh.Mode.Triangles);
        mesh.setBuffer(VertexBuffer.Type.Position, 3, BufferUtils.createFloatBuffer(positions));
        mesh.setBuffer(VertexBuffer.Type.Normal, 3, BufferUtils.createFloatBuffer(normalValues));
        mesh.setBuffer(VertexBuffer.Type.Index, 3, BufferUtils.createIntBuffer(triangles));
        mesh.updateBound();
        return mesh;
    }

    static Mesh meshMesh(b3Mesh source) {
        List<b3Triangle> triangles = new ArrayList<>(source.data.triangleCount);
        for (int i = 0; i < source.data.triangleCount; ++i) {
            triangles.add(b3GetMeshTriangle(source, i));
        }
        return triangleMesh(triangles);
    }

    static Mesh heightFieldMesh(b3HeightFieldData heightField) {
        int triangleCount = 2 * (heightField.columnCount - 1) * (heightField.rowCount - 1);
        List<b3Triangle> triangles = new ArrayList<>(triangleCount);
        for (int i = 0; i < triangleCount; ++i) {
            if (b3GetHeightFieldMaterial(heightField, i) == B3_HEIGHT_FIELD_HOLE) {
                continue;
            }
            triangles.add(b3GetHeightFieldTriangle(heightField, i));
        }
        return triangleMesh(triangles);
    }

    private static Mesh triangleMesh(List<b3Triangle> triangles) {
        float[] positions = new float[triangles.size() * 9];
        float[] normals = new float[triangles.size() * 9];
        int[] indices = new int[triangles.size() * 3];
        int position = 0;
        int index = 0;
        for (b3Triangle triangle : triangles) {
            b3Vec3 normal = b3Normalize(b3Cross(b3Sub(triangle.vertices[1], triangle.vertices[0]),
                    b3Sub(triangle.vertices[2], triangle.vertices[0])));
            for (b3Vec3 vertex : triangle.vertices) {
                positions[position++] = vertex.x;
                positions[position++] = vertex.y;
                positions[position++] = vertex.z;
                int normalIndex = position - 3;
                normals[normalIndex] = normal.x;
                normals[normalIndex + 1] = normal.y;
                normals[normalIndex + 2] = normal.z;
                indices[index] = index++;
            }
        }
        Mesh mesh = new Mesh();
        mesh.setMode(Mesh.Mode.Triangles);
        mesh.setBuffer(VertexBuffer.Type.Position, 3, BufferUtils.createFloatBuffer(positions));
        mesh.setBuffer(VertexBuffer.Type.Normal, 3, BufferUtils.createFloatBuffer(normals));
        mesh.setBuffer(VertexBuffer.Type.Index, 3, BufferUtils.createIntBuffer(indices));
        mesh.updateBound();
        return mesh;
    }

    private void addCompound(Node node, b3CompoundData compound) {
        for (b3CompoundSphere child : compound.spheres) {
            Geometry sphere = geometry("compound-sphere", new Sphere(12, 20, child.sphere.radius));
            sphere.setLocalTranslation(vector(child.sphere.center));
            node.attachChild(sphere);
        }
        for (b3CompoundCapsule child : compound.capsules) {
            addCapsule(node, child.capsule);
        }
        for (b3CompoundHull child : compound.hulls) {
            Node childNode = transformedNode("compound-hull", child.transform);
            childNode.attachChild(geometry("compound-hull",
                    cachedMesh(child.hull, () -> hullMesh(child.hull))));
            node.attachChild(childNode);
        }
        for (b3CompoundMesh child : compound.meshes) {
            Node childNode = transformedNode("compound-mesh", child.transform);
            childNode.attachChild(geometry("compound-mesh",
                    cachedMesh(child, () -> meshMesh(new b3Mesh(child.meshData, child.scale)))));
            node.attachChild(childNode);
        }
    }

    private static Node transformedNode(String name, b3Transform transform) {
        Node node = new Node(name);
        node.setLocalTranslation(transform.p.x, transform.p.y, transform.p.z);
        node.setLocalRotation(new Quaternion(transform.q.v.x, transform.q.v.y,
                transform.q.v.z, transform.q.s));
        return node;
    }

    private void addCapsule(Node node, b3Capsule capsule) {
        Vector3f p1 = vector(capsule.center1);
        Vector3f p2 = vector(capsule.center2);
        Geometry end1 = geometry("capsule-end", new Sphere(12, 20, capsule.radius));
        Geometry end2 = geometry("capsule-end", new Sphere(12, 20, capsule.radius));
        end1.setLocalTranslation(p1);
        end2.setLocalTranslation(p2);
        node.attachChild(end1);
        node.attachChild(end2);
        Vector3f axis = p2.subtract(p1);
        float length = axis.length();
        if (length > 1.0e-6f) {
            Geometry middle = geometry("capsule-middle", new Cylinder(12, 20, capsule.radius, length, true));
            middle.setLocalTranslation(p1.add(p2).multLocal(0.5f));
            Vector3f direction = axis.normalize();
            Vector3f up = Math.abs(direction.dot(Vector3f.UNIT_Y)) > 0.99f
                    ? Vector3f.UNIT_X
                    : Vector3f.UNIT_Y;
            middle.setLocalRotation(new Quaternion().lookAt(direction, up));
            node.attachChild(middle);
        }
    }

    private void setColor(Spatial spatial, ColorRGBA color) {
        if (spatial instanceof Geometry) {
            Material overlayMaterial = material(color);
            if (hardwareInstancing) {
                int key = colorKey(color);
                overlayMaterial = overlayMaterialCache.get(key);
                if (overlayMaterial == null) {
                    overlayMaterial = material(color).clone();
                    overlayMaterial.setBoolean("UseInstancing", false);
                    overlayMaterialCache.put(key, overlayMaterial);
                }
            }
            ((Geometry) spatial).setMaterial(overlayMaterial);
        } else if (spatial instanceof Node) {
            for (Spatial child : ((Node) spatial).getChildren()) {
                setColor(child, color);
            }
        }
    }

    private void setAppearance(ShapeHandle handle, int appearance) {
        int materialClass = appearance >>> 24;
        ColorRGBA color = viewerColor(appearance);
        int key = colorKey(color) | materialClass << 24;
        if (handle.appearanceKey == key) {
            return;
        }
        handle.appearanceKey = key;
        handle.appearance = appearance;
        Material material = material(color, materialClass);
        for (Geometry geometry : handle.geometries) {
            geometry.setMaterial(material);
        }
        if (!hardwareInstancing && instancingActive) {
            softwareBatchDirty = true;
        }
    }

    private void refreshMaterials() {
        materialCache.clear();
        overlayMaterialCache.clear();
        softwareBatchDirty = true;
        instancingDirty = true;
        for (ShapeHandle handle : shapeHandles) {
            handle.appearanceKey = Integer.MIN_VALUE;
            setAppearance(handle, handle.appearance);
        }
    }

    static ColorRGBA viewerColor(int appearance) {
        int rgb = appearance & 0x00FFFFFF;
        if (rgb == b3_colorDarkGray) {
            rgb = 0x46515E;
        } // static
        else if (rgb == b3_colorTan) {
            rgb = 0xE6A04B;
        } // awake dynamic
        else if (rgb == b3_colorLightSlateGray) {
            rgb = 0x66829B;
        } // sleeping dynamic
        else if (rgb == b3_colorSteelBlue) {
            rgb = 0x368CD1;
        } // awake kinematic
        else if (rgb == b3_colorLightSteelBlue) {
            rgb = 0x83ACC8;
        } // sleeping kinematic
        else if (rgb == b3_colorWheat) {
            rgb = 0xD4B34F;
        } // sensor
        else if (rgb == b3_colorTurquoise) {
            rgb = 0x27C3B8;
        } // bullet
        return color(rgb, 1.0f);
    }

    static ColorRGBA phongSpecular(int debugMaterial) {
        switch (debugMaterial) {
            case b3_debugMaterialMatte:
                return new ColorRGBA(0.12f, 0.12f, 0.12f, 1.0f);
            case b3_debugMaterialSoft:
                return new ColorRGBA(0.22f, 0.22f, 0.22f, 1.0f);
            case b3_debugMaterialDead:
                return new ColorRGBA(0.05f, 0.05f, 0.05f, 1.0f);
            case b3_debugMaterialGlossy:
                return new ColorRGBA(0.65f, 0.65f, 0.65f, 1.0f);
            case b3_debugMaterialMetallic:
                return new ColorRGBA(0.88f, 0.90f, 0.94f, 1.0f);
            default:
                return new ColorRGBA(0.32f, 0.32f, 0.32f, 1.0f);
        }
    }

    static float phongShininess(int debugMaterial) {
        switch (debugMaterial) {
            case b3_debugMaterialMatte:
                return 8.0f;
            case b3_debugMaterialSoft:
                return 18.0f;
            case b3_debugMaterialDead:
                return 2.0f;
            case b3_debugMaterialGlossy:
                return 72.0f;
            case b3_debugMaterialMetallic:
                return 96.0f;
            default:
                return 32.0f;
        }
    }

    private static int colorKey(ColorRGBA color) {
        return Math.round(255.0f * color.r) << 16
                | Math.round(255.0f * color.g) << 8
                | Math.round(255.0f * color.b);
    }

    private static final class SoftwareBatch {
        final List<Geometry> sources;
        final Mesh mesh = new Mesh();
        final Geometry geometry;

        SoftwareBatch(List<Geometry> sources, Material material) {
            this.sources = new ArrayList<>(sources);
            GeometryBatchFactory.mergeGeometries(this.sources, mesh);
            mesh.setDynamic();
            geometry = new Geometry("software-batch", mesh);
            geometry.setMaterial(material);
            geometry.setQueueBucket(com.jme3.renderer.queue.RenderQueue.Bucket.Opaque);
        }

        void update() {
            FloatBuffer positions = mesh.getFloatBuffer(VertexBuffer.Type.Position);
            FloatBuffer normals = mesh.getFloatBuffer(VertexBuffer.Type.Normal);
            Vector3f value = new Vector3f();
            int vertexOffset = 0;
            for (Geometry source : sources) {
                FloatBuffer sourcePositions = source.getMesh().getFloatBuffer(VertexBuffer.Type.Position);
                FloatBuffer sourceNormals = source.getMesh().getFloatBuffer(VertexBuffer.Type.Normal);
                Matrix4f transform = source.getWorldMatrix();
                int vertexCount = source.getVertexCount();
                for (int i = 0; i < vertexCount; ++i) {
                    int sourceIndex = 3 * i;
                    int targetIndex = 3 * (vertexOffset + i);
                    value.set(sourcePositions.get(sourceIndex), sourcePositions.get(sourceIndex + 1),
                            sourcePositions.get(sourceIndex + 2));
                    transform.mult(value, value);
                    positions.put(targetIndex, value.x);
                    positions.put(targetIndex + 1, value.y);
                    positions.put(targetIndex + 2, value.z);
                    if (normals != null && sourceNormals != null) {
                        value.set(sourceNormals.get(sourceIndex), sourceNormals.get(sourceIndex + 1),
                                sourceNormals.get(sourceIndex + 2));
                        transform.multNormal(value, value).normalizeLocal();
                        normals.put(targetIndex, value.x);
                        normals.put(targetIndex + 1, value.y);
                        normals.put(targetIndex + 2, value.z);
                    }
                }
                vertexOffset += vertexCount;
            }
            mesh.getBuffer(VertexBuffer.Type.Position).updateData(positions);
            if (normals != null) {
                mesh.getBuffer(VertexBuffer.Type.Normal).updateData(normals);
            }
            mesh.updateBound();
        }
    }

    private static ColorRGBA opaque(ColorRGBA color) {
        return new ColorRGBA(color.r, color.g, color.b, 1.0f);
    }

    private void transform(b3WorldTransform transform) {
        float length = 0.5f;
        b3Pos origin = transform.p;
        line(origin, b3TransformWorldPoint(transform, new b3Vec3(length, 0, 0)), b3_colorRed);
        line(origin, b3TransformWorldPoint(transform, new b3Vec3(0, length, 0)), b3_colorGreen);
        line(origin, b3TransformWorldPoint(transform, new b3Vec3(0, 0, length)), b3_colorBlue);
    }

    private void point(b3Pos point, float size, int color) {
        float h = 0.005f * size;
        line(new b3Pos(point.x - h, point.y, point.z), new b3Pos(point.x + h, point.y, point.z), color);
        line(new b3Pos(point.x, point.y - h, point.z), new b3Pos(point.x, point.y + h, point.z), color);
        line(new b3Pos(point.x, point.y, point.z - h), new b3Pos(point.x, point.y, point.z + h), color);
    }

    private void wireSphere(b3Pos center, float radius, int color) {
        final int count = 24;
        for (int plane = 0; plane < 3; ++plane) {
            for (int i = 0; i < count; ++i) {
                double a = 2.0 * Math.PI * i / count;
                double b = 2.0 * Math.PI * (i + 1) / count;
                b3Pos p1 = circlePoint(center, radius, plane, a);
                b3Pos p2 = circlePoint(center, radius, plane, b);
                line(p1, p2, color);
            }
        }
    }

    private static b3Pos circlePoint(b3Pos c, float r, int plane, double angle) {
        float a = r * (float) Math.cos(angle);
        float b = r * (float) Math.sin(angle);
        if (plane == 0) {
            return new b3Pos(c.x, c.y + a, c.z + b);
        }
        if (plane == 1) {
            return new b3Pos(c.x + a, c.y, c.z + b);
        }
        return new b3Pos(c.x + a, c.y + b, c.z);
    }

    private void bounds(b3AABB bounds, int color) {
        box(b3MulSV(0.5f, b3Sub(bounds.upperBound, bounds.lowerBound)),
                new b3WorldTransform(new b3Pos(b3MulSV(0.5f, b3Add(bounds.lowerBound, bounds.upperBound))),
                        b3Quat_identity),
                color);
    }

    private void box(b3Vec3 e, b3WorldTransform transform, int color) {
        b3Pos[] p = new b3Pos[8];
        for (int i = 0; i < 8; ++i) {
            p[i] = b3TransformWorldPoint(transform, new b3Vec3(
                    (i & 1) == 0 ? -e.x : e.x,
                    (i & 2) == 0 ? -e.y : e.y,
                    (i & 4) == 0 ? -e.z : e.z));
        }
        int[][] edges = { { 0, 1 }, { 2, 3 }, { 4, 5 }, { 6, 7 }, { 0, 2 }, { 1, 3 }, { 4, 6 }, { 5, 7 },
                { 0, 4 }, { 1, 5 }, { 2, 6 }, { 3, 7 } };
        for (int[] edge : edges) {
            line(p[edge[0]], p[edge[1]], color);
        }
    }

    private void line(b3Pos a, b3Pos b, int color) {
        addLineVertex(a, color);
        addLineVertex(b, color);
    }

    private void addLineVertex(b3Pos point, int rgb) {
        linePositions.add((float) (point.x - renderOrigin.x));
        linePositions.add((float) (point.y - renderOrigin.y));
        linePositions.add((float) (point.z - renderOrigin.z));
        ColorRGBA color = color(rgb, 1.0f);
        lineColors.add(color.r);
        lineColors.add(color.g);
        lineColors.add(color.b);
        lineColors.add(color.a);
    }

    private void uploadLines() {
        if (linePositions.size == 0) {
            lineGeometry.setCullHint(Spatial.CullHint.Always);
            return;
        }
        lineMesh.clearBuffer(VertexBuffer.Type.Position);
        lineMesh.clearBuffer(VertexBuffer.Type.Color);
        lineMesh.setBuffer(VertexBuffer.Type.Position, 3,
                BufferUtils.createFloatBuffer(linePositions.toArray()));
        lineMesh.setBuffer(VertexBuffer.Type.Color, 4, BufferUtils.createFloatBuffer(lineColors.toArray()));
        lineMesh.updateCounts();
        lineMesh.updateBound();
        lineGeometry.setCullHint(Spatial.CullHint.Never);
    }

    private void text(b3Pos position, String value, int color, float worldSize) {
        if (value == null || value.isEmpty()) {
            return;
        }
        BitmapText label = new BitmapText(assets.loadFont("Interface/Fonts/Default.fnt"));
        label.setName("sample-label");
        label.setText(value);
        label.setSize(worldSize);
        label.setColor(color(color, 1.0f));
        label.setLocalTranslation(worldToView(position));
        label.setQueueBucket(com.jme3.renderer.queue.RenderQueue.Bucket.Transparent);
        BillboardControl billboard = new BillboardControl();
        billboard.setAlignment(BillboardControl.Alignment.Screen);
        label.addControl(billboard);
        overlayRoot.attachChild(label);
    }

    private static Vector3f vector(b3Vec3 value) {
        return new Vector3f(value.x, value.y, value.z);
    }

    private static ColorRGBA color(int rgb, float alpha) {
        return new ColorRGBA(((rgb >>> 16) & 255) / 255.0f, ((rgb >>> 8) & 255) / 255.0f,
                (rgb & 255) / 255.0f, alpha);
    }

    private static final class ShapeHandle {
        final Node node;
        final b3ShapeId shapeId;
        final List<Geometry> geometries = new ArrayList<>();
        final b3Pos previousPosition = new b3Pos();
        final b3Pos currentPosition = new b3Pos();
        final b3Pos presentedPosition = new b3Pos();
        final Quaternion previousRotation = new Quaternion();
        final Quaternion currentRotation = new Quaternion();
        final Quaternion presentedRotation = new Quaternion();
        boolean initialized;
        int appearance = b3_colorWhite;
        int appearanceKey = Integer.MIN_VALUE;

        ShapeHandle(Node node, b3ShapeId shapeId) {
            this.node = node;
            this.shapeId = new b3ShapeId(shapeId.index1, shapeId.world0, shapeId.generation);
            collectGeometries(node, geometries);
        }

        void capture(b3WorldTransform transform) {
            if (!initialized) {
                previousPosition.set(transform.p);
                currentPosition.set(transform.p);
                set(previousRotation, transform);
                set(currentRotation, transform);
                initialized = true;
                return;
            }
            // The last presentation may have been at alpha zero, even for many frames in a row.
            previousPosition.set(currentPosition);
            previousRotation.set(currentRotation);
            currentPosition.set(transform.p);
            set(currentRotation, transform);
        }

        void present(float alpha, b3Pos origin) {
            if (!initialized) {
                return;
            }
            presentedPosition.set(
                    previousPosition.x + alpha * (currentPosition.x - previousPosition.x),
                    previousPosition.y + alpha * (currentPosition.y - previousPosition.y),
                    previousPosition.z + alpha * (currentPosition.z - previousPosition.z));
            presentedRotation.slerp(previousRotation, currentRotation, alpha);
            node.setLocalTranslation((float) (presentedPosition.x - origin.x),
                    (float) (presentedPosition.y - origin.y), (float) (presentedPosition.z - origin.z));
            node.setLocalRotation(presentedRotation);
        }

        private static void set(Quaternion target, b3WorldTransform transform) {
            target.set(transform.q.v.x, transform.q.v.y, transform.q.v.z, transform.q.s);
        }

        private static void collectGeometries(Spatial spatial, List<Geometry> target) {
            if (spatial instanceof Geometry) {
                target.add((Geometry) spatial);
            } else if (spatial instanceof Node) {
                for (Spatial child : ((Node) spatial).getChildren()) {
                    collectGeometries(child, target);
                }
            }
        }
    }

    private static final class FloatList {
        private float[] values = new float[256];
        private int size;

        void add(float value) {
            if (size == values.length) {
                float[] grown = new float[values.length * 2];
                System.arraycopy(values, 0, grown, 0, size);
                values = grown;
            }
            values[size++] = value;
        }

        void clear() {
            size = 0;
        }

        float[] toArray() {
            float[] result = new float[size];
            System.arraycopy(values, 0, result, 0, size);
            return result;
        }
    }
}
