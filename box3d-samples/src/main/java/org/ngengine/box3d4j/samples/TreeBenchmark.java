package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEFAULT_MASK_BITS;
import static org.ngengine.box3d4j.B3.b3AABB_Center;
import static org.ngengine.box3d4j.B3.b3AABB_Extents;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3ClampInt;
import static org.ngengine.box3d4j.B3.b3ClosestPointToAABB;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DistanceSquared;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Create;
import static org.ngengine.box3d4j.B3.b3DynamicTree_CreateProxy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Destroy;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetAreaRatio;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetRootBounds;
import static org.ngengine.box3d4j.B3.b3DynamicTree_GetUserData;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Load;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Query;
import static org.ngengine.box3d4j.B3.b3DynamicTree_QueryClosest;
import static org.ngengine.box3d4j.B3.b3DynamicTree_RayCast;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Rebuild;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Save;
import static org.ngengine.box3d4j.B3.b3DynamicTree_Validate;
import static org.ngengine.box3d4j.B3.b3GetGraphColor;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3Max;
import static org.ngengine.box3d4j.B3.b3Min;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3ToPos;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorBlue;
import static org.ngengine.box3d4j.B3.b3_colorCyan;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorLightBlue;
import static org.ngengine.box3d4j.B3.b3_colorLightGray;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorRed;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStream;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3DynamicTree;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3RayCastInput;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3TreeNode;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct renderer-neutral port of Tree / Benchmark.
 */
public final class TreeBenchmark {
    private TreeBenchmark() {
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
        State state = new State();
        state.createTree();
        return new SampleScene("tree-benchmark", world, new b3BodyId(),
                null, (float timeStep) -> state.stepQueries(), state.controls(), true,
                state::close, state::draw, state::viewBounds);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    static final class State implements AutoCloseable {
        static final int TEST_COUNT = 1024;
        static final String SAVE_FILE = "tree.dt";
        static final String[] FILE_NAMES = { "bounds01", "bounds02", "bounds03" };
        static final float[] FILE_SCALES = { 1.0f, 1.0f, 0.01f };

        final SampleRandom random = new SampleRandom(12345);
        final Ray[] rays = new Ray[TEST_COUNT];
        final b3AABB[] overlapQueries = new b3AABB[TEST_COUNT];
        final b3Sphere[] closestPointQueries = new b3Sphere[TEST_COUNT];
        b3DynamicTree tree = new b3DynamicTree();
        Proxy[] proxies = new Proxy[0];
        int[] depths = new int[0];
        b3Pos closestPoint = new b3Pos();
        float areaRatio;
        float rayTime;
        float overlapTime;
        float closestTime;
        float buildTime;
        float drawDistance = 1.0f;
        float loadScale = 1.0f;
        int fileIndex;
        int testIndex;
        int timeStamp = 1;
        int drawLevel = -1;
        int height;
        boolean haveClosest;
        boolean doOverlap;
        boolean doClosest;
        boolean doRay;

        State() {
            for (int i = 0; i < TEST_COUNT; ++i) {
                rays[i] = new Ray();
                overlapQueries[i] = new b3AABB();
                closestPointQueries[i] = new b3Sphere();
            }
        }

        List<SampleControl> controls() {
            return List.of(
                    SampleControl.choice("file", "File", FILE_NAMES,
                            () -> fileIndex, (int value) -> {
                                fileIndex = value;
                                createTree();
                            }),
                    SampleControl.action("top-down", "Top Down", this::topDown),
                    SampleControl.toggle("ray-cast", "Ray Cast", () -> doRay,
                            (Boolean value) -> doRay = value),
                    SampleControl.toggle("overlap", "Overlap", () -> doOverlap,
                            (Boolean value) -> doOverlap = value),
                    SampleControl.toggle("closest-point", "Closet Point", () -> doClosest,
                            (Boolean value) -> doClosest = value),
                    SampleControl.action("profile", "Profile", this::profile),
                    SampleControl.decimal("test", "Test", () -> (float) testIndex,
                            (Float value) -> testIndex = b3ClampInt(Math.round(value), 0, TEST_COUNT - 1),
                            0.0f, TEST_COUNT - 1.0f, 1.0f, 0),
                    SampleControl.decimal("level", "Level", () -> (float) drawLevel,
                            (Float value) -> drawLevel = b3ClampInt(Math.round(value), -1, height),
                            -1.0f, 64.0f, 1.0f, 0),
                    SampleControl.decimal("kilometers", "Kilometers", () -> drawDistance,
                            (Float value) -> drawDistance = value, 0.5f, 20.0f, 0.5f, 1),
                    SampleControl.action("save", "Save", () -> b3DynamicTree_Save(tree, SAVE_FILE)),
                    SampleControl.action("load", "Load", this::loadTree),
                    SampleControl.decimal("load-scale", "Load Scale", () -> loadScale,
                            (Float value) -> loadScale = value, 0.01f, 1.0f, 0.01f, 2));
        }

        void createTree() {
            destroyTree();
            tree = b3DynamicTree_Create(512);
            List<Proxy> loaded = readProxies(fileIndex);
            proxies = loaded.toArray(new Proxy[0]);
            long start = System.nanoTime();
            for (int i = 0; i < proxies.length; ++i) {
                Proxy proxy = proxies[i];
                proxy.proxyId = b3DynamicTree_CreateProxy(tree, proxy.aabb, 1L, i);
                proxy.queryTimeStamp = 0;
                proxy.rayTimeStamp = 0;
            }
            buildTime = millisecondsSince(start);
            b3DynamicTree_Validate(tree);
            areaRatio = b3DynamicTree_GetAreaRatio(tree);
            height = computeDepths();
            drawLevel = -1;
            generate();
        }

        void loadTree() {
            b3DynamicTree loaded = b3DynamicTree_Load(SAVE_FILE, loadScale);
            if (loaded.proxyCount == 0 || loaded.nodeCapacity == 0) {
                return;
            }
            destroyTree();
            tree = loaded;
            int proxyCount = tree.proxyCount;
            proxies = new Proxy[proxyCount];
            for (int i = 0; i < tree.nodeEnd; ++i) {
                b3TreeNode node = tree.nodes[i];
                if (!node.isAllocated() || !node.isLeaf()) {
                    continue;
                }
                int index = Math.toIntExact(b3DynamicTree_GetUserData(tree, node.flagIndex & 0x3fffffff));
                if (index < 0 || index >= proxyCount) {
                    throw new IllegalStateException("tree leaf user data is not dense");
                }
                Proxy proxy = new Proxy();
                proxy.aabb = node.aabb.copy();
                proxy.proxyId = node.flagIndex & 0x3fffffff;
                proxies[index] = proxy;
            }
            for (Proxy proxy : proxies) {
                if (proxy == null) {
                    throw new IllegalStateException("tree leaf user data is sparse");
                }
            }
            buildTime = 0.0f;
            b3DynamicTree_Validate(tree);
            areaRatio = b3DynamicTree_GetAreaRatio(tree);
            height = computeDepths();
            drawLevel = -1;
            generate();
        }

        int computeDepths() {
            depths = new int[tree.nodeCapacity];
            if (tree.proxyCount == 0 || tree.nodes[0].isLeaf()) {
                return 0;
            }
            int[] pairs = new int[tree.nodeEnd];
            int[] levels = new int[tree.nodeEnd];
            int front = 0;
            int back = 1;
            int maximum = 0;
            pairs[0] = tree.nodes[0].flagIndex & 0x3fffffff;
            levels[0] = 1;
            while (front < back) {
                int pair = pairs[front];
                int depth = levels[front++];
                maximum = Math.max(maximum, depth);
                for (int i = 0; i < 2; ++i) {
                    int index = pair + i;
                    b3TreeNode node = tree.nodes[index];
                    depths[index] = depth;
                    if (!node.isLeaf()) {
                        pairs[back] = node.flagIndex & 0x3fffffff;
                        levels[back++] = depth + 1;
                    }
                }
            }
            return maximum;
        }

        void generate() {
            b3AABB bounds = b3DynamicTree_GetRootBounds(tree);
            b3Vec3 extents = b3AABB_Extents(bounds);
            float radius = (extents.x + extents.y + extents.z) / 3.0f;
            for (int i = 0; i < TEST_COUNT; ++i) {
                Ray ray = rays[i];
                ray.origin = random.vector(bounds.lowerBound, bounds.upperBound);
                b3Vec3 end = random.vector(bounds.lowerBound, bounds.upperBound);
                ray.translation = b3Sub(end, ray.origin);
                float scale = random.range(0.01f, 0.2f);
                b3Vec3 center = random.vector(bounds.lowerBound, bounds.upperBound);
                b3Vec3 lower = b3Sub(center, b3MulSV(scale, extents));
                b3Vec3 upper = b3Add(center, b3MulSV(scale, extents));
                overlapQueries[i] = new b3AABB(b3Min(lower, upper), b3Max(lower, upper));
                closestPointQueries[i] = new b3Sphere(center, scale * radius);
            }
        }

        void topDown() {
            long start = System.nanoTime();
            b3DynamicTree_Rebuild(tree, true);
            buildTime = millisecondsSince(start);
            areaRatio = b3DynamicTree_GetAreaRatio(tree);
            height = computeDepths();
            drawLevel = Math.min(drawLevel, height);
        }

        void profile() {
            long start = System.nanoTime();
            for (Ray ray : rays) {
                rayCast(ray);
            }
            rayTime = millisecondsSince(start);
            start = System.nanoTime();
            for (b3AABB query : overlapQueries) {
                overlap(query);
            }
            overlapTime = millisecondsSince(start);
            start = System.nanoTime();
            for (int i = 0; i < TEST_COUNT; ++i) {
                closest(i, true);
            }
            closestTime = millisecondsSince(start);
        }

        void stepQueries() {
            ++timeStamp;
            if (doRay) {
                rayCast(rays[testIndex]);
            }
            if (doOverlap) {
                overlap(overlapQueries[testIndex]);
            }
            if (doClosest) {
                closest(testIndex, false);
            }
        }

        private void rayCast(Ray ray) {
            b3RayCastInput input = new b3RayCastInput(ray.origin, ray.translation, 1.0f);
            b3DynamicTree_RayCast(tree, input, B3_DEFAULT_MASK_BITS, false,
                    (b3RayCastInput query, int proxyId, long userData, Object context) -> {
                        proxies[Math.toIntExact(userData)].rayTimeStamp = timeStamp;
                        return 1.0f;
                    }, null);
        }

        private void overlap(b3AABB query) {
            b3DynamicTree_Query(tree, query, B3_DEFAULT_MASK_BITS, false,
                    (int proxyId, long userData, Object context) -> {
                        proxies[Math.toIntExact(userData)].queryTimeStamp = timeStamp;
                        return true;
                    }, null);
        }

        private void closest(int queryIndex, boolean preserveUpstreamProfileIndex) {
            b3Sphere query = closestPointQueries[queryIndex];
            float[] distanceSquared = { query.radius * query.radius };
            closestPoint = b3ToPos(query.center);
            haveClosest = false;
            b3DynamicTree_QueryClosest(tree, query.center, B3_DEFAULT_MASK_BITS, false,
                    (float minimum, int proxyId, long userData, Object context) -> {
                        Proxy proxy = proxies[Math.toIntExact(userData)];
                        proxy.queryTimeStamp = timeStamp;
                        int distanceIndex = preserveUpstreamProfileIndex ? testIndex : queryIndex;
                        b3Vec3 point = closestPointQueries[distanceIndex].center;
                        b3Vec3 candidate = b3ClosestPointToAABB(point, proxy.aabb);
                        float candidateDistance = b3DistanceSquared(point, candidate);
                        if (candidateDistance < minimum) {
                            closestPoint = b3ToPos(candidate);
                            haveClosest = true;
                        }
                        return candidateDistance;
                    }, null, distanceSquared);
        }

        void draw(SampleOverlay.Sink sink) {
            sink.line(new b3Pos(), new b3Pos(2.0f, 0.0f, 0.0f), b3_colorRed);
            sink.line(new b3Pos(), new b3Pos(0.0f, 2.0f, 0.0f), b3_colorGreen);
            sink.line(new b3Pos(), new b3Pos(0.0f, 0.0f, 2.0f), b3_colorBlue);
            float maximumDistanceSquared = drawDistance * drawDistance * 1_000_000.0f;
            if (drawLevel >= 0) {
                int color = b3GetGraphColor(drawLevel % 24);
                for (int i = 0; i < tree.nodeEnd; ++i) {
                    b3TreeNode node = tree.nodes[i];
                    if (!node.isAllocated() || depths[i] != drawLevel) {
                        continue;
                    }
                    if (drawLevel < 10
                            || b3LengthSquared(b3AABB_Center(node.aabb)) < maximumDistanceSquared) {
                        drawBounds(sink, node.aabb, color);
                    }
                }
            } else {
                for (int i = 0; i < tree.nodeEnd; ++i) {
                    b3TreeNode node = tree.nodes[i];
                    if (!node.isAllocated() || !node.isLeaf()) {
                        continue;
                    }
                    if (b3LengthSquared(b3AABB_Center(node.aabb)) > maximumDistanceSquared) {
                        continue;
                    }
                    Proxy proxy = proxies[Math
                            .toIntExact(b3DynamicTree_GetUserData(tree, node.flagIndex & 0x3fffffff))];
                    int color = proxy.queryTimeStamp == timeStamp
                            || proxy.rayTimeStamp == timeStamp ? b3_colorLightGray : b3_colorLightBlue;
                    drawBounds(sink, node.aabb, color);
                }
            }
            if (doRay) {
                Ray ray = rays[testIndex];
                sink.line(b3ToPos(ray.origin), b3ToPos(b3Add(ray.origin, ray.translation)),
                        b3_colorRed);
            }
            if (doOverlap) {
                drawBounds(sink, overlapQueries[testIndex], b3_colorRed);
            }
            if (doClosest) {
                sink.sphere(b3WorldTransform_identity, closestPointQueries[testIndex],
                        b3_colorCyan);
                if (haveClosest) {
                    sink.point(closestPoint, 15.0f, b3_colorOrange);
                }
            }
        }

        b3AABB viewBounds() {
            return b3DynamicTree_GetRootBounds(tree);
        }

        @Override
        public void close() {
            destroyTree();
        }

        private void destroyTree() {
            if (tree != null && tree.nodeCapacity > 0) {
                b3DynamicTree_Destroy(tree);
            }
            tree = new b3DynamicTree();
        }

        private static List<Proxy> readProxies(int index) {
            String resource = "trees/" + FILE_NAMES[index] + ".txt";
            InputStream stream = TreeBenchmark.class.getClassLoader().getResourceAsStream(resource);
            if (stream == null) {
                throw new IllegalStateException("missing tree resource " + resource);
            }
            float scale = FILE_SCALES[index];
            List<Proxy> result = new ArrayList<>();
            try (BufferedReader reader = new BufferedReader(new InputStreamReader(stream,
                    StandardCharsets.UTF_8))) {
                String line;
                while ((line = reader.readLine()) != null) {
                    line = line.trim();
                    if (line.isEmpty() || line.startsWith("#")) {
                        continue;
                    }
                    String[] fields = line.split("\\s+");
                    if (fields.length != 6) {
                        continue;
                    }
                    float[] value = new float[6];
                    for (int i = 0; i < value.length; ++i) {
                        value[i] = Float.parseFloat(fields[i]);
                    }
                    Proxy proxy = new Proxy();
                    proxy.aabb = new b3AABB(
                            new b3Vec3(scale * value[0], scale * value[1], scale * value[2]),
                            new b3Vec3(scale * value[3], scale * value[4], scale * value[5]));
                    result.add(proxy);
                }
            } catch (IOException | NumberFormatException exception) {
                throw new IllegalStateException("cannot read " + resource, exception);
            }
            return result;
        }

        private static void drawBounds(SampleOverlay.Sink sink, b3AABB bounds, int color) {
            b3Pos p000 = new b3Pos(bounds.lowerBound.x, bounds.lowerBound.y, bounds.lowerBound.z);
            b3Pos p001 = new b3Pos(bounds.lowerBound.x, bounds.lowerBound.y, bounds.upperBound.z);
            b3Pos p010 = new b3Pos(bounds.lowerBound.x, bounds.upperBound.y, bounds.lowerBound.z);
            b3Pos p011 = new b3Pos(bounds.lowerBound.x, bounds.upperBound.y, bounds.upperBound.z);
            b3Pos p100 = new b3Pos(bounds.upperBound.x, bounds.lowerBound.y, bounds.lowerBound.z);
            b3Pos p101 = new b3Pos(bounds.upperBound.x, bounds.lowerBound.y, bounds.upperBound.z);
            b3Pos p110 = new b3Pos(bounds.upperBound.x, bounds.upperBound.y, bounds.lowerBound.z);
            b3Pos p111 = new b3Pos(bounds.upperBound.x, bounds.upperBound.y, bounds.upperBound.z);
            sink.line(p000, p001, color);
            sink.line(p000, p010, color);
            sink.line(p000, p100, color);
            sink.line(p111, p110, color);
            sink.line(p111, p101, color);
            sink.line(p111, p011, color);
            sink.line(p001, p011, color);
            sink.line(p001, p101, color);
            sink.line(p010, p011, color);
            sink.line(p010, p110, color);
            sink.line(p100, p101, color);
            sink.line(p100, p110, color);
        }

        private static float millisecondsSince(long start) {
            return (System.nanoTime() - start) * 1.0e-6f;
        }
    }

    static final class Proxy {
        b3AABB aabb = new b3AABB();
        int proxyId;
        int queryTimeStamp;
        int rayTimeStamp;
    }

    static final class Ray {
        b3Vec3 origin = new b3Vec3();
        b3Vec3 translation = new b3Vec3();
    }
}
