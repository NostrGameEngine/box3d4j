package org.ngengine.box3d4j.debugger;

import static org.ngengine.box3d4j.B3.b3IsValidAABB;
import static org.ngengine.box3d4j.B3.b3World_GetCounters;
import static org.ngengine.box3d4j.B3.b3World_GetProfile;
import static org.ngengine.box3d4j.B3.b3World_GetWorkerCount;
import static org.ngengine.box3d4j.B3.b3World_SetWorkerCount;

import com.jme3.app.SimpleApplication;
import com.jme3.asset.AssetManager;
import com.jme3.font.BitmapFont;
import com.jme3.font.BitmapText;
import com.jme3.input.KeyInput;
import com.jme3.input.MouseInput;
import com.jme3.input.controls.ActionListener;
import com.jme3.input.controls.AnalogListener;
import com.jme3.input.controls.KeyTrigger;
import com.jme3.input.controls.MouseAxisTrigger;
import com.jme3.input.controls.MouseButtonTrigger;
import com.jme3.light.AmbientLight;
import com.jme3.light.DirectionalLight;
import com.jme3.material.Material;
import com.jme3.math.ColorRGBA;
import com.jme3.math.Quaternion;
import com.jme3.math.Vector2f;
import com.jme3.math.Vector3f;
import com.jme3.post.FilterPostProcessor;
import com.jme3.post.filters.FXAAFilter;
import com.jme3.renderer.Camera;
import com.jme3.renderer.Caps;
import com.jme3.renderer.queue.RenderQueue;
import com.jme3.scene.Geometry;
import com.jme3.scene.Node;
import com.jme3.scene.Spatial;
import com.jme3.scene.debug.Grid;
import com.jme3.scene.shape.Quad;
import com.jme3.system.AppSettings;
import com.jme3.system.JmeSystem;
import com.jme3.system.Platform;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3Counters;
import org.ngengine.box3d4j.b3DebugDraw;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Profile;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.samples.SampleCatalog;
import org.ngengine.box3d4j.samples.SampleControl;
import org.ngengine.box3d4j.samples.SampleOverlay;
import org.ngengine.box3d4j.samples.SampleScene;

/**
 * Interactive jMonkeyEngine sample browser and physics debugger for Box3D4J.
 */
public final class Box3D4JDebugger extends SimpleApplication {
    private static final float SIDEBAR_WIDTH = 360.0f;
    private static final float TOOLBAR_HEIGHT = 58.0f;
    private static final float STATUS_HEIGHT = 32.0f;
    private static final float LIST_ROW_HEIGHT = 27.0f;
    private static final int MAX_VIEWER_WORKERS = 8;

    private static final ColorRGBA BACKGROUND = color(0x111719);
    private static final ColorRGBA PANEL = color(0x202625);
    private static final ColorRGBA PANEL_ALT = color(0x29312F);
    private static final ColorRGBA PANEL_HOVER = color(0x33433E);
    private static final ColorRGBA TEXT = color(0xE8F0F2);
    private static final ColorRGBA MUTED = color(0x8FA3AA);
    private static final ColorRGBA CYAN = color(0x41C7D9);
    private static final ColorRGBA GREEN = color(0x65D48A);
    private static final ColorRGBA AMBER = color(0xF0B44D);

    private final List<SampleCatalog.Entry> liveSamples = new ArrayList<>();
    private final Node uiNode = new Node("Debugger UI");
    private final List<HitTarget> hitTargets = new ArrayList<>();
    private final MouseDragController mouseDrag = new MouseDragController();
    private final ProjectileShooter projectileShooter = new ProjectileShooter();
    private final RecordingPlaybackController playback = new RecordingPlaybackController();
    private final ArrayDeque<Runnable> physicsCommands = new ArrayDeque<>();

    private DebugSceneRenderer renderer;
    private ViewerTaskScheduler taskScheduler;
    private ViewerPhysicsLoop physicsLoop;
    private SampleScene scene;
    private BitmapFont font;
    private BitmapText stateText;
    private BitmapText statsText;
    private BitmapText tooltipText;
    private int sampleIndex;
    private float sidebarScroll;
    private float sidebarMaxScroll;
    private Node uiParent = uiNode;
    private float uiYOffset;
    private int stepCount;
    private int liveStepCount;
    private int viewportWidth;
    private int viewportHeight;
    private int workerCount;
    private float accumulator;
    private float targetHz = 60.0f;
    private float statusElapsed = 1.0f;
    private float drawMilliseconds;
    private float snapshotFraction;
    private b3Counters displayedCounters = new b3Counters();
    private b3Profile displayedProfile = new b3Profile();
    private int displayedWorkerCount = 1;
    private int displayedControlCount;
    private boolean displayedDragging;
    private boolean displayedCapturing;
    private boolean displayedPlayback;
    private boolean displayedDiverged;
    private boolean snapshotDirty;
    private boolean fitRequested;
    private Integer pendingSampleIndex;
    private boolean pendingPlaybackToggle;
    private Integer pendingPlaybackSeek;
    private Runnable pendingDragUpdate;
    private boolean dragRequested;
    private boolean paused;
    private boolean singleStep;
    private boolean uiDirty = true;
    private boolean orbiting;
    private float previousMouseX;
    private float previousMouseY;
    private HitTarget pressedTarget;
    private Vector3f cameraTarget = new Vector3f();
    private float cameraSceneRadius = 1.0f;

    public static void main(String[] args) {
        Box3D4JDebugger app = new Box3D4JDebugger();
        AppSettings settings = new AppSettings(true);
        settings.setTitle("box3d4j Debugger");
        settings.setResolution(1440, 900);
        settings.setResizable(true);
        settings.setVSync(true);
        // ANGLE's macOS blit path is single-sample; requesting MSAA only adds a fallback blit.
        settings.setSamples(0);
        settings.setAudioRenderer(null);
        if (System.getProperty("os.name", "").toLowerCase(Locale.ROOT).contains("mac")) {
            settings.setRenderer(AppSettings.ANGLE_GLES3);
        }
        app.setShowSettings(false);
        app.setSettings(settings);
        app.start();
    }

    @Override
    public void simpleInitApp() {
        setDisplayFps(false);
        setDisplayStatView(false);
        setPauseOnLostFocus(false);
        flyCam.setEnabled(false);
        inputManager.setCursorVisible(true);
        viewPort.setBackgroundColor(BACKGROUND);
        cam.setFrustumPerspective(45.0f, cam.getWidth() / (float) cam.getHeight(), 0.1f, 2500.0f);

        configureLighting();
        configureSky();
        configureAntialiasing();
        configureGrid();
        boolean meshInstancing = renderManager.getRenderer().getCaps().contains(Caps.MeshInstancing);
        renderer = new DebugSceneRenderer(assetManager, rootNode, meshInstancing);
        System.out.println("box3d4j viewer: renderer=" + settings.getRenderer()
                + ", meshInstancing=" + meshInstancing);
        boolean browser = JmeSystem.getPlatform() == Platform.Web;
        workerCount = configuredWorkerCount(Runtime.getRuntime().availableProcessors());
        taskScheduler = new ViewerTaskScheduler(workerCount);
        physicsLoop = new ViewerPhysicsLoop();
        for (SampleCatalog.Entry entry : SampleCatalog.entries()) {
            if (!entry.hasLiveScene()) {
                continue;
            }
            if (browser && "Shapes / Single Buoyancy".equals(entry.qualifiedName())) {
                liveSamples.add(0, entry);
            } else {
                liveSamples.add(entry);
            }
        }
        if (liveSamples.isEmpty()) {
            throw new IllegalStateException("sample catalog has no live scenes");
        }

        font = assetManager.loadFont("Interface/Fonts/Default.fnt");
        guiNode.attachChild(uiNode);
        viewportWidth = cam.getWidth();
        viewportHeight = cam.getHeight();
        configureInput();
        startSample(Math.max(0, Math.min(liveSamples.size() - 1,
                Integer.getInteger("box3d4j.debugger.sample", 0))));
    }

    @Override
    public void simpleUpdate(float tpf) {
        if (cam.getWidth() != viewportWidth || cam.getHeight() != viewportHeight) {
            viewportWidth = cam.getWidth();
            viewportHeight = cam.getHeight();
            updateCameraDepthRange();
            uiDirty = true;
        }
        updateOrbit();
        if (dragRequested) {
            updateMouseDrag();
        }

        if (scene != null && (!paused || singleStep)) {
            accumulator = Math.min(accumulator + Math.min(tpf, 0.1f) * targetHz / 60.0f,
                    0.25f);
        } else if (!singleStep) {
            accumulator = 0.0f;
        }

        ViewerPhysicsLoop.BatchResult completed = physicsLoop.poll();
        if (completed != null) {
            if (completed.playback) {
                stepCount = playback.frame();
            } else {
                stepCount += completed.advancedSteps;
            }
            if (completed.atEnd) {
                paused = true;
            }
            snapshotDirty = true;
            uiDirty |= completed.atEnd || completed.hadCommands;
        }

        if (!physicsLoop.isRunning()) {
            processBoundaryRequests();
            captureSnapshotIfNeeded();
            if (fitRequested && scene != null) {
                fitRequested = false;
                fitViewNow();
            }
            if (uiDirty) {
                rebuildUi();
                uiDirty = false;
            }
        }
        renderer.present(interpolationAlpha());

        if (!physicsLoop.isRunning()) {
            schedulePhysicsBatch();
        }
        statusElapsed += tpf;
        if (statusElapsed >= 0.25f) {
            updateStatus();
            statusElapsed = 0.0f;
        }
        updateTooltip();
    }

    @Override
    public void destroy() {
        if (physicsLoop != null) {
            physicsLoop.awaitIdle();
        }
        closeScene();
        if (physicsLoop != null) {
            physicsLoop.close();
            physicsLoop = null;
        }
        if (taskScheduler != null) {
            taskScheduler.close();
            taskScheduler = null;
        }
        super.destroy();
    }

    static int configuredWorkerCount(int availableProcessors) {
        int upstreamDefault = Math.max(1, Math.min(MAX_VIEWER_WORKERS, availableProcessors / 2));
        return Math.max(1, Math.min(MAX_VIEWER_WORKERS,
                Integer.getInteger("box3d4j.debugger.workers", upstreamDefault)));
    }

    static int maxPhysicsStepsPerFrame(float targetHz) {
        return Math.max(1, (int) Math.ceil(targetHz / 60.0f));
    }

    private void processBoundaryRequests() {
        if (pendingSampleIndex != null) {
            int index = pendingSampleIndex;
            pendingSampleIndex = null;
            pendingPlaybackToggle = false;
            pendingPlaybackSeek = null;
            startSampleNow(index);
        }
        if (pendingPlaybackToggle) {
            pendingPlaybackToggle = false;
            togglePlaybackNow();
        }
        if (pendingPlaybackSeek != null) {
            int frame = pendingPlaybackSeek;
            pendingPlaybackSeek = null;
            seekPlaybackNow(frame);
        }
    }

    private void captureSnapshotIfNeeded() {
        if (!snapshotDirty || scene == null) {
            return;
        }
        b3WorldId worldId = activeWorldId();
        long drawStart = System.nanoTime();
        renderer.capture(worldId, playback.isPlayingBack() ? SampleOverlay.EMPTY : scene.overlay());
        drawMilliseconds = (System.nanoTime() - drawStart) * 1.0e-6f;
        displayedCounters = b3World_GetCounters(worldId);
        displayedProfile = b3World_GetProfile(worldId);
        displayedWorkerCount = b3World_GetWorkerCount(worldId);
        displayedControlCount = playback.isPlayingBack() ? 0 : scene.controls().size();
        displayedDragging = mouseDrag.isDragging();
        displayedCapturing = playback.isCapturing();
        displayedPlayback = playback.isPlayingBack();
        displayedDiverged = playback.hasDiverged();
        snapshotFraction = 0.0f;
        snapshotDirty = false;
    }

    private float interpolationAlpha() {
        if (paused || scene == null) {
            snapshotFraction = 1.0f;
        } else {
            // Before scheduling the next batch the accumulator includes the time since
            // the completed step. Never rewind a pose while waiting for the next snapshot.
            snapshotFraction = Math.max(snapshotFraction, Math.min(1.0f, accumulator / scene.timeStep()));
        }
        return snapshotFraction;
    }

    private void schedulePhysicsBatch() {
        if (scene == null) {
            return;
        }
        if (pendingDragUpdate != null) {
            physicsCommands.addLast(pendingDragUpdate);
            pendingDragUpdate = null;
        }

        float timeStep = scene.timeStep();
        int requestedSteps = 0;
        if (singleStep) {
            requestedSteps = 1;
            singleStep = false;
            accumulator = Math.max(0.0f, accumulator - timeStep);
        } else if (!paused && accumulator >= timeStep) {
            int maxBatchSteps = Math.max(2, 2 * maxPhysicsStepsPerFrame(targetHz));
            requestedSteps = Math.min((int) (accumulator / timeStep), maxBatchSteps);
            accumulator -= requestedSteps * timeStep;
        }

        if (requestedSteps == 0 && physicsCommands.isEmpty()) {
            return;
        }
        List<Runnable> commands = new ArrayList<>(physicsCommands);
        physicsCommands.clear();
        SampleScene taskScene = scene;
        int steps = requestedSteps;
        physicsLoop.submit(() -> {
            for (Runnable command : commands) {
                command.run();
            }
            boolean replay = playback.isPlayingBack();
            int advanced = 0;
            for (int i = 0; i < steps; ++i) {
                if (replay) {
                    if (!playback.stepFrame()) {
                        break;
                    }
                } else {
                    taskScene.step();
                }
                advanced++;
            }
            return new ViewerPhysicsLoop.BatchResult(steps, advanced, replay,
                    replay && playback.isAtEnd(), !commands.isEmpty());
        });
    }

    private void enqueuePhysicsCommand(Runnable command) {
        physicsCommands.addLast(command);
    }

    private void configureLighting() {
        AmbientLight ambient = new AmbientLight();
        ambient.setColor(new ColorRGBA(0.28f, 0.31f, 0.34f, 1.0f));
        rootNode.addLight(ambient);

        DirectionalLight key = new DirectionalLight();
        key.setDirection(new Vector3f(-0.55f, -1.0f, -0.35f).normalizeLocal());
        key.setColor(new ColorRGBA(1.15f, 1.10f, 1.02f, 1.0f));
        rootNode.addLight(key);

        DirectionalLight fill = new DirectionalLight();
        fill.setDirection(new Vector3f(0.65f, -0.35f, 0.75f).normalizeLocal());
        fill.setColor(new ColorRGBA(0.24f, 0.32f, 0.42f, 1.0f));
        rootNode.addLight(fill);
    }

    private void configureSky() {
        Geometry sky = new Geometry("viewer-sky", new Quad(1.0f, 1.0f));
        sky.setQueueBucket(RenderQueue.Bucket.Sky);
        sky.setCullHint(Spatial.CullHint.Never);
        sky.setShadowMode(RenderQueue.ShadowMode.Off);
        Material gradient = new Material(assetManager, "Box3D/Sky.j3md");
        gradient.setColor("Zenith", color(0x08192E));
        gradient.setColor("Horizon", color(0x46758C));
        gradient.setColor("Ground", color(0x17242A));
        sky.setMaterial(gradient);
        rootNode.attachChild(sky);
    }

    private void configureGrid() {
        rootNode.attachChild(createReferenceGrid(assetManager));
    }

    private void configureAntialiasing() {
        FilterPostProcessor processor = new FilterPostProcessor(assetManager);
        processor.addFilter(new FXAAFilter());
        viewPort.addProcessor(processor);
    }

    static Geometry createReferenceGrid(AssetManager assetManager) {
        // A metre-spaced grid stays legible on benchmark-scale scenes. The old 0.5 m spacing
        // collapsed into a moire pattern when viewed across a large floor.
        Geometry grid = new Geometry("reference-grid", new Grid(41, 41, 1.0f));
        Material material = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
        material.setColor("Color", color(0x31403F));
        grid.setMaterial(material);
        // Keep the reference grid visibly above a floor whose top is y=0. A two-millimetre
        // offset was below depth precision at the benchmark camera distance and caused the
        // apparent transparency/z-fighting reported on the Large Pyramid ground.
        grid.setLocalTranslation(-20.0f, 0.05f, -20.0f);
        return grid;
    }

    private void configureInput() {
        inputManager.addMapping("TogglePlay", new KeyTrigger(KeyInput.KEY_P),
                new KeyTrigger(KeyInput.KEY_SPACE));
        inputManager.addMapping("Step", new KeyTrigger(KeyInput.KEY_PERIOD), new KeyTrigger(KeyInput.KEY_N));
        inputManager.addMapping("Reset", new KeyTrigger(KeyInput.KEY_R));
        inputManager.addMapping("Fit", new KeyTrigger(KeyInput.KEY_F));
        inputManager.addMapping("PreviousSample", new KeyTrigger(KeyInput.KEY_UP));
        inputManager.addMapping("NextSample", new KeyTrigger(KeyInput.KEY_DOWN));
        inputManager.addMapping("Primary", new MouseButtonTrigger(MouseInput.BUTTON_LEFT));
        inputManager.addMapping("Shoot", new MouseButtonTrigger(MouseInput.BUTTON_MIDDLE));
        inputManager.addMapping("Orbit", new MouseButtonTrigger(MouseInput.BUTTON_RIGHT));
        inputManager.addMapping("ZoomIn", new MouseAxisTrigger(MouseInput.AXIS_WHEEL, false));
        inputManager.addMapping("ZoomOut", new MouseAxisTrigger(MouseInput.AXIS_WHEEL, true));

        ActionListener actions = (String name, boolean pressed, float tpf) -> {
            if ("Primary".equals(name)) {
                handlePrimary(pressed);
            } else if ("Shoot".equals(name)) {
                if (pressed) {
                    handleShoot();
                }
            } else if ("Orbit".equals(name)) {
                handleOrbit(pressed);
            } else if (!pressed) {
                handleCommand(name);
            }
        };
        inputManager.addListener(actions, "TogglePlay", "Step", "Reset", "Fit",
                "PreviousSample", "NextSample", "Primary", "Shoot", "Orbit");

        AnalogListener wheel = (String name, float value, float tpf) -> {
            Vector2f cursor = inputManager.getCursorPosition();
            if (cursor.x >= contentWidth()) {
                scrollSidebar("ZoomIn".equals(name) ? -2.0f * LIST_ROW_HEIGHT
                        : 2.0f * LIST_ROW_HEIGHT);
            } else {
                zoomCamera("ZoomIn".equals(name) ? 0.88f : 1.14f);
            }
        };
        inputManager.addListener(wheel, "ZoomIn", "ZoomOut");
    }

    private void handleCommand(String name) {
        switch (name) {
            case "TogglePlay":
                paused = !paused;
                uiDirty = true;
                break;
            case "Step":
                paused = true;
                singleStep = true;
                accumulator = scene == null ? 0.0f : scene.timeStep();
                uiDirty = true;
                break;
            case "Reset":
                if (displayedPlayback) {
                    seekPlayback(0);
                } else {
                    startSample(sampleIndex);
                }
                break;
            case "Fit":
                fitView();
                break;
            case "PreviousSample":
                selectRelative(-1);
                break;
            case "NextSample":
                selectRelative(1);
                break;
            default:
                break;
        }
    }

    private void handlePrimary(boolean pressed) {
        Vector2f cursor = inputManager.getCursorPosition();
        if (pressed) {
            HitTarget target = targetAt(cursor.x, cursor.y);
            if (target != null) {
                pressedTarget = target;
                target.onPress.run();
                return;
            }
            if (scene != null && !displayedPlayback && cursor.x < contentWidth()
                    && cursor.y > STATUS_HEIGHT
                    && cursor.y < viewportHeight - TOOLBAR_HEIGHT) {
                Ray ray = ray(cursor);
                SampleScene expected = scene;
                b3Vec3 viewDirection = new b3Vec3(cam.getDirection().x,
                        cam.getDirection().y, cam.getDirection().z);
                dragRequested = true;
                enqueuePhysicsCommand(() -> {
                    if (scene == expected && !playback.isPlayingBack()) {
                        mouseDrag.begin(expected.worldId(), ray.origin, ray.translation,
                                viewDirection);
                    }
                });
            }
        } else {
            if (pressedTarget != null) {
                pressedTarget.onRelease.run();
                pressedTarget = null;
            }
            dragRequested = false;
            pendingDragUpdate = null;
            enqueuePhysicsCommand(mouseDrag::end);
        }
    }

    private void handleOrbit(boolean pressed) {
        orbiting = pressed;
        if (pressed) {
            Vector2f cursor = inputManager.getCursorPosition();
            previousMouseX = cursor.x;
            previousMouseY = cursor.y;
        }
    }

    private void handleShoot() {
        if (scene == null || displayedPlayback) {
            return;
        }
        Vector2f cursor = inputManager.getCursorPosition();
        if (cursor.x >= contentWidth() || cursor.y <= STATUS_HEIGHT
                || cursor.y >= viewportHeight - TOOLBAR_HEIGHT) {
            return;
        }
        Ray ray = ray(cursor);
        SampleScene expected = scene;
        enqueuePhysicsCommand(() -> {
            if (scene == expected && !playback.isPlayingBack()) {
                projectileShooter.shoot(expected.worldId(), ray.origin, ray.translation);
            }
        });
    }

    private void updateOrbit() {
        if (!orbiting) {
            return;
        }
        Vector2f cursor = inputManager.getCursorPosition();
        float dx = cursor.x - previousMouseX;
        float dy = cursor.y - previousMouseY;
        previousMouseX = cursor.x;
        previousMouseY = cursor.y;
        if (dx == 0.0f && dy == 0.0f) {
            return;
        }

        Vector3f offset = cam.getLocation().subtract(cameraTarget);
        Quaternion yaw = new Quaternion().fromAngleAxis(-dx * 0.0075f, Vector3f.UNIT_Y);
        offset = yaw.mult(offset);
        Vector3f right = Vector3f.UNIT_Y.cross(offset).normalizeLocal();
        Vector3f candidate = new Quaternion().fromAngleAxis(-dy * 0.006f, right).mult(offset);
        if (Math.abs(candidate.normalize().dot(Vector3f.UNIT_Y)) < 0.97f) {
            offset = candidate;
        }
        cam.setLocation(cameraTarget.add(offset));
        cam.lookAt(cameraTarget, Vector3f.UNIT_Y);
        updateCameraDepthRange();
    }

    private void updateMouseDrag() {
        Ray ray = ray(inputManager.getCursorPosition());
        pendingDragUpdate = () -> mouseDrag.updateRay(ray.origin, ray.translation);
    }

    private Ray ray(Vector2f screen) {
        Vector3f near = cam.getWorldCoordinates(screen, 0.0f);
        Vector3f far = cam.getWorldCoordinates(screen, 1.0f);
        Vector3f direction = far.subtract(near).normalizeLocal().multLocal(2500.0f);
        return new Ray(renderer.viewToWorld(near),
                new b3Vec3(direction.x, direction.y, direction.z));
    }

    private void zoomCamera(float factor) {
        Vector3f offset = cam.getLocation().subtract(cameraTarget).multLocal(factor);
        float distance = Math.max(1.0f, Math.min(1500.0f, offset.length()));
        offset.normalizeLocal().multLocal(distance);
        cam.setLocation(cameraTarget.add(offset));
        cam.lookAt(cameraTarget, Vector3f.UNIT_Y);
        updateCameraDepthRange();
    }

    private void startSample(int index) {
        int clamped = Math.max(0, Math.min(liveSamples.size() - 1, index));
        if (physicsLoop != null && physicsLoop.isRunning()) {
            pendingSampleIndex = clamped;
            return;
        }
        startSampleNow(clamped);
    }

    private void startSampleNow(int index) {
        closeScene();
        sampleIndex = Math.max(0, Math.min(liveSamples.size() - 1, index));
        ensureSelectionVisible();
        stepCount = 0;
        accumulator = 0.0f;
        singleStep = false;
        taskScheduler.resize(workerCount);
        scene = liveSamples.get(sampleIndex).createScene(renderer.hooks(taskScheduler));
        ensureSelectionVisible();
        snapshotDirty = true;
        captureSnapshotIfNeeded();
        fitViewNow();
        uiDirty = true;
    }

    private void selectRelative(int delta) {
        startSample((sampleIndex + delta + liveSamples.size()) % liveSamples.size());
    }

    private void closeScene() {
        physicsCommands.clear();
        pendingDragUpdate = null;
        dragRequested = false;
        mouseDrag.end();
        projectileShooter.clear();
        if (scene != null) {
            playback.clear(scene.worldId());
            scene.close();
            scene = null;
        }
        if (renderer != null) {
            renderer.clear();
        }
    }

    private void fitView() {
        if (physicsLoop != null && physicsLoop.isRunning()) {
            fitRequested = true;
            return;
        }
        fitViewNow();
    }

    private void fitViewNow() {
        if (scene == null) {
            return;
        }
        b3AABB bounds = playback.isPlayingBack() ? playback.info().bounds
                : renderer.recommendedViewBounds(scene.worldId(), scene.viewBounds());
        if (!b3IsValidAABB(bounds)) {
            return;
        }
        b3Pos worldCenter = new b3Pos(
                0.5f * (bounds.lowerBound.x + bounds.upperBound.x),
                0.5f * (bounds.lowerBound.y + bounds.upperBound.y),
                0.5f * (bounds.lowerBound.z + bounds.upperBound.z));
        cameraTarget = renderer.worldToView(worldCenter);
        Vector3f extent = new Vector3f(
                bounds.upperBound.x - bounds.lowerBound.x,
                bounds.upperBound.y - bounds.lowerBound.y,
                bounds.upperBound.z - bounds.lowerBound.z);
        cameraSceneRadius = Math.max(1.0f, 0.5f * extent.length());
        float distance = Math.max(10.0f, 1.45f * extent.length());
        Vector3f direction = fitDirection(extent);
        cam.setLocation(cameraTarget.add(direction.mult(distance)));
        cam.lookAt(cameraTarget, Vector3f.UNIT_Y);
        updateCameraDepthRange();
    }

    private void updateCameraDepthRange() {
        float distance = cam.getLocation().distance(cameraTarget);
        Vector2f range = depthRange(distance, cameraSceneRadius);
        configureProjection(cam, contentWidth(), range);
    }

    static void configureProjection(Camera camera, float visibleWidth, Vector2f range) {
        // Keep the optical axis in the visible area without changing picking coordinates.
        float width = Math.max(1, camera.getWidth());
        float height = Math.max(1, camera.getHeight());
        float top = range.x * (float) Math.tan(Math.toRadians(22.5));
        float halfWidth = top * width / height;
        float shift = top * (width - Math.min(width, visibleWidth)) / height;
        camera.setFrustum(range.x, range.y, shift - halfWidth, shift + halfWidth, top, -top);
    }

    static Vector2f depthRange(float cameraDistance, float sceneRadius) {
        // The fit uses moving bodies only. Leave room for the floor, grid and moving objects.
        float margin = Math.max(30.0f, Math.max(1.35f * sceneRadius, 0.45f * cameraDistance));
        float near = Math.max(0.1f, cameraDistance - margin);
        float far = cameraDistance + Math.max(100.0f, margin);
        return new Vector2f(near, far);
    }

    static Vector3f fitDirection(Vector3f extent) {
        float dominant = Math.max(extent.x, Math.max(extent.y, extent.z));
        if (dominant > 0.0f && extent.z < 0.08f * dominant) {
            return new Vector3f(0.08f, 0.28f, 1.0f).normalizeLocal();
        }
        if (dominant > 0.0f && extent.x < 0.08f * dominant) {
            return new Vector3f(1.0f, 0.28f, 0.08f).normalizeLocal();
        }
        return new Vector3f(1.0f, 0.72f, 1.18f).normalizeLocal();
    }

    private void rebuildUi() {
        uiNode.detachAllChildren();
        hitTargets.clear();
        uiParent = uiNode;
        uiYOffset = 0.0f;
        float content = contentWidth();
        float toolbarY = viewportHeight - TOOLBAR_HEIGHT;
        List<SampleControl> controls = scene == null || playback.isPlayingBack()
                ? java.util.Collections.emptyList()
                : scene.controls();
        sidebarMaxScroll = Math.max(0.0f, 14.0f - sidebarLastRowY(controls.size()));
        sidebarScroll = Math.max(0.0f, Math.min(sidebarMaxScroll, sidebarScroll));
        addRect(0.0f, toolbarY, content, TOOLBAR_HEIGHT, PANEL, 10.0f);
        addRect(0.0f, 0.0f, content, STATUS_HEIGHT, PANEL, 10.0f);
        addRect(content, 0.0f, SIDEBAR_WIDTH, viewportHeight, PANEL, 10.0f);

        addButton(14.0f, toolbarY + 9.0f, 42.0f, 40.0f, paused ? ">" : "II",
                "Play / Pause", () -> handleCommand("TogglePlay"), CYAN);
        addButton(62.0f, toolbarY + 9.0f, 42.0f, 40.0f, ">|",
                "Single Step", () -> handleCommand("Step"), GREEN);
        addButton(110.0f, toolbarY + 9.0f, 42.0f, 40.0f, "R",
                "Reset Sample", () -> handleCommand("Reset"), AMBER);
        addButton(158.0f, toolbarY + 9.0f, 42.0f, 40.0f, "F",
                "Fit World", () -> handleCommand("Fit"), TEXT);
        addButton(214.0f, toolbarY + 9.0f, 32.0f, 40.0f, "-",
                "Slower", () -> changeSpeed(-15.0f), MUTED);
        addButton(314.0f, toolbarY + 9.0f, 32.0f, 40.0f, "+",
                "Faster", () -> changeSpeed(15.0f), MUTED);
        addText(Math.round(targetHz) + " Hz", 255.0f, toolbarY + 19.0f, 15.0f, TEXT, 20.0f);
        addText(liveSamples.get(sampleIndex).qualifiedName(), 368.0f, toolbarY + 20.0f,
                17.0f, TEXT, 20.0f);
        tooltipText = content >= 908.0f
                ? addText("", content - 282.0f, toolbarY + 20.0f, 13.0f, MUTED, 20.0f) : null;

        stateText = addText("", 14.0f, 8.0f, 14.0f, GREEN, 20.0f);
        statsText = addText("", 126.0f, 8.0f, 14.0f, TEXT, 20.0f);

        Node sidebarContent = new Node("Scrollable sidebar content");
        sidebarContent.setLocalTranslation(0.0f, sidebarScroll, 0.0f);
        uiNode.attachChild(sidebarContent);
        uiParent = sidebarContent;
        uiYOffset = sidebarScroll;

        float y = viewportHeight - 98.0f;
        addText("THREADING", content + 16.0f, y, 11.0f, CYAN, 20.0f);
        y -= 38.0f;
        addButton(content + 16.0f, y, 48.0f, 32.0f, "-",
                "Use fewer workers in place", () -> changeWorkerCount(-1), MUTED);
        addText(workerCount + " WORKERS", content + 75.0f, y + 8.0f, 13.0f, TEXT, 20.0f);
        addButton(content + 294.0f, y, 48.0f, 32.0f, "+",
                "Use more workers in place", () -> changeWorkerCount(1), MUTED);
        y -= 42.0f;
        addText("CAPTURE / PLAYBACK", content + 16.0f, y, 11.0f, CYAN, 20.0f);
        y -= 42.0f;
        addButton(content + 16.0f, y, 158.0f, 34.0f,
                playback.isCapturing() ? "STOP REC" : "REC",
                playback.isCapturing() ? "Finish recording" : "Record the live sample",
                this::toggleCapture, playback.isCapturing() ? AMBER : GREEN);
        addButton(content + 184.0f, y, 158.0f, 34.0f,
                playback.isPlayingBack() ? "LIVE" : "REPLAY",
                playback.isPlayingBack() ? "Return to the live sample" : "Replay the last capture",
                this::togglePlayback, playback.hasRecording() || playback.isPlayingBack() ? CYAN : MUTED);

        if (playback.isPlayingBack()) {
            y -= 42.0f;
            addPlaybackTimeline(content + 16.0f, y, 326.0f);
        }

        b3DebugDraw options = renderer.options();
        y -= 46.0f;
        addToggle(content + 16.0f, y, 158.0f, "Shapes", options.drawShapes,
                () -> toggle("shapes"));
        addToggle(content + 184.0f, y, 158.0f, "Phong", renderer.usesLighting(),
                () -> toggle("lighting"));
        y -= 32.0f;
        addToggle(content + 16.0f, y, 158.0f, "Joints", options.drawJoints,
                () -> toggle("joints"));
        addToggle(content + 184.0f, y, 158.0f, "Contacts", options.drawContacts,
                () -> toggle("contacts"));
        y -= 32.0f;
        addToggle(content + 16.0f, y, 158.0f, "AABBs", options.drawBounds,
                () -> toggle("bounds"));
        addToggle(content + 184.0f, y, 158.0f, "Mass axes", options.drawMass,
                () -> toggle("mass"));
        y -= 32.0f;
        addToggle(content + 16.0f, y, 158.0f, "Normals", options.drawContactNormals,
                () -> toggle("normals"));
        addToggle(content + 184.0f, y, 158.0f, "Forces", options.drawContactForces,
                () -> toggle("forces"));
        y -= 32.0f;
        addToggle(content + 16.0f, y, 158.0f, "Islands", options.drawIslands,
                () -> toggle("islands"));
        addToggle(content + 184.0f, y, 158.0f, "Graph colors", options.drawGraphColors,
                () -> toggle("graph"));
        y -= 32.0f;
        addToggle(content + 16.0f, y, 158.0f, "Wireframe", renderer.isWireframe(),
                () -> toggle("wireframe"));
        addToggle(content + 184.0f, y, 158.0f, "Joint extras", options.drawJointExtras,
                () -> toggle("jointExtras"));
        y -= 32.0f;
        addToggle(content + 16.0f, y, 158.0f, "Sleep velocity", options.drawSleep,
                () -> toggle("sleep"));
        addToggle(content + 184.0f, y, 158.0f, "Body names", options.drawBodyNames,
                () -> toggle("bodyNames"));

        if (!controls.isEmpty()) {
            y -= 28.0f;
            addText("SAMPLE CONTROLS", content + 16.0f, y, 11.0f, CYAN, 20.0f);
            for (SampleControl control : controls) {
                y -= 38.0f;
                addSampleControl(content + 16.0f, y, 326.0f, control);
            }
        }

        float listTop = y - 18.0f;
        addText("LIVE SAMPLES  " + (sampleIndex + 1) + " / " + liveSamples.size(),
                content + 16.0f, listTop, 11.0f, CYAN, 20.0f);
        listTop -= 10.0f;
        float rowY = listTop - LIST_ROW_HEIGHT;
        for (int index = 0; index < liveSamples.size(); ++index) {
            SampleCatalog.Entry entry = liveSamples.get(index);
            boolean selected = index == sampleIndex;
            float screenY = rowY + sidebarScroll;
            if (screenY > -LIST_ROW_HEIGHT && screenY < viewportHeight - 72.0f) {
                addRect(content + 8.0f, rowY, SIDEBAR_WIDTH - 16.0f,
                        LIST_ROW_HEIGHT - 2.0f,
                        selected ? PANEL_HOVER : (index % 2 == 0 ? PANEL : PANEL_ALT), 11.0f);
                if (selected) {
                    addRect(content + 8.0f, rowY, 4.0f,
                            LIST_ROW_HEIGHT - 2.0f, GREEN, 12.0f);
                }
                addText(truncate(entry.category + " / " + entry.name, 42), content + 20.0f,
                        rowY + 7.0f, 13.5f, selected ? TEXT : MUTED, 20.0f);
                final int selectedIndex = index;
                addHitTarget(content + 8.0f, rowY, SIDEBAR_WIDTH - 16.0f,
                        LIST_ROW_HEIGHT - 2.0f, entry.qualifiedName(),
                        () -> startSample(selectedIndex));
            }
            rowY -= LIST_ROW_HEIGHT;
        }

        uiParent = uiNode;
        uiYOffset = 0.0f;
        // This fixed opaque cap masks scrolled controls and keeps the product title readable.
        addRect(content, viewportHeight - 72.0f, SIDEBAR_WIDTH, 72.0f, PANEL_ALT, 30.0f);
        addText("box3d4j", content + 18.0f, viewportHeight - 32.0f, 22.0f, TEXT, 40.0f);
        addText("3D PHYSICS DEBUGGER", content + 18.0f, viewportHeight - 54.0f,
                12.0f, CYAN, 40.0f);
    }

    private void updateStatus() {
        if (scene == null || stateText == null || statsText == null) {
            return;
        }
        String mode = displayedPlayback ? "REPLAY"
                : displayedCapturing ? "RECORDING" : paused ? "PAUSED" : "RUNNING";
        stateText.setText(mode);
        stateText.setColor(displayedCapturing ? AMBER : paused ? AMBER : GREEN);
        if (contentWidth() < 940.0f) {
            statsText.setText(String.format(Locale.ROOT,
                    "Step %,d   Bodies %d   Contacts %d   Physics %.1f ms   FPS %d%s%s",
                    stepCount, displayedCounters.bodyCount, displayedCounters.contactCount,
                    displayedProfile.step, Math.round(timer.getFrameRate()),
                    displayedDragging ? "   GRABBING" : "", displayedDiverged ? "   DIVERGED" : ""));
            return;
        }
        statsText.setText(String.format(Locale.ROOT,
                "Step %,d   Bodies %d   Shapes %d   Contacts %d   Joints %d   Physics %.1f ms   Solve"
                        + " %.1f ms   Draw %.1f ms   FPS %d   Substeps %d   Workers %d%s%s",
                stepCount, displayedCounters.bodyCount, displayedCounters.shapeCount,
                displayedCounters.contactCount, displayedCounters.jointCount,
                displayedProfile.step, displayedProfile.solve, drawMilliseconds,
                Math.round(timer.getFrameRate()), scene.subSteps(),
                displayedWorkerCount,
                displayedDragging ? "   GRABBING" : "",
                displayedDiverged ? "   DIVERGED" : ""));
    }

    private b3WorldId activeWorldId() {
        return playback.isPlayingBack() ? playback.worldId()
                : scene == null ? new b3WorldId() : scene.worldId();
    }

    private void toggleCapture() {
        if (scene == null || displayedPlayback) {
            return;
        }
        SampleScene expected = scene;
        enqueuePhysicsCommand(() -> {
            if (scene != expected || playback.isPlayingBack()) {
                return;
            }
            if (playback.isCapturing()) {
                playback.stopCapture();
            } else {
                playback.startCapture(expected.worldId());
            }
        });
        uiDirty = true;
    }

    private void togglePlayback() {
        pendingPlaybackToggle = !pendingPlaybackToggle;
        if (physicsLoop.isRunning()) {
            return;
        }
        processBoundaryRequests();
    }

    private void togglePlaybackNow() {
        if (scene == null) {
            return;
        }
        dragRequested = false;
        pendingDragUpdate = null;
        mouseDrag.end();
        if (playback.isPlayingBack()) {
            playback.leavePlayback();
            stepCount = liveStepCount;
            paused = true;
            singleStep = false;
            accumulator = 0.0f;
            snapshotDirty = true;
            captureSnapshotIfNeeded();
            fitViewNow();
            uiDirty = true;
            return;
        }

        liveStepCount = stepCount;
        if (!playback.enterPlayback(1)) {
            uiDirty = true;
            return;
        }
        paused = true;
        singleStep = false;
        accumulator = 0.0f;
        stepCount = playback.frame();
        snapshotDirty = true;
        captureSnapshotIfNeeded();
        fitViewNow();
        uiDirty = true;
    }

    private void seekPlayback(int frame) {
        pendingPlaybackSeek = frame;
        if (physicsLoop.isRunning()) {
            return;
        }
        processBoundaryRequests();
    }

    private void seekPlaybackNow(int frame) {
        if (!playback.isPlayingBack()) {
            return;
        }
        playback.seekFrame(frame);
        stepCount = playback.frame();
        paused = true;
        singleStep = false;
        accumulator = 0.0f;
        snapshotDirty = true;
        uiDirty = true;
    }

    private void addPlaybackTimeline(float x, float y, float width) {
        int frame = playback.frame();
        int frameCount = playback.frameCount();
        addButton(x, y, 36.0f, 30.0f, "|<", "First frame", () -> seekPlayback(0), MUTED);
        addButton(x + 40.0f, y, 42.0f, 30.0f, "-60", "Back 60 frames",
                () -> seekPlayback(frame - 60), MUTED);

        float trackX = x + 86.0f;
        float trackWidth = width - 172.0f;
        addRect(trackX, y, trackWidth, 30.0f, PANEL_ALT, 11.0f);
        float progress = frameCount == 0 ? 0.0f : frame / (float) frameCount;
        addRect(trackX, y, trackWidth * progress, 3.0f, CYAN, 12.0f);
        BitmapText label = addText(frame + " / " + frameCount, trackX + 0.5f * trackWidth,
                y + 7.0f, 12.0f, TEXT, 20.0f);
        label.setBox(new com.jme3.font.Rectangle(-0.5f * trackWidth, 0.0f, trackWidth, 22.0f));
        label.setAlignment(BitmapFont.Align.Center);
        addHitTarget(trackX, y, trackWidth, 30.0f, "Seek recording", () -> {
            float cursorX = inputManager.getCursorPosition().x;
            float ratio = Math.max(0.0f, Math.min(1.0f, (cursorX - trackX) / trackWidth));
            seekPlayback(Math.round(ratio * frameCount));
        });

        addButton(x + width - 82.0f, y, 42.0f, 30.0f, "+60", "Forward 60 frames",
                () -> seekPlayback(frame + 60), MUTED);
        addButton(x + width - 36.0f, y, 36.0f, 30.0f, ">|", "Last frame",
                () -> seekPlayback(frameCount), MUTED);
    }

    private void addSampleControl(float x, float y, float width, SampleControl control) {
        if (control.kind == SampleControl.Kind.ACTION) {
            addRect(x, y, width, 34.0f, PANEL_ALT, 11.0f);
            addRect(x, y, 4.0f, 34.0f, AMBER, 12.0f);
            addText(control.label, x + 14.0f, y + 9.0f, 14.0f, TEXT, 20.0f);
            addHitTarget(x, y, width, 34.0f, control.label, () -> activate(control));
            return;
        }
        if (control.kind == SampleControl.Kind.TOGGLE) {
            boolean enabled = control.isEnabled();
            addRect(x, y, width, 34.0f, enabled ? PANEL_HOVER : PANEL_ALT, 11.0f);
            addRect(x + 10.0f, y + 10.0f, 14.0f, 14.0f, enabled ? GREEN : MUTED, 12.0f);
            addText(control.label, x + 34.0f, y + 9.0f, 14.0f, enabled ? TEXT : MUTED, 20.0f);
            addText(control.valueLabel(), x + width - 44.0f, y + 10.0f, 11.0f,
                    enabled ? GREEN : MUTED, 20.0f);
            addHitTarget(x, y, width, 34.0f, control.label, () -> activate(control));
            return;
        }

        addRect(x, y, width, 34.0f, PANEL_ALT, 11.0f);
        addText(control.label, x + 12.0f, y + 9.0f, 13.5f, TEXT, 20.0f);
        addText(truncate(control.valueLabel(), 15), x + width - 174.0f, y + 9.0f,
                13.0f, CYAN, 20.0f);
        addRect(x + width - 70.0f, y + 3.0f, 30.0f, 28.0f, PANEL_HOVER, 12.0f);
        addText("-", x + width - 59.0f, y + 8.0f, 16.0f, TEXT, 20.0f);
        addRect(x + width - 34.0f, y + 3.0f, 30.0f, 28.0f, PANEL_HOVER, 12.0f);
        addText("+", x + width - 25.0f, y + 8.0f, 16.0f, TEXT, 20.0f);
        addHitTarget(x + width - 70.0f, y + 3.0f, 30.0f, 28.0f,
                "Previous " + control.label, () -> adjust(control, -1));
        addHitTarget(x + width - 34.0f, y + 3.0f, 30.0f, 28.0f,
                "Next " + control.label, () -> adjust(control, 1));
    }

    private void activate(SampleControl control) {
        SampleScene expected = scene;
        enqueuePhysicsCommand(() -> {
            if (scene == expected && !playback.isPlayingBack()) {
                control.activate();
            }
        });
        uiDirty = true;
    }

    private void adjust(SampleControl control, int direction) {
        SampleScene expected = scene;
        enqueuePhysicsCommand(() -> {
            if (scene == expected && !playback.isPlayingBack()) {
                control.adjust(direction);
            }
        });
        uiDirty = true;
    }

    private void toggle(String option) {
        b3DebugDraw draw = renderer.options();
        switch (option) {
            case "shapes":
                draw.drawShapes = !draw.drawShapes;
                break;
            case "lighting":
                renderer.setLighting(!renderer.usesLighting());
                break;
            case "joints":
                draw.drawJoints = !draw.drawJoints;
                break;
            case "contacts":
                draw.drawContacts = !draw.drawContacts;
                break;
            case "bounds":
                draw.drawBounds = !draw.drawBounds;
                break;
            case "mass":
                draw.drawMass = !draw.drawMass;
                break;
            case "sleep":
                draw.drawSleep = !draw.drawSleep;
                break;
            case "bodyNames":
                draw.drawBodyNames = !draw.drawBodyNames;
                break;
            case "normals":
                draw.drawContactNormals = !draw.drawContactNormals;
                draw.drawContacts |= draw.drawContactNormals;
                break;
            case "forces":
                draw.drawContactForces = !draw.drawContactForces;
                draw.drawContacts |= draw.drawContactForces;
                break;
            case "islands":
                draw.drawIslands = !draw.drawIslands;
                break;
            case "graph":
                draw.drawGraphColors = !draw.drawGraphColors;
                draw.drawContacts |= draw.drawGraphColors;
                break;
            case "wireframe":
                renderer.setWireframe(!renderer.isWireframe());
                break;
            case "jointExtras":
                draw.drawJointExtras = !draw.drawJointExtras;
                draw.drawJoints |= draw.drawJointExtras;
                break;
            default:
                break;
        }
        snapshotDirty = true;
        uiDirty = true;
    }

    private void changeSpeed(float delta) {
        targetHz = Math.max(15.0f, Math.min(240.0f, targetHz + delta));
        uiDirty = true;
    }

    private void changeWorkerCount(int delta) {
        int next = Math.max(1, Math.min(MAX_VIEWER_WORKERS, workerCount + delta));
        if (next == workerCount) {
            return;
        }
        if (scene == null) {
            return;
        }
        if (displayedPlayback) {
            togglePlayback();
        }
        SampleScene expected = scene;
        int previous = workerCount;
        workerCount = next;
        enqueuePhysicsCommand(() -> {
            if (scene != expected || playback.isPlayingBack()) {
                return;
            }
            taskScheduler.resize(next);
            try {
                b3World_SetWorkerCount(expected.worldId(), next);
            } catch (RuntimeException failure) {
                taskScheduler.resize(previous);
                throw failure;
            }
        });
        uiDirty = true;
    }

    private void scrollSidebar(float pixels) {
        sidebarScroll = Math.max(0.0f, Math.min(sidebarMaxScroll, sidebarScroll + pixels));
        uiDirty = true;
    }

    private void ensureSelectionVisible() {
        int controlCount = scene == null || playback.isPlayingBack() ? 0 : scene.controls().size();
        float rowY = sidebarListTop(controlCount) - LIST_ROW_HEIGHT * (sampleIndex + 1);
        float top = viewportHeight - 84.0f;
        if (rowY + sidebarScroll < 14.0f) {
            sidebarScroll = 14.0f - rowY;
        } else if (rowY + sidebarScroll > top) {
            sidebarScroll = top - rowY;
        }
        float max = Math.max(0.0f, 14.0f - sidebarLastRowY(controlCount));
        sidebarScroll = Math.max(0.0f, Math.min(max, sidebarScroll));
    }

    private float sidebarListTop(int controlCount) {
        float y = viewportHeight - 98.0f - 38.0f - 42.0f - 42.0f;
        if (playback.isPlayingBack()) {
            y -= 42.0f;
        }
        y -= 46.0f + 6.0f * 32.0f;
        if (controlCount > 0) {
            y -= 28.0f + 38.0f * controlCount;
        }
        return y - 28.0f;
    }

    private float sidebarLastRowY(int controlCount) {
        return sidebarListTop(controlCount) - LIST_ROW_HEIGHT * liveSamples.size();
    }

    private void updateTooltip() {
        if (tooltipText == null) {
            return;
        }
        Vector2f cursor = inputManager.getCursorPosition();
        HitTarget target = targetAt(cursor.x, cursor.y);
        tooltipText.setText(target == null
                ? (cursor.x < contentWidth() ? "LMB grab  MMB shoot  RMB orbit  Wheel zoom" : "")
                : target.tooltip);
    }

    private HitTarget targetAt(float x, float y) {
        if (x >= contentWidth() && y >= viewportHeight - 72.0f) {
            return null;
        }
        for (int i = hitTargets.size() - 1; i >= 0; --i) {
            if (hitTargets.get(i).contains(x, y)) {
                return hitTargets.get(i);
            }
        }
        return null;
    }

    private void addToggle(float x, float y, float width, String label, boolean enabled, Runnable action) {
        addRect(x, y, width, 27.0f, enabled ? PANEL_HOVER : PANEL_ALT, 11.0f);
        addRect(x + 8.0f, y + 7.0f, 12.0f, 12.0f, enabled ? GREEN : MUTED, 12.0f);
        addText(label, x + 28.0f, y + 7.0f, 13.5f, enabled ? TEXT : MUTED, 20.0f);
        addHitTarget(x, y, width, 27.0f, label, action);
    }

    private void addButton(float x, float y, float width, float height, String label,
            String tooltip, Runnable action, ColorRGBA accent) {
        addRect(x, y, width, height, PANEL_ALT, 11.0f);
        addRect(x, y, 3.0f, height, accent, 12.0f);
        BitmapText text = addText(label, x + 0.5f * width, y + 11.0f, 17.0f, TEXT, 20.0f);
        text.setBox(new com.jme3.font.Rectangle(-0.5f * width, 0.0f, width, height));
        text.setAlignment(BitmapFont.Align.Center);
        addHitTarget(x, y, width, height, tooltip, action);
    }

    private void addHitTarget(float x, float y, float width, float height, String tooltip,
            Runnable action) {
        hitTargets.add(new HitTarget(x, y + uiYOffset, width, height, tooltip, action));
    }

    private BitmapText addText(String value, float x, float y, float size, ColorRGBA color, float z) {
        BitmapText text = new BitmapText(font);
        text.setText(value);
        text.setSize(size);
        text.setColor(color);
        text.setLocalTranslation(x, y + size, z);
        uiParent.attachChild(text);
        return text;
    }

    private void addRect(float x, float y, float width, float height, ColorRGBA color, float z) {
        Geometry geometry = new Geometry("panel", new Quad(Math.max(0.0f, width), Math.max(0.0f, height)));
        Material material = new Material(assetManager, "Common/MatDefs/Misc/Unshaded.j3md");
        material.setColor("Color", color);
        geometry.setMaterial(material);
        geometry.setLocalTranslation(x, y, z);
        uiParent.attachChild(geometry);
    }

    private float contentWidth() {
        return Math.max(320.0f, viewportWidth - SIDEBAR_WIDTH);
    }

    private static String truncate(String value, int maxLength) {
        return value.length() <= maxLength ? value : value.substring(0, maxLength - 3) + "...";
    }

    private static ColorRGBA color(int rgb) {
        return new ColorRGBA(((rgb >>> 16) & 255) / 255.0f, ((rgb >>> 8) & 255) / 255.0f,
                (rgb & 255) / 255.0f, 1.0f);
    }

    private static final class Ray {
        final b3Pos origin;
        final b3Vec3 translation;

        Ray(b3Pos origin, b3Vec3 translation) {
            this.origin = origin;
            this.translation = translation;
        }
    }

    private static final class HitTarget {
        final float x;
        final float y;
        final float width;
        final float height;
        final String tooltip;
        final Runnable onPress;
        final Runnable onRelease;

        HitTarget(float x, float y, float width, float height, String tooltip, Runnable action) {
            this(x, y, width, height, tooltip, action, () -> {
            });
        }

        HitTarget(float x, float y, float width, float height, String tooltip,
                Runnable onPress, Runnable onRelease) {
            this.x = x;
            this.y = y;
            this.width = width;
            this.height = height;
            this.tooltip = tooltip;
            this.onPress = onPress;
            this.onRelease = onRelease;
        }

        boolean contains(float px, float py) {
            return px >= x && px <= x + width && py >= y && py <= y + height;
        }
    }
}
