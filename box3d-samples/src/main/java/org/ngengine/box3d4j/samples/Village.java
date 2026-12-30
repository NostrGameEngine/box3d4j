package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3World_OverlapShape;
import static org.ngengine.box3d4j.B3.b3_colorAliceBlue;
import static org.ngengine.box3d4j.B3.b3_colorDarkMagenta;
import static org.ngengine.box3d4j.B3.b3_colorDarkSeaGreen;
import static org.ngengine.box3d4j.B3.b3_colorLightCoral;
import static org.ngengine.box3d4j.B3.b3_colorOrchid;
import static org.ngengine.box3d4j.B3.b3_colorYellow;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3CompoundCapsuleDef;
import org.ngengine.box3d4j.b3CompoundData;
import org.ngengine.box3d4j.b3CompoundDef;
import org.ngengine.box3d4j.b3CompoundHullDef;
import org.ngengine.box3d4j.b3CompoundMeshDef;
import org.ngengine.box3d4j.b3CompoundSphereDef;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3QueryFilter;
import org.ngengine.box3d4j.b3RayResult;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct debug-build port of Compound / Village from {@code sample_compound.cpp}.
 */
public final class Village {
    private static final int GRID_COUNT = 8;
    private static final float TILE_HALF_WIDTH = 4.0f;

    private Village() {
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

        b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
        b3HullData box = b3MakeBoxHull(TILE_HALF_WIDTH,
                0.5f * TILE_HALF_WIDTH, TILE_HALF_WIDTH).base;
        b3CompoundCapsuleDef[] capsules = new b3CompoundCapsuleDef[GRID_COUNT * GRID_COUNT / 8 + 1];
        b3CompoundHullDef[] hulls = new b3CompoundHullDef[GRID_COUNT * GRID_COUNT];
        b3CompoundSphereDef[] spheres = new b3CompoundSphereDef[GRID_COUNT * GRID_COUNT / 8 + 1];
        SampleRandom random = new SampleRandom(12345);
        int capsuleIndex = 0;
        int hullIndex = 0;
        int sphereIndex = 0;
        for (int i = 0; i < GRID_COUNT; ++i) {
            float x = (2.0f * i - GRID_COUNT) * TILE_HALF_WIDTH;
            for (int j = 0; j < GRID_COUNT; ++j) {
                b3Vec3 position = new b3Vec3(x,
                        random.range(-0.25f, 0.125f) * TILE_HALF_WIDTH,
                        (2.0f * j - GRID_COUNT) * TILE_HALF_WIDTH);
                if ((i & 1) != 0 && (j & 1) != 0) {
                    b3Vec3 lower = new b3Vec3(-TILE_HALF_WIDTH, TILE_HALF_WIDTH,
                            -TILE_HALF_WIDTH);
                    b3Vec3 upper = new b3Vec3(TILE_HALF_WIDTH,
                            2.0f * TILE_HALF_WIDTH, TILE_HALF_WIDTH);
                    b3Vec3 p1 = b3Add(position, random.vector(lower, upper));
                    b3Vec3 p2 = b3Add(position, random.vector(lower, upper));
                    float radius = random.range(0.1f, 0.5f);
                    if (capsuleIndex < sphereIndex) {
                        b3CompoundCapsuleDef capsule = new b3CompoundCapsuleDef();
                        capsule.capsule = new b3Capsule(p1, p2, radius);
                        capsule.material = material;
                        capsules[capsuleIndex++] = capsule;
                    } else {
                        b3CompoundSphereDef sphere = new b3CompoundSphereDef();
                        sphere.sphere = new b3Sphere(p1, radius);
                        sphere.material = material;
                        spheres[sphereIndex++] = sphere;
                    }
                }

                b3CompoundHullDef hull = new b3CompoundHullDef();
                hull.hull = box;
                hull.transform = new b3Transform(position, b3Quat_identity);
                hull.material = material;
                hulls[hullIndex++] = hull;
            }
        }

        int meshGridCount = GRID_COUNT / 4;
        b3MeshData buildingMesh = ObjMeshLoader.createMeshData(
                "data/meshes/building.obj", 1.0f, false, false, true, true);
        b3SurfaceMaterial[] meshMaterials = new b3SurfaceMaterial[buildingMesh.materialCount];
        for (int i = 0; i < meshMaterials.length; ++i) {
            meshMaterials[i] = b3DefaultSurfaceMaterial();
            if (i == 0) {
                meshMaterials[i].friction = 0.0f;
            } else if (i == 1) {
                meshMaterials[i].restitution = 0.5f;
            }
            meshMaterials[i].userMaterialId = i + 42L;
        }
        b3CompoundMeshDef[] meshes = new b3CompoundMeshDef[meshGridCount * meshGridCount];
        float buildingSpacing = 4.0f * TILE_HALF_WIDTH;
        int meshIndex = 0;
        for (int i = 0; i < meshGridCount; ++i) {
            float x = (2.0f * i - meshGridCount) * buildingSpacing
                    + 0.5f * buildingSpacing;
            for (int j = 0; j < meshGridCount; ++j) {
                b3CompoundMeshDef mesh = new b3CompoundMeshDef();
                mesh.meshData = buildingMesh;
                mesh.transform = new b3Transform(new b3Vec3(x,
                        0.5f * TILE_HALF_WIDTH,
                        (2.0f * j - meshGridCount) * buildingSpacing
                                + 0.5f * buildingSpacing),
                        b3MakeQuatFromAxisAngle(b3Vec3_axisY,
                                random.range(-B3_PI, B3_PI)));
                mesh.scale = random.vector(new b3Vec3(0.5f, 0.5f, 0.5f),
                        new b3Vec3(2.0f, 2.0f, 2.0f));
                if ((meshIndex & 1) != 0) {
                    mesh.scale.x = -mesh.scale.x;
                }
                if ((meshIndex & 3) != 0) {
                    mesh.scale.z = -mesh.scale.z;
                }
                mesh.materials = meshMaterials;
                mesh.materialCount = meshMaterials.length;
                meshes[meshIndex++] = mesh;
            }
        }

        b3CompoundDef compoundDef = new b3CompoundDef();
        compoundDef.capsules = trim(capsules, capsuleIndex);
        compoundDef.capsuleCount = capsuleIndex;
        compoundDef.hulls = hulls;
        compoundDef.hullCount = hulls.length;
        compoundDef.meshes = meshes;
        compoundDef.meshCount = meshes.length;
        compoundDef.spheres = trim(spheres, sphereIndex);
        compoundDef.sphereCount = sphereIndex;
        b3CompoundData compound = b3CreateCompound(compoundDef);
        b3DestroyMesh(buildingMesh);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(-1.0f, -0.5f, 2.0f);
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, -1.15f * B3_PI);
        b3BodyId ground = b3CreateBody(world, bodyDef);
        b3CreateCompoundShape(ground, b3DefaultShapeDef(), compound);
        b3DestroyCompound(compound);

        SampleScene.StepHook beforeStep = (float timeStep) -> state.step(timeStep);
        List<SampleControl> controls = List.of(
                SampleControl.decimal("forward", "Move forward", () -> state.throttle.x,
                        (Float value) -> state.throttle.x = value, -1.0f, 1.0f, 0.25f, 2),
                SampleControl.decimal("right", "Move right", () -> state.throttle.y,
                        (Float value) -> state.throttle.y = value, -1.0f, 1.0f, 0.25f, 2),
                SampleControl.toggle("sprint", "Sprint", () -> state.sprint,
                        (Boolean value) -> state.sprint = value),
                SampleControl.action("jump", "Jump", () -> state.mover.jump(5.0f)));
        return new SampleScene("village", world, ground, beforeStep, null, controls,
                true, null, state::draw);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static b3CompoundCapsuleDef[] trim(b3CompoundCapsuleDef[] source, int count) {
        b3CompoundCapsuleDef[] result = new b3CompoundCapsuleDef[count];
        System.arraycopy(source, 0, result, 0, count);
        return result;
    }

    private static b3CompoundSphereDef[] trim(b3CompoundSphereDef[] source, int count) {
        b3CompoundSphereDef[] result = new b3CompoundSphereDef[count];
        System.arraycopy(source, 0, result, 0, count);
        return result;
    }

    private static final class State {
        final b3WorldId world;
        final CharacterMover mover;
        final b3Vec2 throttle = new b3Vec2();
        final float worldWidth = 2.0f * GRID_COUNT * TILE_HALF_WIDTH;
        b3Pos rayOrigin = new b3Pos(-0.45f * worldWidth, 20.0f,
                -0.45f * worldWidth);
        boolean sprint;
        b3RayResult rayResult = new b3RayResult();
        final CastResult shapeResult = new CastResult();
        b3Pos drawOrigin = rayOrigin.copy();
        boolean overlap;

        State(b3WorldId world) {
            this.world = world;
            mover = new CharacterMover(world, new b3Pos(0.0f, 10.0f, 0.0f));
        }

        void step(float timeStep) {
            mover.setSprint(sprint);
            mover.solveMove(timeStep, new b3Vec3(0.0f, 0.0f, -1.0f),
                    b3Vec3_axisX, throttle, true);
            b3Vec3 translation = new b3Vec3(10.0f, -40.0f, -5.0f);
            b3QueryFilter filter = b3DefaultQueryFilter();
            drawOrigin = rayOrigin.copy();
            rayResult = b3World_CastRayClosest(world, rayOrigin, translation, filter);

            b3Pos shapeOrigin = new b3Pos(rayOrigin.x - 1.0f, rayOrigin.y,
                    rayOrigin.z - 1.0f);
            b3ShapeProxy castProxy = new b3ShapeProxy(new b3Vec3[] { b3Vec3_zero },
                    1, 0.25f);
            shapeResult.clear();
            b3World_CastShape(world, shapeOrigin, castProxy, translation, filter,
                    (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction, long materialId,
                            int triangleIndex, int childIndex, Object context) -> {
                        shapeResult.point = point.copy();
                        shapeResult.normal = normal.copy();
                        shapeResult.fraction = fraction;
                        shapeResult.materialId = materialId;
                        shapeResult.triangleIndex = triangleIndex;
                        shapeResult.childIndex = childIndex;
                        shapeResult.hit = true;
                        return fraction;
                    }, null);

            b3Pos overlapOrigin = new b3Pos(rayOrigin.x - 1.0f, 2.0f,
                    rayOrigin.z - 1.0f);
            b3ShapeProxy overlapProxy = new b3ShapeProxy(new b3Vec3[] { b3Vec3_zero },
                    1, 0.3f);
            boolean[] found = { false };
            b3World_OverlapShape(world, overlapOrigin, overlapProxy, filter,
                    (b3ShapeId shapeId, Object context) -> {
                        found[0] = true;
                        return false;
                    }, null);
            overlap = found[0];

            if (rayOrigin.x > 0.45f * worldWidth) {
                rayOrigin.x = -0.45f * worldWidth;
                rayOrigin.z += 8.0f;
            }
            if (rayOrigin.z > 0.45f * worldWidth) {
                rayOrigin.z = -0.45f * worldWidth;
            }
            rayOrigin.x += 2.0f * timeStep;
        }

        void draw(SampleOverlay.Sink sink) {
            SampleOverlaySupport.drawAxes(sink,
                    new b3WorldTransform(new b3Pos(0.0f, 0.01f, 0.0f), b3Quat_identity), 4.0f);
            b3Vec3 translation = new b3Vec3(10.0f, -40.0f, -5.0f);
            sink.line(drawOrigin, b3OffsetPos(drawOrigin, translation), b3_colorAliceBlue);
            if (rayResult.hit) {
                sink.line(rayResult.point, b3OffsetPos(rayResult.point,
                        b3MulSV(0.5f, rayResult.normal)), b3_colorYellow);
                sink.point(rayResult.point, 8.0f, b3_colorLightCoral);
            }

            b3Pos shapeOrigin = new b3Pos(drawOrigin.x - 1.0f, drawOrigin.y,
                    drawOrigin.z - 1.0f);
            sink.line(shapeOrigin, b3OffsetPos(shapeOrigin, translation), b3_colorAliceBlue);
            if (shapeResult.hit) {
                sink.line(shapeResult.point, b3OffsetPos(shapeResult.point,
                        b3MulSV(0.5f, shapeResult.normal)), b3_colorYellow);
                sink.point(shapeResult.point, 8.0f, b3_colorLightCoral);
                b3Pos position = b3OffsetPos(shapeOrigin,
                        b3MulSV(shapeResult.fraction, translation));
                sink.sphere(new b3WorldTransform(position, b3Quat_identity),
                        new b3Sphere(new b3Vec3(), 0.25f), b3_colorOrchid);
            }

            b3Pos overlapOrigin = new b3Pos(drawOrigin.x - 1.0f, 2.0f,
                    drawOrigin.z - 1.0f);
            sink.sphere(new b3WorldTransform(overlapOrigin, b3Quat_identity),
                    new b3Sphere(new b3Vec3(), 0.3f),
                    overlap ? b3_colorDarkMagenta : b3_colorDarkSeaGreen);
        }
    }

    private static final class CastResult {
        b3Pos point = new b3Pos();
        b3Vec3 normal = new b3Vec3();
        float fraction = 1.0f;
        long materialId;
        int triangleIndex;
        int childIndex;
        boolean hit;

        void clear() {
            point = new b3Pos();
            normal = new b3Vec3();
            fraction = 1.0f;
            materialId = 0L;
            triangleIndex = 0;
            childIndex = 0;
            hit = false;
        }
    }
}
