package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3Quat_identity;

import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3CompoundData;
import org.ngengine.box3d4j.b3CompoundDef;
import org.ngengine.box3d4j.b3CompoundSphereDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct setup port of Compound / Spheres from {@code sample_compound.cpp}.
 */
public final class CompoundSpheres {
    private static final int COUNT = 20;

    private CompoundSpheres() {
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
        SampleRandom random = new SampleRandom(12345);
        b3Vec3 lower = new b3Vec3(-10.0f, -10.0f, -10.0f);
        b3Vec3 upper = new b3Vec3(10.0f, 10.0f, 10.0f);
        b3CompoundSphereDef[] spheres = new b3CompoundSphereDef[COUNT];
        for (int i = 0; i < COUNT; ++i) {
            spheres[i] = new b3CompoundSphereDef();
            spheres[i].sphere = new b3Sphere(random.vector(lower, upper), random.range(0.1f, 0.5f));
            spheres[i].material = b3DefaultSurfaceMaterial();
        }
        b3CompoundDef def = new b3CompoundDef();
        def.spheres = spheres;
        def.sphereCount = COUNT;
        b3CompoundData compound = b3CreateCompound(def);
        b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
        b3CreateCompoundShape(ground, b3DefaultShapeDef(), compound);
        b3DestroyCompound(compound);
        SampleOverlay overlay = SampleOverlaySupport.axes(
                new b3WorldTransform(new b3Pos(0.0f, 0.01f, 0.0f), b3Quat_identity), 1.0f);
        return new SampleScene("compound-spheres", world, ground, null, null,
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
