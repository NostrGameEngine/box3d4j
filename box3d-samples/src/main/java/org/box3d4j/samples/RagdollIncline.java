package org.box3d4j.samples;

import org.box3d4j.*;

import java.util.List;

import static org.box3d4j.B3.*;

/** Direct timed-motor port of Ragdoll / Incline. */
public final class RagdollIncline {
    private RagdollIncline() { }

    public static SampleScene createScene() { return createScene(null); }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (hooks != null) hooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        b3MeshData mesh = b3CreateGridMesh(4, 4, 2.0f, 1, true);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(-10.0f, 2.0f, 0.0f);
        bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, -0.2f * B3_PI);
        b3BodyId slope = b3CreateBody(world, bodyDef);
        b3CreateMeshShape(slope, shapeDef, mesh, b3Vec3_one);
        bodyDef = b3DefaultBodyDef();
        b3BodyId floor = b3CreateBody(world, bodyDef);
        b3CreateMeshShape(floor, shapeDef, mesh, new b3Vec3(4.0f, 4.0f, 4.0f));

        Human human = new Human();
        human.create(world, new b3Pos(-12.0f, 6.0f, 0.0f),
            10.0f, 2.0f, 0.7f, 1, null, false);
        float[] time = {0.0f};
        boolean[] motorized = {true};
        SampleScene.StepHook beforeStep = timeStep -> {
            if (time[0] > 2.0f && motorized[0]) {
                human.setJointFrictionTorque(0.5f);
                human.setJointSpringHertz(0.5f);
                motorized[0] = false;
            }
            time[0] += timeStep;
        };
        return new SampleScene("ragdoll-incline", world, human.pelvis(),
            beforeStep, null, List.of(), true, () -> b3DestroyMesh(mesh));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }
}
