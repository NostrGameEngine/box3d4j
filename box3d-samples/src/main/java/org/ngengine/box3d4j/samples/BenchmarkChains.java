package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateSphericalJoint;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSphericalJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3Lerp;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyWind;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3SphericalJointDef;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Direct release-size port of Benchmark / Chains.
 */
public final class BenchmarkChains {
    private static final int GRID_COUNT = 25;

    private BenchmarkChains() {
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
        State state = new State(world);
        state.create();
        return new SampleScene("benchmark-chains", world, state.focus,
                (float timeStep) -> state.applyWind(), null, List.of(), true, state::close);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static final class State {
        final b3WorldId world;
        final b3ShapeId[] lastLinks = new b3ShapeId[GRID_COUNT * GRID_COUNT];
        final b3BodyId focus = new b3BodyId();
        final SampleRandom random = new SampleRandom(12345);
        b3MeshData mesh;
        b3Vec3 noise = new b3Vec3();

        State(b3WorldId world) {
            this.world = world;
        }

        void create() {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            b3BodyId ground = b3CreateBody(world, bodyDef);
            mesh = b3CreateWaveMesh(80, 80, 1.0f, 0.5f, 0.05f, 0.01f);
            b3ShapeDef shapeDef = b3DefaultShapeDef();
            b3CreateMeshShape(ground, shapeDef, mesh, b3Vec3_one);

            float linkRadius = 0.125f;
            float linkExtent = 0.25f;
            b3Capsule capsule = new b3Capsule(
                    new b3Vec3(0.0f, -linkExtent, 0.0f),
                    new b3Vec3(0.0f, linkExtent, 0.0f), linkRadius);
            bodyDef.enableSleep = false;
            b3SphericalJointDef jointDef = b3DefaultSphericalJointDef();
            jointDef.base.localFrameA = new b3Transform(
                    new b3Vec3(0.0f, -linkExtent, 0.0f), b3Quat_identity);
            jointDef.base.localFrameB = new b3Transform(
                    new b3Vec3(0.0f, linkExtent, 0.0f), b3Quat_identity);
            jointDef.enableSpring = true;
            jointDef.hertz = 1.0f;
            jointDef.dampingRatio = 0.7f;
            jointDef.enableMotor = true;
            jointDef.maxMotorTorque = 1.0f;

            int shapeIndex = 0;
            float x = -1.0f * GRID_COUNT;
            for (int row = 0; row < GRID_COUNT; ++row) {
                float z = -1.0f * GRID_COUNT;
                for (int column = 0; column < GRID_COUNT; ++column) {
                    for (int i = 0; i < 4; ++i) {
                        bodyDef.position = new b3Pos(x,
                                (1.0f - 2.0f * i) * linkExtent + 3.0f, z);
                        bodyDef.type = i == 0 ? b3_staticBody : b3_dynamicBody;
                        b3BodyId body = b3CreateBody(world, bodyDef);
                        b3ShapeId shape = b3CreateCapsuleShape(body, shapeDef, capsule);
                        if (i == 3) {
                            lastLinks[shapeIndex++] = shape;
                        }
                        if (i > 0) {
                            jointDef.base.bodyIdB = body;
                            b3CreateSphericalJoint(world, jointDef);
                        }
                        jointDef.base.bodyIdA = body;
                        copy(focus, body);
                    }
                    z += 2.0f;
                }
                x += 2.0f;
            }
        }

        void applyWind() {
            b3Vec3 baseWind = new b3Vec3(20.0f, 0.0f, 0.0f);
            float speed = b3Length(baseWind);
            b3Vec3 direction = b3Normalize(baseWind);
            b3Vec3 wind = b3MulSV(speed, b3Add(direction, noise));
            for (b3ShapeId shape : lastLinks) {
                b3Shape_ApplyWind(shape, wind, 1.0f, 1.0f, false);
            }
            b3Vec3 next = random.vector(new b3Vec3(-0.3f, -0.3f, -0.3f),
                    new b3Vec3(0.3f, 0.3f, 0.3f));
            noise = b3Lerp(noise, next, 0.05f);
        }

        void close() {
            b3DestroyMesh(mesh);
        }

        private static void copy(b3BodyId target, b3BodyId source) {
            target.index1 = source.index1;
            target.world0 = source.world0;
            target.generation = source.generation;
        }
    }
}
