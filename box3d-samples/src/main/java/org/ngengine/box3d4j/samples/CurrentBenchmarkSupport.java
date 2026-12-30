package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_IsAwake;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3CreateBakedCompoundShape;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateCompound;
import static org.ngengine.box3d4j.B3.b3CreateFilterJoint;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateRevoluteJoint;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWaveMesh;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultFilterJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultRevoluteJointDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultSurfaceMaterial;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyCompound;
import static org.ngengine.box3d4j.B3.b3DestroyJoint;
import static org.ngengine.box3d4j.B3.b3DestroyMesh;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeCubeHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RevoluteJoint_GetAngle;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.ArrayList;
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
import org.ngengine.box3d4j.b3CosSin;
import org.ngengine.box3d4j.b3FilterJointDef;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3JointId;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3RevoluteJointDef;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3SurfaceMaterial;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;

/**
 * Release-size current native mesh, spinner, sleep and compound-village benchmarks.
 */
final class CurrentBenchmarkSupport {
    enum Kind {
        MESH_DROP, SPINNER, SLEEP, VILLAGE
    }

    private CurrentBenchmarkSupport() {
    }

    static SampleScene create(Kind kind, WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(def);
        }
        State state = new State(b3CreateWorld(def), kind);
        try {
            state.create();
        } catch (RuntimeException | Error failure) {
            b3DestroyWorld(state.world);
            state.close();
            throw failure;
        }
        return new SampleScene(
                "benchmark-" + kind.name().toLowerCase(java.util.Locale.ROOT).replace('_', '-'),
                state.world, state.focus, (float dt) -> state.before(), null, List.of(), true, state::close,
                state::draw);
    }

    static SampleResult run(Kind kind, int steps) {
        try (SampleScene scene = create(kind, null)) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    private static final class State {
        final b3WorldId world;
        final Kind kind;
        b3BodyId focus = new b3BodyId();
        b3MeshData mesh;
        b3CompoundData compound;
        b3JointId spinner;
        final b3BodyId[] sleepA = new b3BodyId[10];
        final b3BodyId[] sleepB = new b3BodyId[10];
        b3Quat villageRotation;
        b3Pos[] castOrigins;
        b3Pos[] castPoints;
        b3Vec3[] castNormals;
        float[] castFractions;
        b3Vec3 castTranslation;
        int steps;

        State(b3WorldId world, Kind kind) {
            this.world = world;
            this.kind = kind;
        }

        void create() {
            if (kind == Kind.MESH_DROP) {
                meshDrop();
            } else if (kind == Kind.SPINNER) {
                spinner();
            } else if (kind == Kind.SLEEP) {
                sleep();
            } else {
                village();
            }
        }

        void meshDrop() {
            mesh = b3CreateWaveMesh(120, 120, 1, 0.5f, 0.1f, 0.2f);
            b3ShapeDef shape = b3DefaultShapeDef();
            shape.filter.categoryBits = 1;
            b3CreateMeshShape(b3CreateBody(world, b3DefaultBodyDef()), shape, mesh, b3Vec3_one);
            b3HullData box = b3MakeBoxHull(0.02f, 0.2f, 0.04f).base;
            b3BodyDef body = b3DefaultBodyDef();
            body.type = b3_dynamicBody;
            shape = b3DefaultShapeDef();
            shape.baseMaterial.rollingResistance = 0.1f;
            shape.filter.categoryBits = 2;
            shape.filter.maskBits = 1;
            SampleRandom random = new SampleRandom((int) 3963634789L);
            float spacing = 1.0f * (120 - 2 * 10) / 100;
            float offset = 0.5f * spacing * (1 - 100);
            for (int i = 0; i < 100; ++i) {
                for (int j = 0; j < 100; ++j) {
                    body.linearVelocity = random.uniform(-1, 1);
                    body.angularVelocity = random.uniform(-5, 5);
                    body.position = new b3Pos(offset + spacing * i, 5, offset + spacing * j);
                    focus = b3CreateBody(world, body);
                    b3CreateHullShape(focus, shape, box);
                }
            }
        }

        void spinner() {
            mesh = inwardCylinder();
            b3BodyId ground = b3CreateBody(world, b3DefaultBodyDef());
            b3ShapeDef shape = b3DefaultShapeDef();
            shape.baseMaterial.friction = 0.1f;
            b3CreateMeshShape(ground, shape, mesh, b3Vec3_one);
            b3BodyDef body = b3DefaultBodyDef();
            body.type = b3_dynamicBody;
            body.position = new b3Pos(0, 6, 0);
            body.enableSleep = false;
            focus = b3CreateBody(world, body);
            shape = b3DefaultShapeDef();
            shape.baseMaterial.friction = 0;
            b3CreateHullShape(focus, shape, b3MakeBoxHull(0.3f, 6.1f, 1.1f).base);
            b3RevoluteJointDef joint = b3DefaultRevoluteJointDef();
            joint.base.bodyIdA = ground;
            joint.base.bodyIdB = focus;
            joint.base.localFrameA.p = new b3Vec3(0, 6, 0);
            joint.enableMotor = true;
            joint.motorSpeed = 8;
            joint.maxMotorTorque = Float.MAX_VALUE;
            spinner = b3CreateRevoluteJoint(world, joint);
            body = b3DefaultBodyDef();
            body.type = b3_dynamicBody;
            shape = b3DefaultShapeDef();
            shape.baseMaterial.friction = 0.1f;
            shape.baseMaterial.restitution = 0.1f;
            shape.density = 0.25f;
            float spacing = 0.55f;
            float yStart = 2;
            float chord = (float) StrictMath.sqrt(12.0f * 12.0f - (12 - yStart) * (12 - yStart));
            float xLimit = chord - 2 * spacing;
            float zLimit = 1.0f - 2.0f * 0.2f;
            float x = -xLimit;
            float y = yStart;
            float z = -zLimit;
            b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.2f);
            for (int i = 0; i < 1500; ++i) {
                body.position = new b3Pos(x, y, z);
                b3CreateSphereShape(b3CreateBody(world, body), shape, sphere);
                z += spacing;
                if (z > zLimit) {
                    z = -zLimit;
                    x += spacing;
                    if (x > xLimit) {
                        x = -xLimit;
                        y += spacing;
                    }
                }
            }
        }

        b3MeshData inwardCylinder() {
            int n = 90;
            b3Vec3[] vertices = new b3Vec3[2 * n + 2];
            for (int i = 0; i < n; ++i) {
                b3CosSin cs = b3ComputeCosSin(2.0f * B3_PI * i / n);
                float x = 12 * cs.cosine;
                float y = 12 * cs.sine + 12;
                vertices[2 * i] = new b3Vec3(x, y, -1);
                vertices[2 * i + 1] = new b3Vec3(x, y, 1);
            }
            vertices[2 * n] = new b3Vec3(0, 12, -1);
            vertices[2 * n + 1] = new b3Vec3(0, 12, 1);
            int[] indices = new int[12 * n];
            int k = 0;
            for (int i = 0; i < n; ++i) {
                int j = (i + 1) % n;
                for (int v : new int[] { 2 * i, 2 * i + 1, 2 * j + 1, 2 * i, 2 * j + 1, 2 * j,
                        2 * n, 2 * i, 2 * j, 2 * n + 1, 2 * j + 1, 2 * i + 1 }) {
                    indices[k++] = v;
                }
            }
            b3MeshDef def = new b3MeshDef();
            def.vertices = vertices;
            def.vertexCount = vertices.length;
            def.indices = indices;
            def.triangleCount = 4 * n;
            def.identifyEdges = true;
            return b3CreateMesh(def, null, 0);
        }

        void sleep() {
            int baseCount = 20;
            float extent = 0.5f;
            float baseWidth = 2 * extent * baseCount;
            float pitch = baseWidth + 8 * extent;
            float span = pitch * 9;
            b3BodyDef body = b3DefaultBodyDef();
            body.position = new b3Pos(0, -1, 0);
            b3ShapeDef shape = b3DefaultShapeDef();
            b3CreateHullShape(b3CreateBody(world, body), shape,
                    b3MakeBoxHull(0.5f * span + baseWidth, 1, 4).base);
            b3HullData box = b3MakeCubeHull(extent).base;
            body = b3DefaultBodyDef();
            body.type = b3_dynamicBody;
            body.sleepThreshold = 1;
            for (int p = 0; p < 10; ++p) {
                float centerX = -0.5f * span + p * pitch - 0.5f * baseWidth;
                for (int i = 0; i < baseCount; ++i) {
                    float y = (2.0f * i + 1) * extent;
                    for (int j = i; j < baseCount; ++j) {
                        float x = (i + 1.0f) * extent + 2.0f * (j - i) * extent + centerX;
                        body.position = new b3Pos(x, y, 0);
                        b3BodyId id = b3CreateBody(world, body);
                        b3CreateHullShape(id, shape, box);
                        if (i == 0 && j == 0) {
                            sleepA[p] = id;
                        } else if (i == 1 && j == 1) {
                            sleepB[p] = id;
                        }
                        focus = id;
                    }
                }
            }
        }

        void village() {
            SampleRandom random = new SampleRandom((int) 2718281828L);
            b3HullData tile = b3MakeBoxHull(2, 0.5f, 2).base;
            b3SurfaceMaterial material = b3DefaultSurfaceMaterial();
            b3MeshData wave = b3CreateWaveMesh(8, 8, 0.5f, 0.25f, 0.25f, 0.25f);
            List<b3CompoundHullDef> hulls = new ArrayList<>();
            List<b3CompoundMeshDef> meshes = new ArrayList<>();
            List<b3CompoundCapsuleDef> capsules = new ArrayList<>();
            List<b3CompoundSphereDef> spheres = new ArrayList<>();
            for (int i = 0; i < 100; ++i) {
                for (int j = 0; j < 100; ++j) {
                    float x = -200 + (i + 0.5f) * 4;
                    float z = -200 + (j + 0.5f) * 4;
                    if (i % 16 == 8 && j % 16 == 8) {
                        b3CompoundMeshDef child = new b3CompoundMeshDef();
                        child.meshData = wave;
                        child.transform = new b3Transform(new b3Vec3(x, 0, z), b3Quat_identity);
                        child.scale = b3Vec3_one;
                        child.materials = new b3SurfaceMaterial[] { material };
                        child.materialCount = 1;
                        meshes.add(child);
                        continue;
                    }
                    b3CompoundHullDef child = new b3CompoundHullDef();
                    child.hull = tile;
                    child.transform = new b3Transform(new b3Vec3(x, -0.5f, z), b3Quat_identity);
                    child.material = material;
                    hulls.add(child);
                    int index = i * 100 + j;
                    if (index % 8 != 0) {
                        continue;
                    }
                    if (((index / 8) & 1) != 0) {
                        b3CompoundCapsuleDef cap = new b3CompoundCapsuleDef();
                        cap.capsule = new b3Capsule(new b3Vec3(x - 1, 0.25f, z), new b3Vec3(x + 1, 0.25f, z),
                                0.25f);
                        cap.material = material;
                        capsules.add(cap);
                    } else {
                        b3CompoundSphereDef sphere = new b3CompoundSphereDef();
                        sphere.sphere = new b3Sphere(new b3Vec3(x, 0.5f, z), 0.5f);
                        sphere.material = material;
                        spheres.add(sphere);
                    }
                }
            }
            b3CompoundDef cd = new b3CompoundDef();
            cd.hulls = hulls.toArray(new b3CompoundHullDef[0]);
            cd.hullCount = hulls.size();
            cd.meshes = meshes.toArray(new b3CompoundMeshDef[0]);
            cd.meshCount = meshes.size();
            cd.capsules = capsules.toArray(new b3CompoundCapsuleDef[0]);
            cd.capsuleCount = capsules.size();
            cd.spheres = spheres.toArray(new b3CompoundSphereDef[0]);
            cd.sphereCount = spheres.size();
            try {
                compound = b3CreateCompound(cd);
            } finally {
                b3DestroyMesh(wave);
            }
            villageRotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, -1.15f * B3_PI);
            b3BodyDef body = b3DefaultBodyDef();
            body.rotation = villageRotation;
            b3CreateBakedCompoundShape(b3CreateBody(world, body), b3DefaultShapeDef(), compound);
            body = b3DefaultBodyDef();
            body.type = b3_dynamicBody;
            b3ShapeDef shape = b3DefaultShapeDef();
            b3Sphere sphere = new b3Sphere(b3Vec3_zero, 0.3f);
            b3Capsule capsule = new b3Capsule(new b3Vec3(-0.3f, 0, 0), new b3Vec3(0.3f, 0, 0), 0.2f);
            b3HullData box = b3MakeCubeHull(0.3f).base;
            float spacing = 1.6f;
            float offset = 0.5f * spacing * (1 - 70);
            for (int i = 0; i < 70; ++i) {
                for (int j = 0; j < 70; ++j) {
                    int index = i * 70 + j;
                    body.position = new b3Pos(offset + spacing * i, random.range(2, 6), offset + spacing * j);
                    body.linearVelocity = b3Vec3_zero;
                    body.angularVelocity = random.uniform(-2, 2);
                    if (index % 20 == 0) {
                        body.position.y = 20;
                        body.linearVelocity = new b3Vec3(0, -80, 0);
                    }
                    focus = b3CreateBody(world, body);
                    if (index % 3 == 0) {
                        b3CreateSphereShape(focus, shape, sphere);
                    } else if (index % 3 == 1) {
                        b3CreateCapsuleShape(focus, shape, capsule);
                    } else {
                        b3CreateHullShape(focus, shape, box);
                    }
                }
            }
            castOrigins = new b3Pos[401];
            castPoints = new b3Pos[401];
            castNormals = new b3Vec3[401];
            castFractions = new float[401];
            b3CosSin tilt = b3ComputeCosSin((20.0f / 180) * B3_PI);
            castTranslation = b3RotateVector(villageRotation,
                    new b3Vec3(12 * tilt.sine, -12 * tilt.cosine, 0));
        }

        void before() {
            if (kind == Kind.SLEEP) {
                for (int i = 0; i < 10; ++i) {
                    if (!b3Body_IsAwake(sleepA[i])) {
                        b3FilterJointDef joint = b3DefaultFilterJointDef();
                        joint.base.bodyIdA = sleepA[i];
                        joint.base.bodyIdB = sleepB[i];
                        b3DestroyJoint(b3CreateFilterJoint(world, joint), true);
                        break;
                    }
                }
            } else if (kind == Kind.VILLAGE) {
                float t = (float) (steps % 600) / 599;
                float x = -200 + 2.0f * 200 * t;
                b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { b3Vec3_zero }, 1, 0.05f);
                for (int i = 0; i < 401; ++i) {
                    int index = i;
                    castOrigins[i] = new b3Pos(b3RotateVector(villageRotation, new b3Vec3(x, 10, -200 + i)));
                    castFractions[i] = 1;
                    castPoints[i] = null;
                    castNormals[i] = null;
                    b3World_CastShape(world, castOrigins[i], proxy, castTranslation, b3DefaultQueryFilter(),
                            (b3ShapeId id, b3Pos point, b3Vec3 normal, float fraction, long material,
                                    int triangle, int child, Object context) -> {
                                castFractions[index] = fraction;
                                castPoints[index] = point.copy();
                                castNormals[index] = normal.copy();
                                return fraction;
                            }, null);
                }
            }
            ++steps;
        }

        void draw(SampleOverlay.Sink sink) {
            if (kind == Kind.SPINNER) {
                sink.text(new b3Pos(0, 25, 0),
                        "Spinner angle " + b3RevoluteJoint_GetAngle(spinner), b3_colorWhite);
            }
            if (kind == Kind.VILLAGE) {
                for (int i = 0; i < 401; ++i) {
                    if (castOrigins[i] == null) {
                        continue;
                    }
                    sink.line(castOrigins[i],
                            b3OffsetPos(castOrigins[i], b3MulSV(castFractions[i], castTranslation)),
                            castPoints[i] == null ? b3_colorGray : b3_colorYellow);
                    if (castPoints[i] != null) {
                        sink.point(castPoints[i], 4, b3_colorGreen);
                        sink.line(castPoints[i], b3OffsetPos(castPoints[i], b3MulSV(0.5f, castNormals[i])),
                                b3_colorGreen);
                    }
                }
            }
        }

        void close() {
            if (mesh != null) {
                b3DestroyMesh(mesh);
            }
            if (compound != null) {
                b3DestroyCompound(compound);
            }
        }
    }
}
