// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_GetPosition;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3CreateMeshShape;
import static org.ngengine.box3d4j.B3.b3CreateTransformedHullShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSub;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3BoxHull;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Wagon Sample sample from Box3D.
 */
final class WagonSample extends LiveSample {
    private static final float WAVE_LENGTH_X = 60.0f;
    private static final float WAVE_LENGTH_Z = 30.0f;
    private static final float WAVE_CELL = 0.5f;
    private static final float WAVE_AMPLITUDE = 1.2f;
    private Wagon wagon;
    private float steerInput;
    private b3HullData frontWheelHull;
    private b3HullData rearWheelHull;
    private b3MeshData waveMesh;
    private int gait = Wagon.HALT;
    private boolean brake;

    static SampleScene create(WorldDebugHooks hooks) {
        return new WagonSample(hooks).scene("wagon-sample");
    }

    private WagonSample(WorldDebugHooks hooks) {
        super(hooks);
        ground(200.0f);
        createSlopes();
        createCurb();
        createRockField();
        createLooseBoxes();
        createWaveTerrain();
        createLogs();
        createTrees();

        Wagon.WagonDef def = Wagon.getDefaultWagonDef();
        def.position = new b3Pos(0, 0.1f, 0);
        wagon = Wagon.createWagon(world, def);
        focus(wagon.chassisId);
        Wagon.WagonWheel front = wagon.wheels[0];
        Wagon.WagonWheel rear = wagon.wheels[2];
        frontWheelHull = b3CreateCylinder(2 * front.halfWidth, front.radius, -front.halfWidth, 16);
        rearWheelHull = b3CreateCylinder(2 * rear.halfWidth, rear.radius, -rear.halfWidth, 16);
        controls.add(SampleControl.choice("gait", "Gait",
                new String[] {"Back", "Halt", "Walk", "Trot", "Canter", "Gallop"},
                () -> gait, (int value) -> gait = value));
        controls.add(SampleControl.decimal("steerInput", "Steering",
                () -> steerInput, (Float value) -> steerInput = value, -1, 1, 0.1f, 2));
        controls.add(SampleControl.toggle("brake", "Brake", () -> brake, (Boolean value) -> brake = value));
    }

    private void createSlopes() {
        float degrees = B3_PI / 180.0f;
        float[] angles = {
                (float) Math.atan(0.1f), 15.0f * degrees, 25.0f * degrees, 35.0f * degrees, 45.0f * degrees};
        for (int i = 0; i < 5; ++i) {
            createSlope(angles[i], 20.0f + 14.0f * (float) i);
        }
    }

    private void createSlope(float angle, float z) {
        float rise = 4.0f;
        float run = rise / (float) Math.tan(angle);
        float halfSlope = 0.5f * (float) Math.sqrt(run * run + rise * rise);
        float halfDepth = 0.5f;
        float halfWidth = 6.0f;
        float plateau = 20.0f;
        float start = 25.0f;

        b3ShapeDef shapeDef = b3DefaultShapeDef();

        // The slab's top face runs from the ground to the plateau
        b3Vec3 up = new b3Vec3(-(float) Math.sin(angle), (float) Math.cos(angle), 0.0f);
        b3BoxHull slab = b3MakeBoxHull(halfSlope, halfDepth, halfWidth);

        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.name = "slope up";
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angle);
            b3Vec3 center = b3MulSub(new b3Vec3(start + 0.5f * run, 0.5f * rise, z), halfDepth, up);
            bodyDef.position = new b3Pos(center.x, center.y, center.z);
            b3BodyId bodyId = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyId, shapeDef, slab.base);
        }

        {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.name = "plateau";
            bodyDef.position = new b3Pos(start + run + 0.5f * plateau, 0.5f * rise, z);
            b3BodyId bodyId = b3CreateBody(world, bodyDef);
            b3BoxHull box = b3MakeBoxHull(0.5f * plateau, 0.5f * rise, halfWidth);
            b3CreateHullShape(bodyId, shapeDef, box.base);
        }

        {
            b3Vec3 downUp = new b3Vec3((float) Math.sin(angle), (float) Math.cos(angle), 0.0f);
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.name = "slope down";
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, -angle);
            b3Vec3 center =
                    b3MulSub(new b3Vec3(start + 1.5f * run + plateau, 0.5f * rise, z), halfDepth, downUp);
            bodyDef.position = new b3Pos(center.x, center.y, center.z);
            b3BodyId bodyId = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyId, shapeDef, slab.base);
        }
    }

    private void createCurb() {
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "curb";
        bodyDef.position = new b3Pos(15.0f, 0.05f, -15.0f);
        b3BodyId bodyId = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(10.0f, 0.05f, 6.0f);
        b3CreateHullShape(bodyId, shapeDef, box.base);
    }

    private void createRockField() {
        SampleRandom random = new SampleRandom(42);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        for (int i = 0; i < 80; ++i) {
            float x = random.range(-45.0f, -25.0f);
            float z = random.range(-6.0f, 6.0f);
            float size = random.range(0.06f, 0.14f);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.name = "rock";
            bodyDef.position = new b3Pos(x, 0.25f * size, z);
            b3Vec3 axis = b3Normalize(
                    new b3Vec3(random.range(-1, 1), random.range(-1, 1) + 1.5f, random.range(-1, 1)));
            bodyDef.rotation = b3MakeQuatFromAxisAngle(axis, random.range(-B3_PI, B3_PI));
            b3BodyId bodyId = b3CreateBody(world, bodyDef);

            b3BoxHull box = b3MakeBoxHull(size, 0.5f * size, 0.8f * size);
            b3CreateHullShape(bodyId, shapeDef, box.base);
        }
    }

    private void createLooseBoxes() {
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        shapeDef.density = 150.0f;
        b3BoxHull box = b3MakeBoxHull(0.4f, 0.1f, 0.4f);

        for (int i = 0; i < 4; ++i) {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.type = b3_dynamicBody;
            bodyDef.name = "crate";
            bodyDef.position = new b3Pos(8.0f + 2.5f * (float) i, 0.1f, (i & 1) != 0 ? 0.725f : -0.725f);
            b3BodyId bodyId = b3CreateBody(world, bodyDef);
            b3CreateHullShape(bodyId, shapeDef, box.base);
        }
    }

    private static float waveHeight(float u, float v) {
        float ramp = 5.0f;
        float rx = b3ClampFloat(b3MinFloat(u, WAVE_LENGTH_X - u) / ramp, 0.0f, 1.0f);
        float rz = b3ClampFloat(b3MinFloat(v, WAVE_LENGTH_Z - v) / ramp, 0.0f, 1.0f);
        float edge = rx * rx * (3.0f - 2.0f * rx) * rz * rz * (3.0f - 2.0f * rz);

        float twoPi = 2.0f * B3_PI;
        float swell = (float) Math.sin(twoPi * u / 26.0f) * (float) Math.sin(twoPi * v / 18.0f);
        float chop = (float) Math.sin(twoPi * (u / 11.0f + v / 14.0f));
        return WAVE_AMPLITUDE * edge * (0.5f + 0.3f * swell + 0.2f * chop);
    }

    private void createWaveTerrain() {
        int xCount = (int) (WAVE_LENGTH_X / WAVE_CELL);
        int zCount = (int) (WAVE_LENGTH_Z / WAVE_CELL);

        List<b3Vec3> vertices = new ArrayList<>();

        for (int ix = 0; ix <= xCount; ++ix) {
            for (int iz = 0; iz <= zCount; ++iz) {
                float u = WAVE_CELL * ix;
                float v = WAVE_CELL * iz;
                vertices.add(new b3Vec3(u, waveHeight(u, v), v));
            }
        }

        int[] indices = new int[6 * xCount * zCount];
        int cursor = 0;

        for (int ix = 0; ix < xCount; ++ix) {
            for (int iz = 0; iz < zCount; ++iz) {
                int i00 = ix * (zCount + 1) + iz;
                int i01 = i00 + 1;
                int i10 = i00 + zCount + 1;
                int i11 = i10 + 1;
                for (int v : new int[] {i00, i01, i10, i10, i01, i11}) {
                    indices[cursor++] = v;
                }
            }
        }

        b3MeshDef meshDef = new b3MeshDef();
        meshDef.vertices = vertices.toArray(new b3Vec3[0]);
        meshDef.indices = indices;
        meshDef.vertexCount = (int) vertices.size();
        meshDef.triangleCount = (int) indices.length / 3;
        meshDef.useMedianSplit = true;
        waveMesh = b3CreateMesh(meshDef, null, 0);

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.name = "waves";
        bodyDef.position = new b3Pos(-30.0f, 0.0f, -65.0f);
        b3BodyId bodyId = b3CreateBody(world, bodyDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();
        b3CreateMeshShape(bodyId, shapeDef, waveMesh, b3Vec3_one);

        // Rocks on the same body, each centered on the surface so about half of it is buried
        SampleRandom random = new SampleRandom(7);
        for (int i = 0; i < 75; ++i) {
            float u = random.range(6.0f, WAVE_LENGTH_X - 6.0f);
            float v = random.range(6.0f, WAVE_LENGTH_Z - 6.0f);
            float size = random.range(0.1f, 0.35f);

            // About a third are boulders at twice the size
            if (random.range(0.0f, 1.0f) < 0.3f) {
                size *= 2.0f;
            }
            b3Vec3 radii = new b3Vec3(size, random.range(0.5f, 0.9f) * size, random.range(0.6f, 1.0f) * size);

            b3Vec3[] points = new b3Vec3[16];
            for (int j = 0; j < 16; ++j) {
                b3Vec3 d = b3Normalize(random.uniform(-1.0f, 1.0f));
                points[j] = new b3Vec3(radii.x * d.x, radii.y * d.y, radii.z * d.z);
            }

            b3HullData hull = b3CreateHull(points, 16, 16);
            if (hull == null) {
                continue;
            }

            b3Vec3 axis = b3Normalize(random.uniform(-1.0f, 1.0f));
            b3Quat rotation = b3MakeQuatFromAxisAngle(axis, random.range(-0.4f, 0.4f));
            rotation =
                    b3MulQuat(b3MakeQuatFromAxisAngle(b3Vec3_axisY, random.range(-B3_PI, B3_PI)), rotation);
            b3Transform transform = new b3Transform(new b3Vec3(u, waveHeight(u, v), v), rotation);

            b3CreateTransformedHullShape(bodyId, shapeDef, hull, transform, b3Vec3_one);
            b3DestroyHull(hull);
        }
    }

    private void createLogs() {
        SampleRandom random = new SampleRandom(11);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        for (int i = 0; i < 10; ++i) {
            float radius = random.range(0.06f, 0.22f);
            float halfLength = random.range(1.5f, 3.0f);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.name = "log";
            bodyDef.position = new b3Pos(
                    30.0f + 3.0f * (float) i + random.range(-0.5f, 0.5f), radius, random.range(-0.8f, 0.8f));
            bodyDef.rotation = b3MakeQuatFromAxisAngle(b3Vec3_axisY, random.range(-0.35f, 0.35f));
            b3BodyId bodyId = b3CreateBody(world, bodyDef);

            b3Capsule capsule = new b3Capsule(
                    new b3Vec3(0.0f, 0.0f, -halfLength), new b3Vec3(0.0f, 0.0f, halfLength), radius);
            b3CreateCapsuleShape(bodyId, shapeDef, capsule);
        }
    }

    private void createTrees() {
        SampleRandom random = new SampleRandom(23);

        b3ShapeDef shapeDef = b3DefaultShapeDef();
        float spacing = 5.0f;
        for (int ix = 0; ix < 8; ++ix) {
            for (int iz = 0; iz < 6; ++iz) {
                float x = -38.0f + spacing * (float) ix + random.range(-1.5f, 1.5f);
                float z = 14.0f + spacing * (float) iz + random.range(-1.5f, 1.5f);
                float radius = random.range(0.15f, 0.4f);

                b3BodyDef bodyDef = b3DefaultBodyDef();
                bodyDef.name = "tree";
                bodyDef.position = new b3Pos(x, 0.0f, z);
                b3BodyId bodyId = b3CreateBody(world, bodyDef);

                b3HullData hull = b3CreateCylinder(8.0f, radius, 0.0f, 12);
                b3CreateHullShape(bodyId, shapeDef, hull);
                b3DestroyHull(hull);
            }
        }
    }

    @Override
    void before(float dt) {
        if (dt > 0) {
            Wagon.updateWagon(wagon, new Wagon.WagonInput(gait, steerInput, brake), dt);
        }
    }

    @Override
    void after(float dt) {
        if (dt > 0) {
            Wagon.updateWagonResults(wagon, dt);
        }
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        for (int i = 0; i < 4; i++) {
            sink.hull(Wagon.getWagonWheelTransform(wagon, i), i < 2 ? frontWheelHull : rearWheelHull,
                    b3_colorGray);
        }
        sink.line(Wagon.getWagonKingbolt(wagon), Wagon.getWagonTug(wagon), b3_colorOrange);
        sink.text(b3Body_GetPosition(wagon.chassisId), "Speed " + wagon.speed + " m/s", b3_colorWhite);
    }
}
