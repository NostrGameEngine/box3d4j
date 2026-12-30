// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3CollideMeshAndHull;
import static org.ngengine.box3d4j.B3.b3CollideMeshAndSphere;
import static org.ngengine.box3d4j.B3.b3CreateMesh;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetMeshTriangle;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_one;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorDodgerBlue;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorWhite;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.function.Supplier;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Manifold;
import org.ngengine.box3d4j.b3Mesh;
import org.ngengine.box3d4j.b3MeshData;
import org.ngengine.box3d4j.b3MeshDef;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec2;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Mesh contact queries for the original box and sphere edge cases.
 */
final class GhostManifold extends LiveSample {
    private static final float INCH = 0.0254f;
    private static final class Preset {
        final String name;
        final Supplier<b3MeshData> build;
        final b3Vec3 size;
        final b3Vec3 position;
        final b3Vec3 degrees;
        final boolean speculative;
        Preset(String name, Supplier<b3MeshData> build, b3Vec3 size, b3Vec3 position, b3Vec3 degrees,
                boolean speculative) {
            this.name = name;
            this.build = build;
            this.size = size;
            this.position = position;
            this.degrees = degrees;
            this.speculative = speculative;
        }
    }

    private static final Preset[] HULL = {
            new Preset("Flat edge, side face", GhostManifold::buildGhostFlat, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(-0.495f, 0.49f, 0.0f), new b3Vec3(0.0f, 0.0f, 0.0f), true),
            new Preset("Flat edge, corner", GhostManifold::buildGhostFlat, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(-0.708f, 0.499f, 0.0f), new b3Vec3(0.0f, 45.0f, 0.0f), true),
            new Preset("Flat vertex", GhostManifold::buildGhostFan, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(-0.71f, 0.499f, 0.0f), new b3Vec3(0.0f, 45.0f, 0.0f), true),
            new Preset("Convex edge", GhostManifold::buildGhostCrest, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(0.57f, 0.959f, 0.0f), new b3Vec3(0.0f, 0.0f, -8.0f), true),
            new Preset("Concave edge", GhostManifold::buildGhostValley, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(-0.3f, 0.64f, 0.0f), new b3Vec3(0.0f, 0.0f, -20.0f), true),
            new Preset("Concave edge, deep", GhostManifold::buildGhostValley, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(-0.314f, 0.61f, 0.0f), new b3Vec3(0.0f, 0.0f, -18.0f), true),
            new Preset("Ridge, deep", GhostManifold::buildGhostRidge, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(-0.564f, 0.579f, -0.016f), new b3Vec3(-32.0f, -20.0f, 8.0f), true),
            new Preset("T-junction", GhostManifold::buildGhostTJunction, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(-0.708f, 0.499f, 0.3f), new b3Vec3(0.0f, 45.0f, 0.0f), true),
            new Preset("Open boundary", GhostManifold::buildGhostStrip, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(-0.25f, 0.49f, 0.019f), new b3Vec3(0.0f, 5.0f, 0.0f), true),
            new Preset("Chamfer", GhostManifold::buildGhostChamfer,
                    new b3Vec3(16.0f * INCH, 36.0f * INCH, 16.0f * INCH),
                    new b3Vec3(4.0f * INCH, 36.0f * INCH - 0.073f * INCH, 3.0f * INCH),
                    new b3Vec3(0.0f, 0.0f, 0.0f), false),
            new Preset("Chamfer extended", GhostManifold::buildGhostChamferExtended,
                    new b3Vec3(16.0f * INCH, 36.0f * INCH, 16.0f * INCH),
                    new b3Vec3(4.0f * INCH, 36.0f * INCH - 0.073f * INCH, 3.0f * INCH),
                    new b3Vec3(0.0f, 0.0f, 0.0f), false),
            new Preset("Rail edge", GhostManifold::buildGhostRail, new b3Vec3(0.4f, 0.2f, 0.4f),
                    new b3Vec3(0.1f, 0.77f, -0.15f), new b3Vec3(-15.0f, 0.0f, 60.0f), true),
            new Preset("Saddle ridge", GhostManifold::buildGhostSaddleRidge, new b3Vec3(0.46f, 0.1f, 0.5f),
                    new b3Vec3(-0.44f, 0.096f, 0.0f), new b3Vec3(0.0f, 0.0f, 0.0f), true),
            new Preset("Open boundary, snapped neighbors", GhostManifold::buildGhostStrip,
                    new b3Vec3(0.145f, 0.225f, 0.155f), new b3Vec3(-0.071f, 0.26f, 0.023f),
                    new b3Vec3(5.0f, -23.0f, 44.0f), true),
            new Preset("Open boundary, rolled", GhostManifold::buildGhostStrip, new b3Vec3(0.2f, 0.1f, 0.2f),
                    new b3Vec3(0.0f, 0.184f, 0.25f), new b3Vec3(-15.0f, 0.0f, 40.0f), true),
            new Preset("Rail end", GhostManifold::buildGhostRail, new b3Vec3(0.2f, 0.2f, 0.2f),
                    new b3Vec3(0.527f, 0.3f, 0.0f), new b3Vec3(0.0f, 0.0f, -30.0f), true),
            new Preset("Wave, resting cull", GhostManifold::buildGhostWave, new b3Vec3(0.35f, 0.17f, 0.15f),
                    new b3Vec3(0.532f, 0.198f, -1.175f), new b3Vec3(-3.0f, 77.0f, -6.0f), true),
    };
    private static final Preset[] SPHERE = {
            new Preset("Flat edge", GhostManifold::buildGhostFlat, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(0.0f, 0.499f, 0.0f), new b3Vec3(0.0f, 0.0f, 0.0f), true),
            new Preset("Flat vertex", GhostManifold::buildGhostFan, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(0.0f, 0.499f, 0.0f), new b3Vec3(0.0f, 0.0f, 0.0f), true),
            new Preset("Convex edge", GhostManifold::buildGhostCrest, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(0.1774f, 1.005f, 0.0f), new b3Vec3(0.0f, 0.0f, 0.0f), true),
            new Preset("Concave edge", GhostManifold::buildGhostRamp, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(0.1f, 0.499f, 0.0f), new b3Vec3(0.0f, 0.0f, 0.0f), true),
            new Preset("Saddle vertex", GhostManifold::buildGhostSaddle, new b3Vec3(0.5f, 0.5f, 0.5f),
                    new b3Vec3(0.0f, 1.4363f, 0.0f), new b3Vec3(0.0f, 0.0f, 0.0f), true),
    };

    private final Preset[] presets;
    private final b3Manifold[] contacts = new b3Manifold[32];
    private int index;
    private boolean filter = true;
    private boolean speculative;
    private b3Mesh mesh;
    private b3HullData hull;
    private b3Sphere sphere;
    private float x;
    private float y;
    private float z;
    private float pitch;
    private float yaw;
    private float roll;

    static SampleScene hull(WorldDebugHooks hooks) {
        return new GhostManifold(hooks, HULL).preview("hull-ghost-manifold", 3);
    }

    static SampleScene sphere(WorldDebugHooks hooks) {
        return new GhostManifold(hooks, SPHERE).preview("sphere-ghost-manifold", 3);
    }

    private GhostManifold(WorldDebugHooks hooks, Preset[] presets) {
        super(hooks);
        this.presets = presets;
        String[] labels = Arrays.stream(presets).map((Preset preset) -> preset.name).toArray(String[] ::new);
        controls.add(SampleControl.choice("preset", "Preset", labels, () -> index, (int value) -> {
            index = value;
            load();
        }));
        load();
        controls.add(SampleControl.toggle(
                "filter", "Handle ghosts", () -> filter, (Boolean value) -> filter = value));
        controls.add(SampleControl.toggle(
                "speculative", "Speculative", () -> speculative, (Boolean value) -> speculative = value));
        controls.add(SampleControl.action("reset", "Reset pose", this::reset));
        controls.add(SampleControl.decimal("x", "X", () -> x, (Float value) -> x = value, -3, 3, 0.001f, 3));
        controls.add(SampleControl.decimal("y", "Y", () -> y, (Float value) -> y = value, -3, 3, 0.001f, 3));
        controls.add(SampleControl.decimal("z", "Z", () -> z, (Float value) -> z = value, -3, 3, 0.001f, 3));
        if (presets == HULL) {
            controls.add(SampleControl.decimal(
                    "pitch", "Pitch", () -> pitch, (Float value) -> pitch = value, -180, 180, 1, 0));
            controls.add(SampleControl.decimal(
                    "yaw", "Yaw", () -> yaw, (Float value) -> yaw = value, -180, 180, 1, 0));
            controls.add(SampleControl.decimal(
                    "roll", "Roll", () -> roll, (Float value) -> roll = value, -180, 180, 1, 0));
        }
    }

    private void load() {
        Preset p = presets[index];
        mesh = new b3Mesh(p.build.get(), b3Vec3_one);
        if (presets == HULL) {
            hull = b3MakeBoxHull(p.size.x, p.size.y, p.size.z).base;
        } else {
            sphere = new b3Sphere(b3Vec3_zero, p.size.x);
        }
        speculative = p.speculative;
        reset();
    }

    private void reset() {
        Preset p = presets[index];
        x = p.position.x;
        y = p.position.y;
        z = p.position.z;
        pitch = p.degrees.x;
        yaw = p.degrees.y;
        roll = p.degrees.z;
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        float radians = B3_PI / 180;
        b3Quat q = b3MulQuat(b3MakeQuatFromAxisAngle(b3Vec3_axisY, yaw * radians),
                b3MulQuat(b3MakeQuatFromAxisAngle(b3Vec3_axisX, pitch * radians),
                        b3MakeQuatFromAxisAngle(b3Vec3_axisZ, roll * radians)));
        b3Transform pose = new b3Transform(new b3Vec3(x, y, z), q);
        b3WorldTransform transform = new b3WorldTransform(new b3Pos(x, y, z), q);
        for (int i = 0; i < mesh.data.triangleCount; i++) {
            sink.triangle(b3WorldTransform_identity, b3GetMeshTriangle(mesh, i), b3_colorGray);
        }
        int count;
        if (hull != null) {
            sink.hull(transform, hull, b3_colorDodgerBlue);
            count = b3CollideMeshAndHull(contacts, contacts.length, mesh, hull, pose, speculative, filter);
        } else {
            sink.sphere(transform, sphere, b3_colorDodgerBlue);
            count = b3CollideMeshAndSphere(
                    contacts, contacts.length, mesh, sphere, pose, speculative, filter);
        }
        int points = 0;
        for (int i = 0; i < count; i++) {
            b3Manifold contact = contacts[i];
            for (int j = 0; j < contact.pointCount; j++) {
                b3Vec3 p = contact.points[j].anchorA;
                int color = contact.points[j].separation > 0 ? b3_colorOrange : b3_colorGreen;
                sink.point(new b3Pos(p), 5, color);
                sink.line(new b3Pos(p), new b3Pos(b3MulAdd(p, 0.3f, contact.normal)), color);
                points++;
            }
        }
        sink.text(new b3Pos(0, 2, 0), count + " manifolds, " + points + " points", b3_colorWhite);
    }

    private static b3MeshData buildGhostWave() {
        return GhostOracle.createOracleMesh(7);
    }

    private static final class Surface {
        final List<b3Vec3> vertices = new ArrayList<>();
        final List<Integer> indices = new ArrayList<>();
        void triangle(int a, int b, int c) {
            triangle(a, b, c, b3Vec3_axisY);
        }
        void triangle(int a, int b, int c, b3Vec3 facing) {
            b3Vec3 va = vertices.get(a);
            b3Vec3 normal = b3Cross(b3Sub(vertices.get(b), va), b3Sub(vertices.get(c), va));
            boolean flip = b3Dot(normal, facing) < 0;
            indices.add(a);
            indices.add(flip ? c : b);
            indices.add(flip ? b : c);
        }
        b3MeshData build() {
            b3MeshDef def = new b3MeshDef();
            def.vertices = vertices.toArray(new b3Vec3[0]);
            def.vertexCount = def.vertices.length;
            def.indices = indices.stream().mapToInt(Integer::intValue).toArray();
            def.triangleCount = def.indices.length / 3;
            def.identifyEdges = true;
            def.weldVertices = true;
            def.weldTolerance = 0.001f;
            return b3CreateMesh(def, null, 0);
        }
    }

    private static b3MeshData buildGhostFold(float crestHeight, float sideHeight) {
        float w = 2.0f;
        float l = 2.0f;
        Surface mesh = new Surface();
        b3Vec3[] points = {new b3Vec3(0.0f, crestHeight, -w), new b3Vec3(0.0f, crestHeight, w),
                new b3Vec3(-l, sideHeight, 0.0f), new b3Vec3(l, sideHeight, 0.0f)};
        Collections.addAll(mesh.vertices, points);
        mesh.triangle(0, 1, 2);
        mesh.triangle(1, 0, 3);
        return mesh.build();
    }

    private static b3MeshData buildGhostFlat() {
        return buildGhostFold(0.0f, 0.0f);
    }

    private static b3MeshData buildGhostCrest() {
        return buildGhostFold(2.0f * (float) Math.tan(15.0f * B3_PI / 180.0f), 0.0f);
    }

    private static b3MeshData buildGhostValley() {
        return buildGhostFold(0.0f, 2.0f * (float) Math.tan(15.0f * B3_PI / 180.0f));
    }

    private static b3MeshData buildGhostFan() {
        Surface mesh = new Surface();
        mesh.vertices.add(b3Vec3_zero);
        for (int i = 0; i < 6; ++i) {
            float angle = (i + 0.5f) * B3_PI / 3.0f;
            mesh.vertices.add(
                    new b3Vec3(2.0f * (float) Math.cos(angle), 0.0f, 2.0f * (float) Math.sin(angle)));
        }

        for (int i = 0; i < 6; ++i) {
            mesh.triangle(0, 1 + i, 1 + (i + 1) % 6);
        }
        return mesh.build();
    }

    private static b3MeshData buildGhostTJunction() {
        Surface mesh = new Surface();
        b3Vec3[] points = {new b3Vec3(0.0f, 0.0f, -2.0f), new b3Vec3(0.0f, 0.0f, 2.0f),
                new b3Vec3(-2.0f, 0.0f, 0.0f), new b3Vec3(2.0f, 0.0f, 0.0f), b3Vec3_zero};
        Collections.addAll(mesh.vertices, points);
        mesh.triangle(0, 1, 2);
        mesh.triangle(4, 1, 3);
        mesh.triangle(0, 4, 3);
        return mesh.build();
    }

    private static b3MeshData buildGhostRidge() {
        Surface mesh = new Surface();
        b3Vec2[] profile = {new b3Vec2(-1.5f, -1.5f), new b3Vec2(0.0f, 0.0f), new b3Vec2(1.5f, -1.5f)};
        b3Vec3[] facings = {new b3Vec3(-1.0f, 1.0f, 0.0f), new b3Vec3(1.0f, 1.0f, 0.0f)};
        for (int k = 0; k < 3; ++k) {
            for (int i = 0; i < 3; ++i) {
                mesh.vertices.add(new b3Vec3(profile[i].x, profile[i].y, -1.0f + k));
            }
        }

        for (int k = 0; k < 2; ++k) {
            for (int i = 0; i < 2; ++i) {
                int a = 3 * k + i;
                int b = a + 1;
                int c = a + 4;
                int d = a + 3;
                mesh.triangle(a, b, c, facings[i]);
                mesh.triangle(a, c, d, facings[i]);
            }
        }
        return mesh.build();
    }

    private static b3MeshData buildGhostStrip() {
        Surface mesh = new Surface();
        for (int row = 0; row < 5; ++row) {
            for (int column = 0; column < 3; ++column) {
                mesh.vertices.add(new b3Vec3(0.5f * column, 0.0f, -1.0f + 0.5f * row));
            }
        }

        for (int row = 0; row < 4; ++row) {
            for (int column = 0; column < 2; ++column) {
                int a = 3 * row + column;
                int b = a + 1;
                int c = a + 4;
                int d = a + 3;
                if (((row + column) & 1) != 0) {
                    mesh.triangle(a, d, b);
                    mesh.triangle(d, c, b);
                } else {
                    mesh.triangle(a, d, c);
                    mesh.triangle(c, b, a);
                }
            }
        }
        return mesh.build();
    }

    private static b3MeshData buildChamferBeam(float sideDepth) {
        float inch = 0.0254f;
        boolean hasSide = sideDepth > 0.0f;
        int rowSize = hasSide ? 4 : 3;
        Surface mesh = new Surface();
        for (int k = 0; k <= 4; ++k) {
            float z = 4.0f * (-16.0f + 8.0f * k) * inch;
            mesh.vertices.add(new b3Vec3(-1.5f * inch, -1.0f * inch, z));
            mesh.vertices.add(new b3Vec3(0.0f, 0.0f, z));
            mesh.vertices.add(new b3Vec3(48.0f * inch, 0.0f, z));
            if (hasSide) {
                mesh.vertices.add(new b3Vec3(-1.5f * inch, (-1.0f - sideDepth) * inch, z));
            }
        }

        for (int k = 0; k < 4; ++k) {
            int low0 = rowSize * k;
            int top0 = low0 + 1;
            int far0 = low0 + 2;
            int low1 = low0 + rowSize;
            int top1 = top0 + rowSize;
            int far1 = far0 + rowSize;
            mesh.triangle(low0, low1, top1);
            mesh.triangle(low0, top1, top0);
            mesh.triangle(top0, top1, far1);
            mesh.triangle(top0, far1, far0);

            if (hasSide) {
                int side0 = low0 + 3;
                int side1 = low1 + 3;
                b3Vec3 facing = new b3Vec3(-1.0f, 0.0f, 0.0f);
                mesh.triangle(side0, side1, low1, facing);
                mesh.triangle(side0, low1, low0, facing);
            }
        }
        return mesh.build();
    }

    private static b3MeshData buildGhostChamfer() {
        return buildChamferBeam(0.0f);
    }

    private static b3MeshData buildGhostChamferExtended() {
        return buildChamferBeam(6.0f);
    }

    private static b3MeshData buildGhostRail() {
        Surface mesh = new Surface();
        b3Vec2[] section = {new b3Vec2(0.0f, 0.175f), new b3Vec2(0.0f, 0.35f), new b3Vec2(0.08f, 0.35f)};
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                mesh.vertices.add(new b3Vec3(-0.25f + 0.25f * column, section[row].y, section[row].x));
            }
        }

        b3Vec3[] facings = {new b3Vec3(0.0f, 0.0f, -1.0f), b3Vec3_axisY};
        for (int row = 0; row < 2; ++row) {
            for (int column = 0; column < 2; ++column) {
                int a = 3 * row + column;
                int b = a + 1;
                int c = a + 4;
                int d = a + 3;
                if (((row + column) & 1) != 0) {
                    mesh.triangle(a, d, b, facings[row]);
                    mesh.triangle(d, c, b, facings[row]);
                } else {
                    mesh.triangle(a, d, c, facings[row]);
                    mesh.triangle(c, b, a, facings[row]);
                }
            }
        }
        return mesh.build();
    }

    private static b3MeshData buildGhostSaddleRidge() {
        Surface mesh = new Surface();
        float[] xs = {-2.0f, 0.0f, 1.0f};
        float[] crests = {-0.004f, 0.0f, 0.3f};
        float[] sides = {-0.7f, -0.7f, -0.4f};
        for (int i = 0; i < 3; ++i) {
            mesh.vertices.add(new b3Vec3(xs[i], sides[i], -1.0f));
            mesh.vertices.add(new b3Vec3(xs[i], crests[i], 0.0f));
            mesh.vertices.add(new b3Vec3(xs[i], sides[i], 1.0f));
        }

        for (int i = 0; i < 2; ++i) {
            for (int k = 0; k < 2; ++k) {
                int a = 3 * i + k;
                int b = a + 1;
                int c = a + 3;
                int d = a + 4;
                mesh.triangle(a, b, c);
                mesh.triangle(c, b, d);
            }
        }
        return mesh.build();
    }

    private static b3MeshData buildGhostRamp() {
        Surface mesh = new Surface();
        b3Vec3[] points = {new b3Vec3(0.0f, 0.0f, -2.0f), new b3Vec3(0.0f, 0.0f, 2.0f),
                new b3Vec3(-2.0f, 2.0f * (float) Math.tan(10.0f * B3_PI / 180.0f), 0.0f),
                new b3Vec3(2.0f, 0.0f, 0.0f)};
        Collections.addAll(mesh.vertices, points);
        mesh.triangle(0, 1, 2);
        mesh.triangle(1, 0, 3);
        return mesh.build();
    }

    private static b3MeshData buildGhostSaddle() {
        float radius = 1.5f;
        float toRadians = B3_PI / 180.0f;
        float hubHeight = radius * (float) Math.tan(32.0f * toRadians);

        Surface mesh = new Surface();
        mesh.vertices.add(new b3Vec3(0.0f, hubHeight, 0.0f));
        for (int i = 0; i < 6; ++i) {
            float angle = i * B3_PI / 3.0f;
            float drop = (i & 1) != 0 ? 32.0f : 8.0f;
            mesh.vertices.add(new b3Vec3(radius * (float) Math.cos(angle),
                    hubHeight - radius * (float) Math.tan(drop * toRadians),
                    radius * (float) Math.sin(angle)));
        }

        for (int i = 0; i < 6; ++i) {
            mesh.triangle(0, 1 + i, 1 + (i + 1) % 6);
        }
        return mesh.build();
    }
}
