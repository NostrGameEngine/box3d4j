// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_MAX_HULL_VERTICES;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3Body_ApplyAngularImpulse;
import static org.ngengine.box3d4j.B3.b3Body_GetShapes;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateRock;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeOffsetBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3Shape_ApplyBuoyancy;
import static org.ngengine.box3d4j.B3.b3Sin;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3_colorDodgerBlue;
import static org.ngengine.box3d4j.B3.b3_dynamicBody;
import static org.ngengine.box3d4j.B3.b3_staticBody;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;

/**
 * Pool, ragdoll and tilting water benchmark from Box3D's buoyancy samples.
 */
final class WaterSample extends LiveSample {
    private final List<b3ShapeId> shapes = new ArrayList<>();
    private final List<Human> humans = new ArrayList<>();
    private final boolean benchmark;
    private final float width;
    private final b3HullData[] rocks;
    private final b3HullData cylinder;
    private final b3HullData boat;
    private int state = 12345;
    private int frame;
    private int bodyCount;
    private float level = 3;
    private float density = 2;
    private float current;
    private float linearDrag = 4;
    private float angularDrag = 4;
    private float spin = 10;
    private boolean wake = true;
    private b3Vec3 normal = b3Vec3_axisY;

    static SampleScene shapes(WorldDebugHooks hooks) {
        return new WaterSample(hooks, false, false).scene("buoyancy");
    }

    static SampleScene ragdolls(WorldDebugHooks hooks) {
        return new WaterSample(hooks, true, false).scene("ragdoll-buoyancy");
    }

    static SampleScene benchmark(WorldDebugHooks hooks) {
        return new WaterSample(hooks, false, true).scene("benchmark-buoyancy");
    }

    private WaterSample(WorldDebugHooks hooks, boolean ragdolls, boolean benchmark) {
        super(hooks);
        this.benchmark = benchmark;
        width = benchmark ? 30 : ragdolls ? 12 : 10;
        float height = benchmark ? 8 : 4;
        b3BodyId pool = body(b3_staticBody, new b3Pos());
        float outer = width + 0.25f;
        addBox(pool, outer, 0.25f, outer, new b3Vec3(0, -0.25f, 0));
        for (int side : new int[] {-1, 1}) {
            addBox(pool, 0.25f, height / 2, outer, new b3Vec3(side * outer, height / 2, 0));
            addBox(pool, outer, height / 2, 0.25f, new b3Vec3(0, height / 2, side * outer));
        }
        if (!benchmark) {
            controls.add(SampleControl.decimal("level", "Level", () -> level, (Float v) -> {
                level = v;
                wake = true;
            }, 0, 3, 0.1f, 1));
            controls.add(SampleControl.decimal("density", "Density", () -> density, (Float v) -> {
                density = v;
                wake = true;
            }, 0, ragdolls ? 2000 : 5, ragdolls ? 50 : 0.1f, 1));
            controls.add(SampleControl.decimal("current", "Current", () -> current, (Float v) -> {
                current = v;
                wake = true;
            }, -5, 5, 0.1f, 1));
            controls.add(SampleControl.decimal(
                    "drag", "Linear drag", () -> linearDrag, (Float v) -> linearDrag = v, 0, 5, 0.1f, 1));
            controls.add(SampleControl.decimal("angular", "Angular drag",
                    () -> angularDrag, (Float v) -> angularDrag = v, 0, 5, 0.1f, 1));
        }
        if (ragdolls) {
            rocks = new b3HullData[0];
            cylinder = null;
            boat = null;
            density = 1200;
            controls.add(SampleControl.decimal("spin", "Spin", () -> spin, (Float v) -> spin = v, 0, 50, 1));
            controls.add(SampleControl.action("reset", "Reset", this::spawnHumans));
            spawnHumans();
        } else {
            float size = benchmark ? 0.25f : 0.5f;
            cylinder = b3CreateCylinder(2 * size, size, -size, 16);
            rocks = new b3HullData[benchmark ? 4 : 3];
            for (int i = 0; i < rocks.length; i++) {
                rocks[i] = b3CreateRock(benchmark ? 0.25f + 0.05f * i : 0.4f + 0.1f * i);
            }
            if (benchmark) {
                level = 5;
                boat = null;
                for (int i = 0; i < 4000; i++) {
                    spawn(i);
                }
            } else {
                b3Vec3[] points = {
                        new b3Vec3(-1.2f, 0.3f, -0.6f),
                        new b3Vec3(-1.2f, 0.3f, 0.6f),
                        new b3Vec3(1.0f, 0.3f, -0.6f),
                        new b3Vec3(1.0f, 0.3f, 0.6f),
                        new b3Vec3(1.7f, 0.35f, 0.0f),
                        new b3Vec3(-1.1f, -0.1f, -0.4f),
                        new b3Vec3(-1.1f, -0.1f, 0.4f),
                        new b3Vec3(0.8f, -0.1f, -0.35f),
                        new b3Vec3(0.8f, -0.1f, 0.35f),
                        new b3Vec3(-1.0f, -0.3f, 0.0f),
                        new b3Vec3(0.7f, -0.3f, 0.0f),
                };
                boat = b3CreateHull(points, points.length, B3_MAX_HULL_VERTICES);
                controls.add(SampleControl.action("drop", "Drop", this::drop));
                drop();
            }
        }
    }

    private static void addBox(b3BodyId id, float x, float y, float z, b3Vec3 p) {
        b3CreateHullShape(id, b3DefaultShapeDef(), b3MakeOffsetBoxHull(x, y, z, p).base);
    }

    private void spawnHumans() {
        for (Human h : humans) {
            h.destroy();
        }
        shapes.clear();
        humans.clear();
        for (int i = 0; i < 36; i++) {
            Human human = new Human();
            b3Pos p = new b3Pos(-10 + 4 * (i / 6) + random.range(-1, 1), level + random.range(1, 4),
                    -10 + 4 * (i % 6) + random.range(-1, 1));
            human.create(world, p, 5, 1, 0.7f, i + 1, null, false);
            humans.add(human);
            b3Body_ApplyAngularImpulse(human.bones[1].bodyId, random.uniform(-spin, spin), true);
            for (Human.Bone bone : human.bones) {
                collect(bone.bodyId);
            }
        }
        focus(humans.get(0).pelvis());
        wake = true;
    }

    private void collect(b3BodyId body) {
        b3ShapeId[] ids = new b3ShapeId[4];
        int count = b3Body_GetShapes(body, ids, ids.length);
        for (int i = 0; i < count; i++) {
            shapes.add(ids[i]);
        }
    }

    private void drop() {
        for (int i = 0; i < 30 && bodyCount < 300; i++) {
            spawn(bodyCount);
        }
    }

    private float range(float lo, float hi) {
        if (!benchmark) {
            return random.range(lo, hi);
        }
        state = 1664525 * state + 1013904223;
        return lo + (hi - lo) * ((state >>> 8) * (1.0f / 16777216.0f));
    }

    private void spawn(int index) {
        b3BodyDef def = b3DefaultBodyDef();
        def.type = b3_dynamicBody;
        if (benchmark) {
            float spacing = 0.95f * 2 * width / 20;
            float start = -9.5f * spacing;
            def.position = new b3Pos(start + (index / 20 % 20) * spacing, 8 + index / 400 * spacing,
                    start + index % 20 * spacing);
        } else {
            def.position = new b3Pos(range(-8, 8), range(6, 9), range(-8, 8));
        }
        b3Vec3 axis = new b3Vec3(range(-1, 1), range(-1, 1) + 0.01f, range(-1, 1));
        def.rotation = b3MakeQuatFromAxisAngle(b3Normalize(axis), range(-B3_PI, B3_PI));
        b3BodyId id = b3CreateBody(world, def);
        if (bodyCount++ == 0) {
            focus(id);
        }
        b3ShapeDef shape = b3DefaultShapeDef();
        float[] densities = {0.5f, 1, 1.5f, 3};
        shape.density = densities[benchmark ? (int) range(0, 3.999f) : random.intRange(0, 3)];
        int type = benchmark ? 0 : random.intRange(0, 5);
        float scale = benchmark ? range(0.2f, 0.35f) : range(0.25f, 0.5f);
        if (benchmark) {
            type = (int) range(0, 4.999f);
        }
        switch (type) {
            case 0:
                b3CreateSphereShape(id, shape, new b3Sphere(b3Vec3_zero, scale));
                break;
            case 1:
                b3CreateCapsuleShape(id, shape,
                        new b3Capsule(new b3Vec3(-scale, 0, 0), new b3Vec3(scale, 0, 0), 0.5f * scale));
                break;
            case 2:
                b3CreateHullShape(
                        id, shape, b3MakeBoxHull((benchmark ? 1.5f : 2) * scale, 0.5f * scale, scale).base);
                break;
            case 3:
                b3CreateHullShape(id, shape, cylinder);
                break;
            case 4:
                b3CreateHullShape(
                        id, shape, rocks[benchmark ? (int) range(0, 3.999f) : random.intRange(0, 2)]);
                break;
            default:
                shape.density = 0.5f;
                b3CreateHullShape(id, shape, boat);
                shape.density = 0.1f;
                b3CreateHullShape(
                        id, shape, b3MakeOffsetBoxHull(0.4f, 0.3f, 0.4f, new b3Vec3(-0.4f, 0.6f, 0)).base);
        }
        collect(id);
    }

    @Override
    void before(float dt) {
        if (dt <= 0) {
            return;
        }
        if (benchmark) {
            float t = frame++ / 60.0f;
            normal = b3Normalize(new b3Vec3(-0.04f * b3Sin(0.5f * t), 1, -0.03f * b3Sin(0.37f * t + 1)));
        }
        b3Pos point = new b3Pos(0, level, 0);
        b3Vec3 velocity = new b3Vec3(current, 0, 0);
        for (b3ShapeId id : shapes) {
            b3Shape_ApplyBuoyancy(id, normal, point, density, velocity, linearDrag, angularDrag, wake);
        }
        wake = benchmark;
    }

    private b3Pos surface(float x, float z) {
        return new b3Pos(x, level - (normal.x * x + normal.z * z) / normal.y, z);
    }

    @Override
    void draw(SampleOverlay.Sink sink) {
        for (int i = -10; i <= 10; i++) {
            float p = width * i / 10;
            sink.line(surface(p, -width), surface(p, width), b3_colorDodgerBlue);
            sink.line(surface(-width, p), surface(width, p), b3_colorDodgerBlue);
        }
    }
}
