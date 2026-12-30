package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3SolvePlanes;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_CollideMover;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorYellow;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3CollisionPlane;
import org.ngengine.box3d4j.b3Plane;
import org.ngengine.box3d4j.b3PlaneResult;
import org.ngengine.box3d4j.b3PlaneSolverResult;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct live/headless port of Character / CapsulePlane from {@code sample_character.cpp}.
 */
public final class CapsulePlane {
    private CapsulePlane() {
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
        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, 1.0f, 1.0f);
        b3BodyId body = b3CreateBody(world, bodyDef);
        b3CreateHullShape(body, b3DefaultShapeDef(),
                b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);
        State state = new State();
        SampleScene.StepHook beforeStep = (float timeStep) -> state.query(world);
        List<SampleControl> controls = List.of(
                SampleControl.decimal("x", "Mover X", () -> (float) state.position.x,
                        (Float value) -> state.position.x = value, -3.0f, 3.0f, 0.1f, 2),
                SampleControl.decimal("y", "Mover Y", () -> (float) state.position.y,
                        (Float value) -> state.position.y = value, -1.0f, 4.0f, 0.1f, 2),
                SampleControl.decimal("z", "Mover Z", () -> (float) state.position.z,
                        (Float value) -> state.position.z = value, -3.0f, 3.0f, 0.1f, 2),
                SampleControl.action("solve", "Solve", state::solve));
        state.query(world);
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            sink.capsule(new b3WorldTransform(state.position, b3Quat_identity),
                    state.capsule, b3_colorGreen);
            for (int i = 0; i < state.planeCount; ++i) {
                b3Plane plane = state.planes[i].plane;
                b3Pos from = b3OffsetPos(state.position,
                        b3MulSV(plane.offset - state.capsule.radius, plane.normal));
                sink.point(from, 5.0f, b3_colorYellow);
                sink.line(from, b3OffsetPos(from, b3MulSV(0.1f, plane.normal)),
                        b3_colorYellow);
            }
        };
        return new SampleScene("capsule-plane", world, body, beforeStep, null,
                controls, false, null, overlay);
    }

    public static Result run(int ignoredSteps) {
        b3WorldId world = b3CreateWorld(b3DefaultWorldDef());
        try {
            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(0.0f, 1.0f, 1.0f);
            b3BodyId body = b3CreateBody(world, bodyDef);
            b3CreateHullShape(body, b3DefaultShapeDef(), b3MakeBoxHull(0.5f, 0.5f, 0.5f).base);

            b3Pos origin = new b3Pos(0.0f, 1.0f, 0.4f);
            b3Capsule mover = new b3Capsule(new b3Vec3(0.0f, -0.5f, 0.0f),
                    new b3Vec3(0.0f, 0.5f, 0.0f), 0.25f);
            List<b3CollisionPlane> planes = new ArrayList<>();
            b3World_CollideMover(world, origin, mover, b3DefaultQueryFilter(),
                    (b3ShapeId shapeId, b3PlaneResult[] results, int count, Object context) -> {
                        for (int i = 0; i < count && planes.size() < 3; ++i) {
                            planes.add(new b3CollisionPlane(results[i].plane, Float.MAX_VALUE, true));
                        }
                        return true;
                    }, null);
            b3CollisionPlane[] values = planes.toArray(new b3CollisionPlane[0]);
            b3PlaneSolverResult solved = b3SolvePlanes(new b3Vec3(), values, values.length);
            return new Result(values.length, solved.iterationCount, solved.delta.copy());
        } finally {
            b3DestroyWorld(world);
        }
    }

    public static void main(String[] args) {
        System.out.println(run(0).toLine());
    }

    public static final class Result {
        public final int planeCount;
        public final int iterationCount;
        public final b3Vec3 delta;

        Result(int planeCount, int iterationCount, b3Vec3 delta) {
            this.planeCount = planeCount;
            this.iterationCount = iterationCount;
            this.delta = delta;
        }

        public String toLine() {
            return String.format(Locale.ROOT, "capsule-plane %d %d %.9g %.9g %.9g",
                    planeCount, iterationCount, delta.x, delta.y, delta.z);
        }
    }

    private static final class State {
        final b3Pos position = new b3Pos(0.0f, 1.0f, 0.4f);
        final b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, -0.5f, 0.0f),
                new b3Vec3(0.0f, 0.5f, 0.0f), 0.25f);
        final b3CollisionPlane[] planes = new b3CollisionPlane[3];
        int planeCount;

        State() {
            for (int i = 0; i < planes.length; ++i) {
                planes[i] = new b3CollisionPlane();
            }
        }

        void query(b3WorldId world) {
            planeCount = 0;
            b3World_CollideMover(world, position, capsule, b3DefaultQueryFilter(),
                    (b3ShapeId shapeId, b3PlaneResult[] results, int count, Object context) -> {
                        for (int i = 0; i < count && planeCount < planes.length; ++i) {
                            planes[planeCount++] = new b3CollisionPlane(results[i].plane,
                                    Float.MAX_VALUE, true);
                        }
                        return true;
                    }, null);
        }

        void solve() {
            b3PlaneSolverResult result = b3SolvePlanes(b3Vec3_zero, planes, planeCount);
            position.set(position.x + result.delta.x, position.y + result.delta.y,
                    position.z + result.delta.z);
        }
    }
}
