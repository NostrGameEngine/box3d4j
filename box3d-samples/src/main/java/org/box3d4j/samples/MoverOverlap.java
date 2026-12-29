package org.box3d4j.samples;

import org.box3d4j.*;

import java.util.List;

import static org.box3d4j.B3.*;

/** Direct renderer-neutral port of Character / MoverOverlap. */
public final class MoverOverlap {
    private MoverOverlap() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks debugHooks) {
        b3WorldDef worldDef = b3DefaultWorldDef();
        if (debugHooks != null) debugHooks.applyTo(worldDef);
        b3WorldId world = b3CreateWorld(worldDef);
        b3ShapeDef shapeDef = b3DefaultShapeDef();

        b3BodyDef bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(-3.0f, 1.0f, 0.0f);
        b3BodyId sphereBody = b3CreateBody(world, bodyDef);
        b3CreateSphereShape(sphereBody, shapeDef,
            new b3Sphere(b3Vec3_zero, 0.6f));

        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(0.0f, 1.0f, 0.0f);
        b3BodyId capsuleBody = b3CreateBody(world, bodyDef);
        b3CreateCapsuleShape(capsuleBody, shapeDef,
            new b3Capsule(new b3Vec3(0.0f, 0.0f, -0.7f),
                new b3Vec3(0.0f, 0.0f, 0.7f), 0.4f));

        bodyDef = b3DefaultBodyDef();
        bodyDef.position = new b3Pos(3.0f, 1.0f, 0.0f);
        b3BodyId hullBody = b3CreateBody(world, bodyDef);
        b3CreateHullShape(hullBody, shapeDef,
            b3MakeBoxHull(0.6f, 0.6f, 0.6f).base);

        State state = new State();
        SampleScene.StepHook beforeStep = timeStep -> state.query(world);
        List<SampleControl> controls = List.of(
            SampleControl.decimal("x", "Mover X", () -> state.position.x,
                value -> state.position.x = value, -5.0f, 5.0f, 0.25f, 2),
            SampleControl.decimal("y", "Mover Y", () -> state.position.y,
                value -> state.position.y = value, -1.0f, 5.0f, 0.25f, 2),
            SampleControl.decimal("z", "Mover Z", () -> state.position.z,
                value -> state.position.z = value, -3.0f, 3.0f, 0.25f, 2),
            SampleControl.action("sphere", "Move into sphere",
                () -> state.position.set(-3.0f, 1.0f, 0.0f)),
            SampleControl.action("capsule", "Move into capsule",
                () -> state.position.set(0.0f, 1.0f, 0.0f)),
            SampleControl.action("hull", "Move into hull",
                () -> state.position.set(3.0f, 1.0f, 0.0f)),
            SampleControl.action("reset", "Reset mover",
                () -> state.position.set(0.0f, 3.5f, 0.0f))
        );
        state.query(world);
        SampleOverlay overlay = sink -> {
            sink.capsule(new b3WorldTransform(state.position, b3Quat_identity),
                state.capsule, b3_colorYellow);
            sink.capsule(new b3WorldTransform(state.solvedPosition, b3Quat_identity),
                state.capsule, b3_colorCyan);
            for (int i = 0; i < state.planeCount; ++i) {
                b3PlaneResult result = state.results[i];
                int color = b3IsNormalized(result.plane.normal)
                    ? b3_colorLimeGreen : b3_colorRed;
                b3Pos point = b3OffsetPos(state.position, result.point);
                sink.point(point, 6.0f, color);
                sink.line(point, b3OffsetPos(point,
                    b3MulSV(0.5f, result.plane.normal)), color);
            }
        };
        return new SampleScene("mover-overlap", world, hullBody, beforeStep, null,
            controls, false, null, overlay);
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) scene.step();
            return scene.result();
        }
    }

    static final class State {
        final b3Pos position = new b3Pos(0.0f, 3.5f, 0.0f);
        final b3Capsule capsule = new b3Capsule(new b3Vec3(0.0f, -0.5f, 0.0f),
            new b3Vec3(0.0f, 0.5f, 0.0f), 0.35f);
        final b3PlaneResult[] results = new b3PlaneResult[32];
        b3Pos solvedPosition = position.copy();
        int planeCount;
        int zeroNormalCount;

        State() {
            for (int i = 0; i < results.length; ++i) results[i] = new b3PlaneResult();
        }

        void query(b3WorldId world) {
            planeCount = 0;
            zeroNormalCount = 0;
            b3World_CollideMover(world, position, capsule, b3DefaultQueryFilter(),
                (shapeId, planes, count, context) -> {
                    for (int i = 0; i < count && planeCount < results.length; ++i) {
                        results[planeCount].plane = planes[i].plane.copy();
                        results[planeCount].point = planes[i].point.copy();
                        if (!b3IsNormalized(results[planeCount].plane.normal)) {
                            zeroNormalCount++;
                        }
                        planeCount++;
                    }
                    return true;
                }, null);
            b3CollisionPlane[] solverPlanes = new b3CollisionPlane[planeCount];
            for (int i = 0; i < planeCount; ++i) {
                solverPlanes[i] = new b3CollisionPlane(results[i].plane,
                    Float.MAX_VALUE, true);
            }
            b3PlaneSolverResult solved = b3SolvePlanes(b3Vec3_zero,
                solverPlanes, solverPlanes.length);
            solvedPosition = b3OffsetPos(position, solved.delta);
        }
    }
}
