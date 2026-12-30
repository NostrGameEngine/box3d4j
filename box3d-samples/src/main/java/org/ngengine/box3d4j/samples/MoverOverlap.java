package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateCapsuleShape;
import static org.ngengine.box3d4j.B3.b3CreateHullShape;
import static org.ngengine.box3d4j.B3.b3CreateSphereShape;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3IsNormalized;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3SolvePlanes;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3World_CollideMover;
import static org.ngengine.box3d4j.B3.b3_colorCyan;
import static org.ngengine.box3d4j.B3.b3_colorLimeGreen;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorYellow;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3Capsule;
import org.ngengine.box3d4j.b3CollisionPlane;
import org.ngengine.box3d4j.b3PlaneResult;
import org.ngengine.box3d4j.b3PlaneSolverResult;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3ShapeDef;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct renderer-neutral port of Character / MoverOverlap.
 */
public final class MoverOverlap {
    private MoverOverlap() {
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
        SampleScene.StepHook beforeStep = (float timeStep) -> state.query(world);
        List<SampleControl> controls = List.of(
                SampleControl.decimal("x", "Mover X", () -> (float) state.position.x,
                        (Float value) -> state.position.x = value, -5.0f, 5.0f, 0.25f, 2),
                SampleControl.decimal("y", "Mover Y", () -> (float) state.position.y,
                        (Float value) -> state.position.y = value, -1.0f, 5.0f, 0.25f, 2),
                SampleControl.decimal("z", "Mover Z", () -> (float) state.position.z,
                        (Float value) -> state.position.z = value, -3.0f, 3.0f, 0.25f, 2),
                SampleControl.action("sphere", "Move into sphere",
                        () -> state.position.set(-3.0f, 1.0f, 0.0f)),
                SampleControl.action("capsule", "Move into capsule",
                        () -> state.position.set(0.0f, 1.0f, 0.0f)),
                SampleControl.action("hull", "Move into hull",
                        () -> state.position.set(3.0f, 1.0f, 0.0f)),
                SampleControl.action("reset", "Reset mover",
                        () -> state.position.set(0.0f, 3.5f, 0.0f)));
        state.query(world);
        SampleOverlay overlay = (SampleOverlay.Sink sink) -> {
            sink.capsule(new b3WorldTransform(state.position, b3Quat_identity),
                    state.capsule, b3_colorYellow);
            sink.capsule(new b3WorldTransform(state.solvedPosition, b3Quat_identity),
                    state.capsule, b3_colorCyan);
            for (int i = 0; i < state.planeCount; ++i) {
                b3PlaneResult result = state.results[i];
                int color = b3IsNormalized(result.plane.normal)
                        ? b3_colorLimeGreen
                        : b3_colorRed;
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
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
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
            for (int i = 0; i < results.length; ++i) {
                results[i] = new b3PlaneResult();
            }
        }

        void query(b3WorldId world) {
            planeCount = 0;
            zeroNormalCount = 0;
            b3World_CollideMover(world, position, capsule, b3DefaultQueryFilter(),
                    (b3ShapeId shapeId, b3PlaneResult[] planes, int count, Object context) -> {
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
