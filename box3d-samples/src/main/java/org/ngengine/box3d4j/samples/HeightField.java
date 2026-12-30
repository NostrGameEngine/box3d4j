package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.b3Body_IsValid;
import static org.ngengine.box3d4j.B3.b3CreateBody;
import static org.ngengine.box3d4j.B3.b3CreateGrid;
import static org.ngengine.box3d4j.B3.b3CreateHeightFieldShape;
import static org.ngengine.box3d4j.B3.b3CreateWave;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultBodyDef;
import static org.ngengine.box3d4j.B3.b3DefaultQueryFilter;
import static org.ngengine.box3d4j.B3.b3DefaultShapeDef;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyBody;
import static org.ngengine.box3d4j.B3.b3DestroyHeightField;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3World_CastRayClosest;
import static org.ngengine.box3d4j.B3.b3World_CastShape;
import static org.ngengine.box3d4j.B3.b3_colorGray;
import static org.ngengine.box3d4j.B3.b3_colorGreen;
import static org.ngengine.box3d4j.B3.b3_colorGreenYellow;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorPurple;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorYellow;

import java.util.List;
import org.ngengine.box3d4j.b3BodyDef;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HeightFieldData;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3RayResult;
import org.ngengine.box3d4j.b3ShapeId;
import org.ngengine.box3d4j.b3ShapeProxy;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Direct live port of Mesh / Height Field from {@code sample_mesh.cpp}.
 */
public final class HeightField {
    private HeightField() {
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
        State state = new State(world);

        List<SampleControl> controls = List.of(
                SampleControl.decimal("columns", "Columns", () -> (float) state.columnCount,
                        (Float value) -> state.setColumnCount(Math.round(value)), 1.0f, 500.0f, 1.0f),
                SampleControl.decimal("rows", "Rows", () -> (float) state.rowCount,
                        (Float value) -> state.setRowCount(Math.round(value)), 1.0f, 500.0f, 1.0f),
                SampleControl.decimal("amplitude", "Amplitude", () -> state.amplitude,
                        state::setAmplitude, 0.0f, 2.0f, 0.1f, 1),
                SampleControl.toggle("holes", "Holes", () -> state.holes, state::setHoles),
                SampleControl.decimal("ray-x", "Ray X", () -> state.rayOrigin.x,
                        (Float value) -> state.rayOrigin.x = value, -1000.0f, 1000.0f, 0.5f, 2),
                SampleControl.decimal("ray-z", "Ray Z", () -> state.rayOrigin.z,
                        (Float value) -> state.rayOrigin.z = value, -1000.0f, 1000.0f, 0.5f, 2),
                SampleControl.decimal("delta-x", "Delta X", () -> state.rayTranslation.x,
                        (Float value) -> state.rayTranslation.x = value, -2000.0f, 2000.0f, 1.0f, 2),
                SampleControl.decimal("delta-z", "Delta Z", () -> state.rayTranslation.z,
                        (Float value) -> state.rayTranslation.z = value, -2000.0f, 2000.0f, 1.0f, 2),
                SampleControl.decimal("radius", "Radius", () -> state.radius,
                        (Float value) -> state.radius = value, 0.0f, 1.0f, 0.1f, 1));

        return new SampleScene("height-field", world, state.focusBody, null,
                (float timeStep) -> state.query(), controls, true, state::close, state::draw);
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
        final b3WorldId world;
        final b3BodyId focusBody = new b3BodyId();
        final b3Vec3 rayOrigin = new b3Vec3(5.5f, 4.0f, 1.01f);
        final b3Vec3 rayTranslation = new b3Vec3(0.0f, -8.0f, 0.0f);
        b3HeightFieldData heightField;
        b3Vec3 scale;
        b3RayResult rayResult = new b3RayResult();
        CastResult shapeResult = new CastResult();
        float amplitude = 0.75f;
        float radius = 0.2f;
        int rowCount = 10;
        int columnCount = 10;
        boolean holes;

        State(b3WorldId world) {
            this.world = world;
            rebuild();
        }

        void setColumnCount(int value) {
            columnCount = Math.max(1, Math.min(500, value));
            rebuild();
        }

        void setRowCount(int value) {
            rowCount = Math.max(1, Math.min(500, value));
            rebuild();
        }

        void setAmplitude(float value) {
            amplitude = value;
            rebuild();
        }

        void setHoles(boolean value) {
            holes = value;
            rebuild();
        }

        void rebuild() {
            if (b3Body_IsValid(focusBody)) {
                b3DestroyBody(focusBody);
            }
            if (heightField != null) {
                b3DestroyHeightField(heightField);
            }
            scale = new b3Vec3(2.0f, 2.0f * amplitude, 2.0f);
            heightField = amplitude == 0.0f
                    ? b3CreateGrid(rowCount, columnCount, scale, holes)
                    : b3CreateWave(rowCount, columnCount, scale, 0.1f, 0.03333f, holes);

            b3BodyDef bodyDef = b3DefaultBodyDef();
            bodyDef.position = new b3Pos(
                    -0.5f * heightField.scale.x * (columnCount - 1), 0.0f,
                    -0.5f * heightField.scale.z * (rowCount - 1));
            copyId(focusBody, b3CreateBody(world, bodyDef));
            b3CreateHeightFieldShape(focusBody, b3DefaultShapeDef(), heightField);
            query();
        }

        void query() {
            if (radius == 0.0f) {
                rayResult = b3World_CastRayClosest(world, new b3Pos(rayOrigin),
                        rayTranslation, b3DefaultQueryFilter());
                shapeResult = new CastResult();
                return;
            }

            CastResult closest = new CastResult();
            b3ShapeProxy proxy = new b3ShapeProxy(new b3Vec3[] { rayOrigin.copy() }, 1, radius);
            b3World_CastShape(world, new b3Pos(), proxy, rayTranslation,
                    b3DefaultQueryFilter(), (b3ShapeId shapeId, b3Pos point, b3Vec3 normal, float fraction,
                            long materialId, int triangleIndex, int childIndex, Object context) -> {
                        closest.point = point.copy();
                        closest.normal = normal.copy();
                        closest.fraction = fraction;
                        closest.hit = true;
                        return fraction;
                    }, null);
            shapeResult = closest;
            rayResult = new b3RayResult();
        }

        void draw(SampleOverlay.Sink sink) {
            SampleOverlaySupport.drawAxes(sink,
                    new b3WorldTransform(new b3Pos(0.0f, 0.1f, 0.0f), b3Quat_identity), 0.5f);
            b3Pos origin = new b3Pos(rayOrigin);
            b3Pos end = b3OffsetPos(origin, rayTranslation);
            if (radius == 0.0f) {
                sink.point(origin, 6.0f, b3_colorGreenYellow);
                sink.point(end, 6.0f, b3_colorRed);
                sink.line(origin, end, b3_colorGray);
                if (rayResult.hit) {
                    sink.line(rayResult.point, b3OffsetPos(rayResult.point,
                            b3MulSV(0.5f, rayResult.normal)), b3_colorGray);
                    sink.point(rayResult.point, 10.0f, b3_colorOrange);
                }
                return;
            }

            sink.point(origin, 2.0f, b3_colorGreen);
            sink.point(end, 2.0f, b3_colorRed);
            sink.line(origin, end, b3_colorYellow);
            b3Pos spherePosition = b3OffsetPos(origin,
                    b3MulSV(shapeResult.fraction, rayTranslation));
            sink.sphere(new b3WorldTransform(spherePosition, b3Quat_identity),
                    new b3Sphere(new b3Vec3(), radius), b3_colorOrange);
            if (shapeResult.hit) {
                sink.line(shapeResult.point, b3OffsetPos(shapeResult.point,
                        b3MulSV(0.5f, shapeResult.normal)), b3_colorGreen);
                sink.point(shapeResult.point, 6.0f, b3_colorPurple);
            }
        }

        void close() {
            if (heightField != null) {
                b3DestroyHeightField(heightField);
                heightField = null;
            }
        }
    }

    private static final class CastResult {
        b3Pos point = new b3Pos();
        b3Vec3 normal = new b3Vec3();
        float fraction = 1.0f;
        boolean hit;
    }

    private static void copyId(b3BodyId target, b3BodyId source) {
        target.index1 = source.index1;
        target.world0 = source.world0;
        target.generation = source.generation;
    }
}
