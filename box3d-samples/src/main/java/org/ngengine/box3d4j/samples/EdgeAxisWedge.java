package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_NULL_INDEX;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AABB_Extents;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3ClampFloat;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3CreateComplexHull;
import static org.ngengine.box3d4j.B3.b3CreateHull;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3Cross;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetLengthUnitsPerMeter;
import static org.ngengine.box3d4j.B3.b3InvMulWorldTransforms;
import static org.ngengine.box3d4j.B3.b3InvTransformPoint;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3LengthSquared;
import static org.ngengine.box3d4j.B3.b3Lerp;
import static org.ngengine.box3d4j.B3.b3MakeBoxHull;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3MulSub;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3NormalizeQuat;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3Quat_identity;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3Vec3_zero;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorDeepSkyBlue;
import static org.ngengine.box3d4j.B3.b3_colorDimGray;
import static org.ngengine.box3d4j.B3.b3_colorGold;
import static org.ngengine.box3d4j.B3.b3_colorMagenta;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorSlateGray;
import static org.ngengine.box3d4j.B3.b3_colorWhite;

import java.util.ArrayList;
import java.util.List;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3CosSin;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3Plane;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Finds and displays winning edge axes outside their normal wedges on the Gauss map.
 */
public final class EdgeAxisWedge {
    private EdgeAxisWedge() {
    }

    public static SampleScene createScene() {
        return createScene(null);
    }

    public static SampleScene createScene(WorldDebugHooks hooks) {
        b3WorldDef def = b3DefaultWorldDef();
        if (hooks != null) {
            hooks.applyTo(def);
        }
        b3WorldId world = b3CreateWorld(def);
        State state;
        try {
            state = new State();
        } catch (RuntimeException | Error failure) {
            b3DestroyWorld(world);
            throw failure;
        }
        List<SampleControl> controls = new ArrayList<>();
        controls.add(
                SampleControl.choice("hull", "Hull", new String[] { "Slab", "Tetrahedron", "Complex Hull" },
                        () -> state.type, state::setHull));
        controls.add(SampleControl.action("search", "Find Example", state::search));
        controls.add(SampleControl.decimal("bx", "Shape B X", () -> (float) state.transformB.p.x,
                (Float v) -> state.transformB.p.x = v, -8, 8, 0.1f, 2));
        controls.add(SampleControl.decimal("by", "Shape B Y", () -> (float) state.transformB.p.y,
                (Float v) -> state.transformB.p.y = v, -8, 8, 0.1f, 2));
        controls.add(SampleControl.decimal("bz", "Shape B Z", () -> (float) state.transformB.p.z,
                (Float v) -> state.transformB.p.z = v, -8, 8, 0.1f, 2));
        for (int i = 0; i < 3; ++i) {
            int axis = i;
            controls.add(SampleControl.decimal("rotation-" + i, "Rotate B around " + "XYZ".charAt(i),
                    () -> state.angles[axis],
                    (Float v) -> {
                        float delta = v - state.angles[axis];
                        state.angles[axis] = v;
                        b3Vec3 direction = axis == 0 ? b3Vec3_axisX : axis == 1 ? b3Vec3_axisY : b3Vec3_axisZ;
                        state.transformB.q = b3NormalizeQuat(
                                b3MulQuat(b3MakeQuatFromAxisAngle(direction, delta * B3_DEG_TO_RAD),
                                        state.transformB.q));
                    }, -180, 180, 5));
        }
        return new SampleScene("edge-axis-wedge", world, new b3BodyId(), (float dt) -> state.compute(), null,
                controls,
                false, state::close, state::draw,
                () -> new b3AABB(new b3Vec3(-13, -4, -5), new b3Vec3(5, 6, 5)));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    static final class EdgeAxis {
        b3Vec3 normal = new b3Vec3();
        float separation = -Float.MAX_VALUE;
        int edgeA = B3_NULL_INDEX;
        int edgeB = B3_NULL_INDEX;
    }

    static final class Arc {
        b3Vec3 u;
        b3Vec3 v;
        b3Vec3 peak;
        float a;
        float b;
        float c;
        float separationU;
        float separationV;
        float outsideDegrees;
        boolean inside;
    }

    static final class State implements AutoCloseable {
        b3HullData hull;
        final b3WorldTransform transformA = b3WorldTransform_identity.copy();
        final b3WorldTransform transformB = new b3WorldTransform(new b3Pos(0, 3.6f, 0), b3Quat_identity);
        final b3Pos gaussCenter = new b3Pos(-10, 1, 0);
        final float[] angles = new float[3];
        b3Vec3 centerOffset;
        EdgeAxis edge;
        Arc arcA;
        Arc arcB;
        float radius;
        float faceA;
        float faceB;
        int type;
        int seed;
        int searchCount;
        boolean searchFound;
        boolean edgeWins;

        State() {
            setHull(0);
        }

        void setHull(int type) {
            close();
            this.type = type;
            if (type == 0) {
                hull = b3MakeBoxHull(2, 0.25f, 1).base;
            } else if (type == 1) {
                b3Vec3[] points = { new b3Vec3(1, 1, 1), new b3Vec3(1, -1, -1), new b3Vec3(-1, 1, -1),
                        new b3Vec3(-1, -1, 1) };
                hull = b3CreateHull(points, 4, 4);
            } else {
                hull = b3CreateComplexHull(2);
            }
            seed = 12345;
            java.util.Arrays.fill(angles, 0);
            search();
        }

        float randomFloat() {
            seed = seed * 1664525 + 1013904223;
            return (float) (seed >>> 8) / 16777216.0f;
        }

        b3Vec3 randomDirection() {
            b3Vec3 v;
            float length;
            do {
                v = new b3Vec3(2 * randomFloat() - 1, 2 * randomFloat() - 1, 2 * randomFloat() - 1);
                length = b3Dot(v, v);
            } while (length > 1 || length < 0.01f);
            return b3Normalize(v);
        }

        void search() {
            searchFound = false;
            searchCount = 0;
            for (int trial = 0; trial < 500 && !searchFound; ++trial) {
                ++searchCount;
                b3Vec3 direction = randomDirection();
                b3Vec3 axis = randomDirection();
                b3Quat q = b3MakeQuatFromAxisAngle(axis, 2 * B3_PI * randomFloat());
                float target = -0.02f * b3GetLengthUnitsPerMeter();
                float lower = 0;
                float upper = 1.1f
                        * (b3Length(b3AABB_Extents(hull.aabb)) + b3Length(b3AABB_Extents(hull.aabb)));
                for (int i = 0; i < 24; ++i) {
                    float mid = 0.5f * (lower + upper);
                    if (maxSeparation(new b3Transform(b3MulSV(mid, direction), q)) < target) {
                        lower = mid;
                    } else {
                        upper = mid;
                    }
                }
                transformB.p = b3OffsetPos(transformA.p, b3MulSV(upper, direction));
                transformB.q = q;
                compute();
                float margin = edge.separation - b3MaxFloat(faceA, faceB);
                float outside = b3MaxFloat(arcA.outsideDegrees, arcB.outsideDegrees);
                searchFound = edgeWins && outside >= 10 && margin >= 0.02f * b3GetLengthUnitsPerMeter();
            }
        }

        float maxSeparation(b3Transform t) {
            // Reusing transformed vertices across faces preserves native arithmetic and
            // keeps searches responsive.
            b3Vec3[] forward = new b3Vec3[hull.vertexCount];
            b3Vec3[] inverse = new b3Vec3[hull.vertexCount];
            for (int i = 0; i < hull.vertexCount; ++i) {
                forward[i] = b3TransformPoint(t, hull.points[i]);
                inverse[i] = b3InvTransformPoint(t, hull.points[i]);
            }
            faceA = faceB = -Float.MAX_VALUE;
            for (int i = 0; i < hull.faceCount; ++i) {
                b3Plane p = hull.planes[i];
                float a = Float.MAX_VALUE;
                float b = Float.MAX_VALUE;
                for (int j = 0; j < hull.vertexCount; ++j) {
                    a = b3MinFloat(a, b3Dot(p.normal, forward[j]) - p.offset);
                    b = b3MinFloat(b, b3Dot(p.normal, inverse[j]) - p.offset);
                }
                faceA = b3MaxFloat(faceA, a);
                faceB = b3MaxFloat(faceB, b);
            }
            edge = bestEdge(hull, t, forward);
            return b3MaxFloat(edge.separation, b3MaxFloat(faceA, faceB));
        }

        void compute() {
            b3Transform t = b3InvMulWorldTransforms(transformA, transformB);
            maxSeparation(t);
            edgeWins = edge.edgeA != B3_NULL_INDEX && edge.separation > b3MaxFloat(faceA, faceB);
            centerOffset = b3Sub(b3TransformPoint(t, hull.center), hull.center);
            radius = hull.innerRadius + hull.innerRadius;
            if (edge.edgeA == B3_NULL_INDEX) {
                arcA = new Arc();
                arcB = new Arc();
                return;
            }
            int a1 = hull.edges[edge.edgeA].face;
            int a2 = hull.edges[edge.edgeA + 1].face;
            arcA = makeArc(hull.planes[a1].normal, hull.planes[a2].normal, centerOffset,
                    HullCulling.faceSeparation(hull, hull, t, a1, false, null),
                    HullCulling.faceSeparation(hull, hull, t, a2, false, null));
            int b1 = hull.edges[edge.edgeB].face;
            int b2 = hull.edges[edge.edgeB + 1].face;
            b3Vec3 c = b3Neg(b3RotateVector(t.q, hull.planes[b1].normal));
            b3Vec3 d = b3Neg(b3RotateVector(t.q, hull.planes[b2].normal));
            arcB = makeArc(c, d, centerOffset, HullCulling.faceSeparation(hull, hull, t, b1, true, null),
                    HullCulling.faceSeparation(hull, hull, t, b2, true, null));
        }

        b3Pos gauss(b3Vec3 v) {
            return b3OffsetPos(gaussCenter, b3MulSV(2, b3RotateVector(transformA.q, v)));
        }

        void draw(SampleOverlay.Sink sink) {
            sink.hull(transformA, hull, b3_colorSlateGray);
            sink.hull(transformB, hull, b3_colorSlateGray);
            sink.line(b3TransformWorldPoint(transformA, hull.center),
                    b3TransformWorldPoint(transformB, hull.center), b3_colorWhite);
            String text = "Search " + (searchFound ? "found" : "not found") + " after " + searchCount
                    + " poses"
                    + "\nFace A " + faceA + ", face B " + faceB + ", edge " + edge.separation
                    + (edgeWins ? " -> EDGE WINS" : " -> face wins");
            if (edge.edgeA != B3_NULL_INDEX) {
                text += "\nA peak " + (arcA.inside ? "inside" : "outside") + " wedge by "
                        + arcA.outsideDegrees
                        + ", B peak " + (arcB.inside ? "inside" : "outside") + " wedge by "
                        + arcB.outsideDegrees
                        + "\nCenter distance minus radii = " + (b3Length(centerOffset) - radius)
                        + ", edge sphere bound = " + (b3Dot(edge.normal, centerOffset) - radius);
            }
            sink.text(new b3Pos(-5, 5, 0), text, b3_colorWhite, 0.22f);
            if (edge.edgeA == B3_NULL_INDEX) {
                return;
            }
            drawEdge(sink, transformA, edge.edgeA, b3_colorOrange);
            drawEdge(sink, transformB, edge.edgeB, b3_colorDeepSkyBlue);
            b3Vec3 midpoint = b3Lerp(hull.points[hull.edges[edge.edgeA].origin],
                    hull.points[hull.edges[edge.edgeA + 1].origin], 0.5f);
            b3Pos p = b3TransformWorldPoint(transformA, midpoint);
            sink.line(p, b3OffsetPos(p, b3RotateVector(transformA.q, edge.normal)), b3_colorGold);
            sink.sphere(new b3WorldTransform(gaussCenter, b3Quat_identity), new b3Sphere(b3Vec3_zero, 2),
                    b3_colorDimGray);
            drawArc(sink, arcA, b3_colorOrange);
            drawArc(sink, arcB, b3_colorDeepSkyBlue);
            sink.point(gauss(edge.normal), 12, b3_colorGold);
            sink.text(gauss(edge.normal), "n", b3_colorGold);
            sink.point(gauss(b3Normalize(centerOffset)), 10, b3_colorWhite);

        }

        void drawEdge(SampleOverlay.Sink sink, b3WorldTransform t, int index, int color) {
            sink.line(b3TransformWorldPoint(t, hull.points[hull.edges[index].origin]),
                    b3TransformWorldPoint(t, hull.points[hull.edges[index + 1].origin]), color);
        }

        void drawArc(SampleOverlay.Sink sink, Arc arc, int color) {
            b3Pos previous = gauss(arc.u);
            for (int i = 1; i <= 32; ++i) {
                float s = (float) i / 32;
                b3Pos next = gauss(b3Normalize(b3Add(b3MulSV(1 - s, arc.u), b3MulSV(s, arc.v))));
                sink.line(previous, next, color);
                previous = next;
            }
            b3Vec3 axis = b3Normalize(b3Cross(arc.u, arc.v));
            b3Vec3 w = b3Cross(axis, arc.u);
            previous = gauss(arc.u);
            for (int i = 1; i <= 96; ++i) {
                b3CosSin cs = b3ComputeCosSin(2 * B3_PI * i / 96);
                b3Pos next = gauss(b3Add(b3MulSV(cs.cosine, arc.u), b3MulSV(cs.sine, w)));
                sink.line(previous, next, color);
                previous = next;
            }
            sink.point(gauss(arc.u), 8, color);
            sink.point(gauss(arc.v), 8, color);
            sink.point(gauss(arc.peak), 10, b3_colorMagenta);
            sink.text(gauss(arc.peak), "peak", b3_colorMagenta);
        }

        @Override
        public void close() {
            if (hull != null) {
                b3DestroyHull(hull);
            }
            hull = null;
        }
    }

    static EdgeAxis bestEdge(b3HullData hull, b3Transform t, b3Vec3[] forward) {
        EdgeAxis best = new EdgeAxis();
        for (int j = 0; j < hull.edgeCount; j += 2) {
            b3Vec3 c = b3Neg(b3RotateVector(t.q, hull.planes[hull.edges[j].face].normal));
            b3Vec3 d = b3Neg(b3RotateVector(t.q, hull.planes[hull.edges[j + 1].face].normal));
            b3Vec3 bv0 = b3Neg(forward[hull.edges[j].origin]);
            b3Vec3 bv1 = b3Neg(forward[hull.edges[j + 1].origin]);
            float dcX = bv1.x - bv0.x;
            float dcY = bv1.y - bv0.y;
            float dcZ = bv1.z - bv0.z;
            for (int i = 0; i < hull.edgeCount; i += 2) {
                b3Vec3 n0 = hull.planes[hull.edges[i].face].normal;
                b3Vec3 n1 = hull.planes[hull.edges[i + 1].face].normal;
                b3Vec3 av0 = hull.points[hull.edges[i].origin];
                b3Vec3 av1 = hull.points[hull.edges[i + 1].origin];
                float ex = av1.x - av0.x;
                float ey = av1.y - av0.y;
                float ez = av1.z - av0.z;
                float cba = c.x * ex + c.y * ey + c.z * ez;
                float dba = d.x * ex + d.y * ey + d.z * ez;
                float adc = n0.x * dcX + n0.y * dcY + n0.z * dcZ;
                float bdc = n1.x * dcX + n1.y * dcY + n1.z * dcZ;
                if (cba * dba >= -0.0001f || adc * bdc >= -0.0001f || cba * bdc >= -0.0001f) {
                    continue;
                }
                if (b3MaxFloat(cba * cba, dba * dba) <= (0.005f * 0.005f) * (ex * ex + ey * ey + ez * ez)) {
                    continue;
                }
                float alpha = -cba / (dba - cba);
                b3Vec3 normal = b3Normalize(new b3Vec3(c.x + alpha * (d.x - c.x), c.y + alpha * (d.y - c.y),
                        c.z + alpha * (d.z - c.z)));
                float separation = -(normal.x * (av0.x + bv0.x) + normal.y * (av0.y + bv0.y)
                        + normal.z * (av0.z + bv0.z));
                if (separation > best.separation) {
                    best.normal = normal;
                    best.separation = separation;
                    best.edgeA = i;
                    best.edgeB = j;
                }
            }
        }
        return best;
    }

    static Arc makeArc(b3Vec3 u, b3Vec3 v, b3Vec3 d, float separationU, float separationV) {
        Arc arc = new Arc();
        arc.u = u;
        arc.v = v;
        arc.a = b3Dot(u, d);
        arc.b = b3Dot(v, d);
        arc.c = b3Dot(u, v);
        arc.inside = arc.a >= arc.c * arc.b && arc.b >= arc.c * arc.a;
        arc.separationU = separationU;
        arc.separationV = separationV;
        b3Vec3 axis = b3Normalize(b3Cross(u, v));
        b3Vec3 inPlane = b3MulSub(d, b3Dot(d, axis), axis);
        arc.peak = b3LengthSquared(inPlane) > 1e-12f ? b3Normalize(inPlane) : u;
        float angle = (float) StrictMath.acos(b3ClampFloat(arc.c, -1, 1));
        float angleU = (float) StrictMath.acos(b3ClampFloat(b3Dot(u, arc.peak), -1, 1));
        float angleV = (float) StrictMath.acos(b3ClampFloat(b3Dot(v, arc.peak), -1, 1));
        float nearest = b3MinFloat(angleU, angleV) * 180 / B3_PI;
        arc.outsideDegrees = angleU <= angle && angleV <= angle ? -nearest : nearest;
        return arc;
    }
}
