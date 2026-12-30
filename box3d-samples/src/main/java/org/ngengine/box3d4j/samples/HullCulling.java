package org.ngengine.box3d4j.samples;

import static org.ngengine.box3d4j.B3.B3_DEG_TO_RAD;
import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3Add;
import static org.ngengine.box3d4j.B3.b3CollideHulls;
import static org.ngengine.box3d4j.B3.b3CreateComplexHull;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateWorld;
import static org.ngengine.box3d4j.B3.b3DefaultWorldDef;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3DestroyWorld;
import static org.ngengine.box3d4j.B3.b3Dot;
import static org.ngengine.box3d4j.B3.b3GetLengthUnitsPerMeter;
import static org.ngengine.box3d4j.B3.b3InvMulWorldTransforms;
import static org.ngengine.box3d4j.B3.b3InvRotateVector;
import static org.ngengine.box3d4j.B3.b3InvTransformPoint;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MakeQuatFromAxisAngle;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MinFloat;
import static org.ngengine.box3d4j.B3.b3MulAdd;
import static org.ngengine.box3d4j.B3.b3MulQuat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3Neg;
import static org.ngengine.box3d4j.B3.b3Normalize;
import static org.ngengine.box3d4j.B3.b3OffsetPos;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3Sub;
import static org.ngengine.box3d4j.B3.b3TransformPoint;
import static org.ngengine.box3d4j.B3.b3TransformWorldPoint;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3Vec3_axisY;
import static org.ngengine.box3d4j.B3.b3Vec3_axisZ;
import static org.ngengine.box3d4j.B3.b3WorldTransform_identity;
import static org.ngengine.box3d4j.B3.b3_colorDeepSkyBlue;
import static org.ngengine.box3d4j.B3.b3_colorDimGray;
import static org.ngengine.box3d4j.B3.b3_colorGold;
import static org.ngengine.box3d4j.B3.b3_colorMagenta;
import static org.ngengine.box3d4j.B3.b3_colorOrange;
import static org.ngengine.box3d4j.B3.b3_colorRed;
import static org.ngengine.box3d4j.B3.b3_colorSlateGray;
import static org.ngengine.box3d4j.B3.b3_colorWhite;
import static org.ngengine.box3d4j.B3.b3_colorYellow;
import static org.ngengine.box3d4j.B3.b3_faceAxisA;
import static org.ngengine.box3d4j.B3.b3_faceAxisB;
import static org.ngengine.box3d4j.B3.b3_invalidAxis;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.ngengine.box3d4j.b3AABB;
import org.ngengine.box3d4j.b3BodyId;
import org.ngengine.box3d4j.b3HullData;
import org.ngengine.box3d4j.b3LocalManifold;
import org.ngengine.box3d4j.b3Plane;
import org.ngengine.box3d4j.b3Pos;
import org.ngengine.box3d4j.b3Quat;
import org.ngengine.box3d4j.b3SATCache;
import org.ngengine.box3d4j.b3Sphere;
import org.ngengine.box3d4j.b3Transform;
import org.ngengine.box3d4j.b3Vec3;
import org.ngengine.box3d4j.b3WorldDef;
import org.ngengine.box3d4j.b3WorldId;
import org.ngengine.box3d4j.b3WorldTransform;

/**
 * Visualizes the native inscribed-sphere and support-probe bounds for hull SAT features.
 */
public final class HullCulling {
    private HullCulling() {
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
        controls.add(SampleControl.toggle("spheres", "Inscribed spheres", () -> state.showSpheres,
                (Boolean v) -> state.showSpheres = v));
        controls.add(SampleControl.toggle("culled", "Culled features", () -> state.showCulled,
                (Boolean v) -> state.showCulled = v));
        controls.add(SampleControl.toggle("normals", "Face normals", () -> state.showNormals,
                (Boolean v) -> state.showNormals = v));
        controls.add(SampleControl.choice("bound", "Edge bound",
                new String[] { "None", "Sphere", "Support", "Sphere + Support" },
                () -> state.bound, (int v) -> state.bound = v));
        controls.add(SampleControl.toggle("cylinders", "Cylinders", () -> state.cylinders, (Boolean v) -> {
            state.cylinders = v;
            state.rebuild();
        }));
        controls.add(SampleControl.decimal("height", "Height", () -> state.height, (Float v) -> {
            state.height = v;
            state.rebuild();
        }, 0.1f, 8, 0.1f, 2));
        controls.add(SampleControl.decimal("radius", "Radius", () -> state.radius, (Float v) -> {
            state.radius = v;
            state.rebuild();
        }, 0.1f, 4, 0.1f, 2));
        controls.add(SampleControl.decimal("sides", "Sides", () -> (float) state.sides, (Float v) -> {
            state.sides = (int) (float) v;
            state.rebuild();
        }, 3, 32, 1));
        controls.add(SampleControl.decimal("bx", "Shape B X", () -> (float) state.transformB.p.x,
                (Float v) -> state.transformB.p.x = v, -8, 8, 0.1f, 2));
        controls.add(SampleControl.decimal("by", "Shape B Y", () -> (float) state.transformB.p.y,
                (Float v) -> state.transformB.p.y = v, -8, 8, 0.1f, 2));
        controls.add(SampleControl.decimal("bz", "Shape B Z", () -> (float) state.transformB.p.z,
                (Float v) -> state.transformB.p.z = v, -8, 8, 0.1f, 2));
        for (int i = 0; i < 3; ++i) {
            int axis = i;
            controls.add(SampleControl.decimal("rotation-" + i, "Shape B rotation " + "XYZ".charAt(i),
                    () -> state.angles[axis], (Float v) -> {
                        state.angles[axis] = v;
                        state.rotate();
                    }, -180, 180, 5));
        }
        return new SampleScene("hull-culling", world, new b3BodyId(), (float dt) -> state.compute(), null,
                controls,
                false, state::close, state::draw,
                () -> new b3AABB(new b3Vec3(-6, -4, -6), new b3Vec3(6, 8, 6)));
    }

    public static SampleResult run(int steps) {
        try (SampleScene scene = createScene()) {
            for (int i = 0; i < steps; ++i) {
                scene.step();
            }
            return scene.result();
        }
    }

    static final class State implements AutoCloseable {
        b3HullData a;
        b3HullData b;
        final b3WorldTransform transformA = b3WorldTransform_identity.copy();
        final b3WorldTransform transformB = new b3WorldTransform(new b3Pos(0.4f, 3.6f, 0.2f),
                b3MakeQuatFromAxisAngle(b3Normalize(new b3Vec3(1, 0, 1)), 0.3f));
        final b3Quat baseRotation = transformB.q.copy();
        final float[] angles = new float[3];
        final b3LocalManifold manifold = new b3LocalManifold(64);
        b3SATCache cache = new b3SATCache();
        int[] faceA;
        int[] faceB;
        int[] edgeA;
        int[] edgeB;
        int seedA;
        int seedB;
        int probeA;
        int probeB;
        int keptA;
        int keptB;
        int sphereKeptA;
        int sphereKeptB;
        int separatedFeature;
        float separationA;
        float separationB;
        float gap;
        float height = 2;
        float radius = 2;
        int sides = 32;
        int bound = 3;
        boolean cylinders;
        boolean showSpheres = true;
        boolean showCulled = true;
        boolean showNormals = true;
        boolean probeApplied;

        State() {
            rebuild();
            compute();
        }

        void rebuild() {
            close();
            if (cylinders) {
                a = b3CreateCylinder(height, radius, -0.5f * height, sides);
                b = b3CreateCylinder(height, radius, -0.5f * height, sides);
            } else {
                a = b3CreateComplexHull(2);
                b = b3CreateComplexHull(2);
            }
            faceA = new int[a.faceCount];
            faceB = new int[b.faceCount];
            edgeA = new int[a.edgeCount / 2];
            edgeB = new int[b.edgeCount / 2];
        }

        void rotate() {
            b3Quat q = b3MulQuat(b3MakeQuatFromAxisAngle(b3Vec3_axisX, angles[0] * B3_DEG_TO_RAD),
                    baseRotation);
            q = b3MulQuat(b3MakeQuatFromAxisAngle(b3Vec3_axisY, angles[1] * B3_DEG_TO_RAD), q);
            transformB.q = b3MulQuat(b3MakeQuatFromAxisAngle(b3Vec3_axisZ, angles[2] * B3_DEG_TO_RAD), q);
        }

        void compute() {
            cache = new b3SATCache();
            b3Transform relative = b3InvMulWorldTransforms(transformA, transformB);
            b3CollideHulls(manifold, 64, a, b, relative, cache);
            culling(relative);
        }

        void culling(b3Transform t) {
            Arrays.fill(faceA, 0);
            Arrays.fill(faceB, 0);
            Arrays.fill(edgeA, 0);
            Arrays.fill(edgeB, 0);
            seedA = seedB = probeA = probeB = keptA = keptB = sphereKeptA = sphereKeptB = 0;
            separationA = separationB = -Float.MAX_VALUE;
            gap = 0;
            probeApplied = false;
            separatedFeature = b3_invalidAxis;
            float speculative = 4 * B3_LINEAR_SLOP();
            b3Vec3 delta = b3Sub(b3TransformPoint(t, b.center), a.center);
            float distance = b3Length(delta);
            float radii = a.innerRadius + b.innerRadius;
            float radiusBound = radii - (B3_LINEAR_SLOP() + 0.001f * (distance + radii));
            gap = distance - radii;
            float[] dotA = new float[a.faceCount];
            float[] dotB = new float[b.faceCount];
            for (int i = 0; i < a.faceCount; ++i) {
                dotA[i] = b3Dot(a.planes[i].normal, delta);
                if (dotA[i] > dotA[seedA]) {
                    seedA = i;
                }
            }
            int[] vertex = new int[1];
            float seedSeparationA = faceSeparation(a, b, t, seedA, false, vertex);
            probeB = vertex[0];
            float floorA = b3MinFloat(seedSeparationA, speculative);
            for (int i = 0; i < a.faceCount; ++i) {
                if (dotA[i] - radiusBound < b3MaxFloat(floorA, separationA)) {
                    faceA[i] = 1;
                    continue;
                }
                faceA[i] = 2;
                float separation = faceSeparation(a, b, t, i, false, vertex);
                if (separation > separationA) {
                    separationA = separation;
                    probeB = vertex[0];
                    if (separation > speculative) {
                        separatedFeature = b3_faceAxisA;
                        return;
                    }
                }
            }
            b3Vec3 deltaB = b3Neg(b3InvRotateVector(t.q, delta));
            for (int i = 0; i < b.faceCount; ++i) {
                dotB[i] = b3Dot(b.planes[i].normal, deltaB);
                if (dotB[i] > dotB[seedB]) {
                    seedB = i;
                }
            }
            float seedSeparationB = faceSeparation(a, b, t, seedB, true, vertex);
            probeA = vertex[0];
            float floorB = b3MinFloat(b3MaxFloat(seedSeparationB, separationA), speculative);
            for (int i = 0; i < b.faceCount; ++i) {
                if (dotB[i] - radiusBound < b3MaxFloat(floorB, separationB)) {
                    faceB[i] = 1;
                    continue;
                }
                faceB[i] = 2;
                float separation = faceSeparation(a, b, t, i, true, vertex);
                if (separation > separationB) {
                    separationB = separation;
                    probeA = vertex[0];
                    if (separation > speculative) {
                        separatedFeature = b3_faceAxisB;
                        return;
                    }
                }
            }
            float maxFace = b3MaxFloat(separationA, separationB);
            if (bound == 1 || bound == 3) {
                float slack = radii - radiusBound;
                keptA = cullEdges(a, b3TransformPoint(t, b.center), maxFace + b.innerRadius - slack, edgeA);
                keptB = cullEdges(b, b3InvTransformPoint(t, a.center), maxFace + a.innerRadius - slack,
                        edgeB);
            } else {
                keptA = edgeA.length;
                keptB = edgeB.length;
                Arrays.fill(edgeA, 2);
                Arrays.fill(edgeB, 2);
            }
            sphereKeptA = keptA;
            sphereKeptB = keptB;
            int tests = keptB * ((keptA + 3) >> 2);
            probeApplied = (bound == 2 || bound == 3) && tests >= 10;
            if (probeApplied) {
                float threshold = maxFace - (0.1f * B3_LINEAR_SLOP() + 0.001f * b3AbsFloat(distance + radii));
                keptA = cullEdges(a, b3TransformPoint(t, b.points[probeB]), threshold, edgeA);
                keptB = cullEdges(b, b3InvTransformPoint(t, a.points[probeA]), threshold, edgeB);
            }
        }

        void draw(SampleOverlay.Sink sink) {
            edges(sink, transformA, a, edgeA, b3_colorOrange);
            edges(sink, transformB, b, edgeB, b3_colorDeepSkyBlue);
            if (showNormals) {
                normals(sink, transformA, a, faceA, seedA, b3_colorOrange);
                normals(sink, transformB, b, faceB, seedB, b3_colorDeepSkyBlue);
            }
            sink.line(b3TransformWorldPoint(transformA, a.center),
                    b3TransformWorldPoint(transformB, b.center), b3_colorWhite);
            if (showSpheres) {
                sink.sphere(transformA, new b3Sphere(a.center, a.innerRadius), b3_colorOrange);
                sink.sphere(transformB, new b3Sphere(b.center, b.innerRadius), b3_colorDeepSkyBlue);
            }
            if (probeApplied) {
                sink.point(b3TransformWorldPoint(transformA, a.points[probeA]), 12, b3_colorMagenta);
                sink.point(b3TransformWorldPoint(transformB, b.points[probeB]), 12, b3_colorMagenta);
            }
            for (int i = 0; i < manifold.pointCount; ++i) {
                b3Pos point = b3TransformWorldPoint(transformA, manifold.points[i].point);
                sink.point(point, 8, b3_colorRed);
                sink.line(point,
                        b3OffsetPos(point, b3MulSV(0.5f, b3RotateVector(transformA.q, manifold.normal))),
                        b3_colorYellow);
            }
            String[] text = {
                    "Vertices " + a.vertexCount + ", faces " + a.faceCount + ", edges " + edgeA.length,
                    "Center gap minus inscribed radii = " + gap,
                    "Faces A: tested " + count(faceA, 2) + ", culled " + count(faceA, 1) + ", separation "
                            + separationA,
                    "Faces B: tested " + count(faceB, 2) + ", culled " + count(faceB, 1) + ", separation "
                            + separationB,
                    "Separated feature " + separatedFeature + ", SAT type " + cache.type,
                    "Edges kept A " + keptA + "/" + edgeA.length + ", B " + keptB + "/" + edgeB.length,
                    "Edge pairs " + keptA * keptB + "/" + edgeA.length * edgeB.length,
                    "Sphere kept A " + sphereKeptA + ", B " + sphereKeptB + ", support probe "
                            + probeApplied };
            sink.text(new b3Pos(-5, 7, 0), String.join("\n", text), b3_colorWhite, 0.22f);
        }

        void edges(SampleOverlay.Sink sink, b3WorldTransform t, b3HullData hull, int[] states, int color) {
            for (int i = 0; i < hull.edgeCount; i += 2) {
                int state = states[i / 2];
                if (state == 1 && !showCulled) {
                    continue;
                }
                sink.line(b3TransformWorldPoint(t, hull.points[hull.edges[i].origin]),
                        b3TransformWorldPoint(t, hull.points[hull.edges[i + 1].origin]),
                        state == 2 ? color : state == 1 ? b3_colorSlateGray : b3_colorDimGray);
            }
        }

        void normals(SampleOverlay.Sink sink, b3WorldTransform t, b3HullData hull, int[] states, int seed,
                int color) {
            for (int i = 0; i < hull.faceCount; ++i) {
                if (states[i] == 0 || (states[i] == 1 && !showCulled)) {
                    continue;
                }
                b3Vec3 center = new b3Vec3();
                int count = 0;
                int first = hull.faces[i].edge;
                int edge = first;
                do {
                    center = b3Add(center, hull.points[hull.edges[edge].origin]);
                    ++count;
                    edge = hull.edges[edge].next;
                } while (edge != first);
                center = b3MulSV(1.0f / count, center);
                sink.line(b3TransformWorldPoint(t, center), b3TransformWorldPoint(t,
                        b3MulAdd(center, 0.4f * b3GetLengthUnitsPerMeter(), hull.planes[i].normal)),
                        i == seed ? b3_colorGold : states[i] == 2 ? color : b3_colorSlateGray);
            }
        }

        @Override
        public void close() {
            if (a != null) {
                b3DestroyHull(a);
            }
            if (b != null) {
                b3DestroyHull(b);
            }
            a = b = null;
        }
    }

    static float faceSeparation(b3HullData a, b3HullData b, b3Transform t, int face, boolean onB,
            int[] vertex) {
        b3Plane plane = (onB ? b : a).planes[face];
        b3HullData other = onB ? a : b;
        float separation = Float.MAX_VALUE;
        int best = 0;
        for (int i = 0; i < other.vertexCount; ++i) {
            b3Vec3 p = onB ? b3InvTransformPoint(t, other.points[i]) : b3TransformPoint(t, other.points[i]);
            float s = b3Dot(plane.normal, p) - plane.offset;
            if (s < separation) {
                separation = s;
                best = i;
            }
        }
        if (vertex != null) {
            vertex[0] = best;
        }
        return separation;
    }

    static boolean arcCanReach(float a, float b, float c, float bound) {
        float hi = b3MaxFloat(a, b);
        float lo = b3MinFloat(a, b);
        float u = lo - c * hi;
        float s = 1 - c * c;
        return hi >= bound || u >= 0 && (u * u >= (bound - hi) * (bound + hi) * s || s < 1e-4f);
    }

    static int cullEdges(b3HullData hull, b3Vec3 point, float bound, int[] states) {
        int kept = 0;
        for (int i = 0; i < hull.edgeCount; i += 2) {
            if (states[i / 2] == 1) {
                continue;
            }
            b3Plane p = hull.planes[hull.edges[i].face];
            b3Plane q = hull.planes[hull.edges[i + 1].face];
            boolean keep = arcCanReach(b3Dot(p.normal, point) - p.offset, b3Dot(q.normal, point) - q.offset,
                    hull.edgeCosines[i / 2], bound);
            states[i / 2] = keep ? 2 : 1;
            if (keep) {
                ++kept;
            }
        }
        return kept;
    }

    static int count(int[] states, int state) {
        int count = 0;
        for (int value : states) {
            if (value == state) {
                ++count;
            }
        }
        return count;
    }
}
