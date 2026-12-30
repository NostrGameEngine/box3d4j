package org.ngengine.box3d4j;

import static org.ngengine.box3d4j.B3.B3_HUGE;
import static org.ngengine.box3d4j.B3.B3_LINEAR_SLOP;
import static org.ngengine.box3d4j.B3.B3_PI;
import static org.ngengine.box3d4j.B3.b3AABB_Center;
import static org.ngengine.box3d4j.B3.b3AABB_Extents;
import static org.ngengine.box3d4j.B3.b3AbsFloat;
import static org.ngengine.box3d4j.B3.b3ComputeCosSin;
import static org.ngengine.box3d4j.B3.b3CreateComplexHull;
import static org.ngengine.box3d4j.B3.b3CreateCylinder;
import static org.ngengine.box3d4j.B3.b3CreateRock;
import static org.ngengine.box3d4j.B3.b3DestroyHull;
import static org.ngengine.box3d4j.B3.b3Length;
import static org.ngengine.box3d4j.B3.b3MaxFloat;
import static org.ngengine.box3d4j.B3.b3MulSV;
import static org.ngengine.box3d4j.B3.b3MulSub;
import static org.ngengine.box3d4j.B3.b3RotateVector;
import static org.ngengine.box3d4j.B3.b3ShapeDistance;
import static org.ngengine.box3d4j.B3.b3Vec3_axisX;
import static org.ngengine.box3d4j.B3.b3_invalidAxis;

/**
 * Sample-module access to the engine's internal SAT query, mirroring shared/sat_benchmark.c.
 */
public final class SampleSatBenchmark implements AutoCloseable {
    public static final int PAIR_COUNT = 1000;
    public final b3HullData hullA;
    public final b3HullData hullB;
    public final b3Transform[] transforms = new b3Transform[PAIR_COUNT];
    private final b3SimplexCache[] caches = new b3SimplexCache[PAIR_COUNT];
    private final float innerRadiusA;
    private final float innerRadiusB;
    public final float targetDistance = 0.5f * 4.0f * B3_LINEAR_SLOP();
    public float maxPlacementError;
    private final b3DistanceInput input = new b3DistanceInput();

    public SampleSatBenchmark(int typeA, int typeB) {
        if (typeA < 0 || typeA > 2 || typeB < 0 || typeB > 2) {
            throw new IllegalArgumentException("invalid hull type");
        }
        hullA = hull(typeA);
        hullB = hull(typeB);
        innerRadiusA = hullA.innerRadius;
        innerRadiusB = hullB.innerRadius;
        input.proxyA = new b3ShapeProxy(hullA.points, hullA.vertexCount, 0);
        input.proxyB = new b3ShapeProxy(hullB.points, hullB.vertexCount, 0);
        input.useRadii = false;
        float tolerance = 0.01f * targetDistance;
        float reach = radius(hullA) + radius(hullB) + 0.5f;
        Random random = new Random();
        for (int i = 0; i < PAIR_COUNT; ++i) {
            b3Quat q = random.quaternion();
            b3Vec3 direction = b3RotateVector(random.quaternion(), b3Vec3_axisX);
            b3Transform transform = new b3Transform(b3MulSV(reach, direction), q);
            b3SimplexCache cache = new b3SimplexCache();
            float error = 0;
            for (int iteration = 0; iteration < 20; ++iteration) {
                input.transform = transform;
                b3DistanceOutput output = b3ShapeDistance(input, cache, null, 0);
                error = output.distance - targetDistance;
                if (b3AbsFloat(error) < tolerance) {
                    break;
                }
                transform.p = b3MulSub(transform.p, error, output.normal);
            }
            transforms[i] = transform;
            caches[i] = cache;
            maxPlacementError = b3MaxFloat(maxPlacementError, b3AbsFloat(error));
        }
    }

    public void enableInscribedSphere(boolean enabled) {
        hullA.innerRadius = enabled ? innerRadiusA : -B3_HUGE();
        hullB.innerRadius = enabled ? innerRadiusB : -B3_HUGE();
    }

    public Result run(int repeatCount, boolean warmStart) {
        if (repeatCount < 1) {
            throw new IllegalArgumentException("repeat count must be positive");
        }
        float distance = 0;
        float separation = 0;
        int iterations = 0;
        int earlyReturns = 0;
        long start = System.nanoTime();
        for (int repeat = 0; repeat < repeatCount; ++repeat) {
            for (int i = 0; i < PAIR_COUNT; ++i) {
                input.transform = transforms[i];
                b3SimplexCache cache = warmStart ? copy(caches[i]) : new b3SimplexCache();
                b3DistanceOutput output = b3ShapeDistance(input, cache, null, 0);
                distance += output.distance;
                iterations += output.iterations;
            }
        }
        long distanceNanos = System.nanoTime() - start;
        B3HullSAT.Query query = new B3HullSAT.Query();
        start = System.nanoTime();
        for (int repeat = 0; repeat < repeatCount; ++repeat) {
            for (int i = 0; i < PAIR_COUNT; ++i) {
                B3HullSAT.compute(query, hullA, hullB, transforms[i], true);
                B3HullSAT.Axis face = query.faceA.separation > query.faceB.separation ? query.faceA
                        : query.faceB;
                separation += query.edge.separation > face.separation ? query.edge.separation
                        : face.separation;
                if (query.separatedFeature != b3_invalidAxis) {
                    ++earlyReturns;
                }
            }
        }
        long satNanos = System.nanoTime() - start;
        int count = repeatCount * PAIR_COUNT;
        return new Result(count, distance / count, separation / count, (float) iterations / count,
                earlyReturns, distanceNanos / (1000.0 * count), satNanos / (1000.0 * count));
    }

    public b3DistanceOutput distance(int pair) {
        if (pair < 0 || pair >= PAIR_COUNT) {
            throw new IllegalArgumentException("invalid pair");
        }
        input.transform = transforms[pair];
        return b3ShapeDistance(input, new b3SimplexCache(), null, 0);
    }

    public b3SimplexCache cache(int pair) {
        return copy(caches[pair]);
    }

    @Override
    public void close() {
        b3DestroyHull(hullA);
        b3DestroyHull(hullB);
    }

    private static b3SimplexCache copy(b3SimplexCache source) {
        b3SimplexCache result = new b3SimplexCache();
        result.metric = source.metric;
        result.count = source.count;
        System.arraycopy(source.indexA, 0, result.indexA, 0, 4);
        System.arraycopy(source.indexB, 0, result.indexB, 0, 4);
        return result;
    }

    private static b3HullData hull(int type) {
        if (type == 0) {
            return b3CreateComplexHull(0.5f);
        }
        if (type == 1) {
            return b3CreateRock(0.5f);
        }
        if (type == 2) {
            return b3CreateCylinder(1, 0.1f, -0.5f, 32);
        }
        throw new IllegalArgumentException("invalid hull type");
    }

    private static float radius(b3HullData hull) {
        return b3Length(b3AABB_Center(hull.aabb)) + b3Length(b3AABB_Extents(hull.aabb));
    }

    public static final class Result {
        public final int queryCount;
        public final int earlyReturnCount;
        public final float averageDistance;
        public final float averageSeparation;
        public final float averageIterations;
        public final double distanceMicros;
        public final double satMicros;

        Result(int count, float distance, float separation, float iterations, int early, double gjk,
                double sat) {
            queryCount = count;
            averageDistance = distance;
            averageSeparation = separation;
            averageIterations = iterations;
            earlyReturnCount = early;
            distanceMicros = gjk;
            satMicros = sat;
        }
    }

    private static final class Random {
        int seed = 1234;

        float range(float low, float high) {
            int x = seed;
            x ^= x << 13;
            x ^= x >>> 17;
            x ^= x << 5;
            seed = x;
            float r = (float) (x & 32767) / 32767;
            return (high - low) * r + low;
        }

        b3Quat quaternion() {
            float u1 = range(0, 1);
            float u2 = range(0, 2 * B3_PI);
            float u3 = range(0, 2 * B3_PI);
            float a = (float) StrictMath.sqrt(1 - u1);
            float b = (float) StrictMath.sqrt(u1);
            b3CosSin c2 = b3ComputeCosSin(u2);
            b3CosSin c3 = b3ComputeCosSin(u3);
            return new b3Quat(new b3Vec3(a * c2.sine, a * c2.cosine, b * c3.sine), b * c3.cosine);
        }
    }
}
