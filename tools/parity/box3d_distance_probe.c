// SPDX-License-Identifier: MIT

#include "box3d/collision.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static void PrintDistance(const char* label, b3DistanceOutput out, b3SimplexCache cache)
{
    printf("%s %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %d %d %d %08x",
           label, Bits(out.distance), Bits(out.pointA.x), Bits(out.pointA.y), Bits(out.pointA.z),
           Bits(out.pointB.x), Bits(out.pointB.y), Bits(out.pointB.z),
           Bits(out.normal.x), Bits(out.normal.y), Bits(out.normal.z), out.iterations,
           out.simplexCount, cache.count, Bits(cache.metric));
    for (int i = 0; i < cache.count; ++i)
    {
        printf(" %u %u", cache.indexA[i], cache.indexB[i]);
    }
    printf("\n");
}

static void PrintCast(const char* label, b3CastOutput out)
{
    printf("%s %d %08x %08x %08x %08x %08x %08x %08x %d\n", label, out.hit,
           Bits(out.fraction), Bits(out.point.x), Bits(out.point.y), Bits(out.point.z),
           Bits(out.normal.x), Bits(out.normal.y), Bits(out.normal.z), out.iterations);
}

static void PrintTOI(const char* label, b3TOIOutput out)
{
    printf("%s %d %08x %08x %08x %08x %08x %08x %08x %08x %d %d %d %d\n",
           label, out.state, Bits(out.fraction), Bits(out.distance),
           Bits(out.point.x), Bits(out.point.y), Bits(out.point.z),
           Bits(out.normal.x), Bits(out.normal.y), Bits(out.normal.z),
           out.distanceIterations, out.pushBackIterations, out.rootIterations, out.usedFallback);
}

int main(void)
{
    b3Vec3 a2[] = {{-1, -1, 0}, {1, -1, 0}, {1, 1, 0}, {-1, 1, 0}};
    b3Vec3 b2[] = {{2, -1, 0}, {2, 1, 0}};
    b3DistanceInput planar = {
        .proxyA = {a2, 4, 0}, .proxyB = {b2, 2, 0},
        .transform = b3Transform_identity, .useRadii = false,
    };
    b3SimplexCache cache = {0};
    b3DistanceOutput output = b3ShapeDistance(&planar, &cache, NULL, 0);
    PrintDistance("planar", output, cache);

    b3ShapeCastPairInput cast = {
        .proxyA = {a2, 4, 0}, .proxyB = {b2, 2, 0},
        .transform = b3Transform_identity, .translationB = {-2, 0, 0},
        .maxFraction = 1.0f, .canEncroach = false,
    };
    PrintCast("shapeCast", b3ShapeCast(&cast));

    b3Sphere fixedSphere = {{0, 0, 0}, 1.0f};
    b3Vec3 movingPoint[] = {{4, 0, 0}};
    b3ShapeCastInput sphereCast = {
        .proxy = {movingPoint, 1, 0.5f}, .translation = {-5, 0, 0},
        .maxFraction = 1.0f, .canEncroach = false,
    };
    PrintCast("sphereShapeCast", b3ShapeCastSphere(&fixedSphere, &sphereCast));

    b3Sweep sweep = {
        .localCenter = {0.25f, 0, 0}, .c1 = {1, 2, 3}, .c2 = {5, 2, 3},
        .q1 = b3Quat_identity, .q2 = b3MakeQuatFromAxisAngle(b3Vec3_axisZ, 0.5f * B3_PI),
    };
    b3Transform sweepTransform = b3GetSweepTransform(&sweep, 0.5f);
    printf("sweep %08x %08x %08x %08x %08x %08x %08x\n",
           Bits(sweepTransform.p.x), Bits(sweepTransform.p.y), Bits(sweepTransform.p.z),
           Bits(sweepTransform.q.v.x), Bits(sweepTransform.q.v.y), Bits(sweepTransform.q.v.z), Bits(sweepTransform.q.s));

    b3Vec3 tetra[] = {{1, 0, -0.5f}, {-1, 0, -0.5f}, {0, 1, 0.5f}, {0, -1, 0.5f}};
    b3Vec3 axis = b3Normalize((b3Vec3){1, 2, 3});
    b3DistanceInput rotated = {
        .proxyA = {tetra, 4, 0}, .proxyB = {tetra, 4, 0},
        .transform = {{4, 0.25f, -0.5f}, b3MakeQuatFromAxisAngle(axis, 0.35f)},
        .useRadii = false,
    };
    cache = (b3SimplexCache){0};
    output = b3ShapeDistance(&rotated, &cache, NULL, 0);
    PrintDistance("rotated", output, cache);

    b3Vec3 pa[] = {{0, 0, 0}};
    b3Vec3 pb[] = {{3, 0, 0}};
    b3DistanceInput radii = {
        .proxyA = {pa, 1, 0.5f}, .proxyB = {pb, 1, 0.75f},
        .transform = b3Transform_identity, .useRadii = true,
    };
    cache = (b3SimplexCache){0};
    output = b3ShapeDistance(&radii, &cache, NULL, 0);
    PrintDistance("radii", output, cache);
    output = b3ShapeDistance(&radii, &cache, NULL, 0);
    PrintDistance("radiiWarm", output, cache);

    b3DistanceInput overlap = {
        .proxyA = {tetra, 4, 0}, .proxyB = {tetra, 4, 0},
        .transform = {{0.1f, -0.1f, 0.05f}, b3Quat_identity}, .useRadii = false,
    };
    cache = (b3SimplexCache){0};
    output = b3ShapeDistance(&overlap, &cache, NULL, 0);
    PrintDistance("overlap", output, cache);

    b3TOIInput toi = {
        .proxyA = {a2, 4, 0}, .proxyB = {b2, 2, 0},
        .sweepA = {b3Vec3_zero, b3Vec3_zero, b3Vec3_zero, b3Quat_identity, b3Quat_identity},
        .sweepB = {b3Vec3_zero, b3Vec3_zero, {-2, 0, 0}, b3Quat_identity, b3Quat_identity},
        .maxFraction = 1.0f,
    };
    PrintTOI("toiBasic", b3TimeOfImpact(&toi));

    b3Vec3 onePoint[] = {{0, 0, 0}};
    b3TOIInput toiOverlap = {
        .proxyA = {onePoint, 1, 1}, .proxyB = {onePoint, 1, 1},
        .sweepA = {b3Vec3_zero, b3Vec3_zero, b3Vec3_zero, b3Quat_identity, b3Quat_identity},
        .sweepB = {b3Vec3_zero, b3Vec3_zero, b3Vec3_zero, b3Quat_identity, b3Quat_identity},
        .maxFraction = 1.0f,
    };
    PrintTOI("toiOverlap", b3TimeOfImpact(&toiOverlap));

    b3TOIInput toiSeparated = {
        .proxyA = {onePoint, 1, 0.5f}, .proxyB = {onePoint, 1, 0.5f},
        .sweepA = {b3Vec3_zero, b3Vec3_zero, b3Vec3_zero, b3Quat_identity, b3Quat_identity},
        .sweepB = {b3Vec3_zero, {4, 0, 0}, {6, 0, 0}, b3Quat_identity, b3Quat_identity},
        .maxFraction = 1.0f,
    };
    PrintTOI("toiSeparated", b3TimeOfImpact(&toiSeparated));

    b3TOIInput toiRotated = {
        .proxyA = {tetra, 4, 0.1f}, .proxyB = {tetra, 4, 0.15f},
        .sweepA = {b3Vec3_zero, b3Vec3_zero, b3Vec3_zero, b3Quat_identity, b3Quat_identity},
        .sweepB = {b3Vec3_zero, {4, 0.3f, -0.2f}, {-1, 0.2f, 0.1f}, b3Quat_identity,
                   b3MakeQuatFromAxisAngle(axis, 1.0f)},
        .maxFraction = 1.0f,
    };
    PrintTOI("toiRotated", b3TimeOfImpact(&toiRotated));
    return 0;
}
