// SPDX-License-Identifier: MIT

#include "box3d/math_functions.h"
#include "box3d/base.h"
#include "aabb.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t Bits(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return bits;
}

static void PrintVec(const char* label, b3Vec3 value)
{
    printf("%s %08x %08x %08x\n", label, Bits(value.x), Bits(value.y), Bits(value.z));
}

int main(void)
{
    b3Version version = b3GetVersion();
    printf("version %d %d %d %d\n", version.major, version.minor, version.revision, b3IsDoublePrecision());

    printf("constants %d %d %08x\n", B3_GYROSCOPIC_ITERATIONS, B3_MAX_MESH_CONTACT_TRIANGLES, Bits(B3_PARALLEL_EDGE_TOL));

    float atanInputs[][2] = {
        {1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f}, {0.0f, -1.0f},
        {0.0f, 0.0f}, {0.75f, -0.25f}, {-0.33f, 0.91f},
    };
    for (int i = 0; i < 7; ++i)
    {
        printf("atan %d %08x\n", i, Bits(b3Atan2(atanInputs[i][0], atanInputs[i][1])));
    }

    float angles[] = {-10.0f * B3_PI, -3.25f, -1.0f, 0.0f, 0.5f * B3_PI, 2.75f, 10.0f * B3_PI};
    for (int i = 0; i < 7; ++i)
    {
        b3CosSin cs = b3ComputeCosSin(angles[i]);
        printf("cs %d %08x %08x %08x\n", i, Bits(cs.cosine), Bits(cs.sine), Bits(b3UnwindAngle(angles[i])));
    }

    b3Vec3 axis = b3Normalize((b3Vec3){-0.75f, 0.5f, 1.0f});
    b3Transform a = {{-2.0f, 3.0f, 0.0f}, b3Quat_identity};
    b3Transform b = {{1.0f, 0.0f, 0.0f}, b3MakeQuatFromAxisAngle(axis, B3_PI)};
    b3Vec3 point = {2.0f, 2.0f, 2.0f};
    PrintVec("transformNested", b3TransformPoint(b, b3TransformPoint(a, point)));
    PrintVec("transformMul", b3TransformPoint(b3MulTransforms(b, a), point));

    b3Quat between = b3ComputeQuatBetweenUnitVectors(b3Vec3_axisX, (b3Vec3){0.0f, -1.0f, 0.0f});
    printf("between %08x %08x %08x %08x\n", Bits(between.v.x), Bits(between.v.y), Bits(between.v.z), Bits(between.s));

    b3Matrix3 matrix = {{3.0f, 1.0f, -1.0f}, {-1.0f, 3.0f, 1.0f}, {1.0f, -1.0f, 3.0f}};
    b3Matrix3 inverse = b3InvertMatrix(matrix);
    PrintVec("inverseX", inverse.cx);
    PrintVec("inverseY", inverse.cy);
    PrintVec("inverseZ", inverse.cz);

    b3AABB box = {{-2.0f, -1.0f, -3.0f}, {4.0f, 5.0f, 7.0f}};
    PrintVec("aabbCenter", b3AABB_Center(box));
    printf("aabbArea %08x\n", Bits(b3AABB_Area(box)));

    b3SegmentDistanceResult segment = b3SegmentDistance(
        (b3Vec3){-1.0f, 0.0f, 0.0f}, (b3Vec3){1.0f, 0.0f, 0.0f},
        (b3Vec3){0.0f, -1.0f, 0.0f}, (b3Vec3){0.0f, 1.0f, 0.0f});
    printf("segment %08x %08x\n", Bits(segment.fraction1), Bits(segment.fraction2));
    PrintVec("segmentP1", segment.point1);
    PrintVec("segmentP2", segment.point2);
    b3AABB rayBox = {{-2.0f, -1.0f, -3.0f}, {2.0f, 1.0f, 3.0f}};
    b3Vec3 rayStarts[] = {{-5.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f},
                          {-5.0f, 2.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {5.0f, 0.0f, 0.0f}};
    b3Vec3 rayEnds[] = {{5.0f, 0.0f, 0.0f}, {5.0f, 0.0f, 0.0f},
                        {5.0f, 2.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {5.0f, 0.0f, 0.0f}};
    for (int i = 0; i < 5; ++i)
    {
        float minFraction = -1.0f, maxFraction = -1.0f;
        bool hit = b3RayCastAABB(rayBox, rayStarts[i], rayEnds[i], &minFraction, &maxFraction);
        printf("aabbRay %d %d %08x %08x\n", i, hit, Bits(minFraction), Bits(maxFraction));
    }
    return 0;
}
