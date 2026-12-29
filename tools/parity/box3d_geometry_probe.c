// SPDX-License-Identifier: MIT
// Geometry signatures and behavior from erincatto/box3d 804557e.
#include "box3d/box3d.h"
#include <stdio.h>
#include <string.h>

static void value(float x)
{
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    printf(" %08x", bits);
}

static void vector(b3Vec3 v)
{
    value(v.x);
    value(v.y);
    value(v.z);
}

static void hulls(void)
{
    const b3Point2D input[] = {
        {{2, 0}, 0, 6}, {{1, 0}, 0, 4}, {{0, 0}, -0.02f, 9}, {{0, 0}, 0, 1},
        {{0.0005f, 0}, 0, 2}, {{2, 1}, 0, 0}, {{0, 1}, 0, 7}, {{1, 0.5f}, 0, 3},
        {{1, 1}, 0, 8}, {{2, 0}, -0.001f, 5}
    };
    for (int count = 5; count <= 10; count += 5)
    {
        for (int flags = 0; flags < 8; ++flags)
        {
            b3Point2D points[10], hull[20];
            memcpy(points, input, sizeof(input));
            int size = b3Hull2D(points, count, hull, flags);
            printf("hull %d %d %d", count, flags, size);
            for (int j = 0; j < size; ++j)
            {
                printf(" %d", hull[j].originalIndex);
                value(hull[j].p.x);
                value(hull[j].p.y);
                value(hull[j].separation);
            }
            puts("");
        }
    }
}

static void triangle(int sample, b3Vec3 a, b3Vec3 b, b3Vec3 c, bool speculative)
{
    b3BoxHull box = b3MakeCubeHull(1.0f);
    b3SATCache cache = {0};
    for (int pass = 0; pass < 2; ++pass)
    {
        b3LocalManifoldPoint points[8] = {0};
        b3LocalManifold m = {.points = points};
        b3CollideTriangleAndHull(&m, 8, a, b, c, &box.base, &cache, speculative);
        printf("triangle %d %d %d %d %d %d %d %d", sample, pass, m.pointCount, m.feature,
               cache.type, cache.indexA, cache.indexB, cache.hit);
        value(cache.separation);
        vector(m.normal);
        for (int j = 0; j < m.pointCount; ++j)
        {
            vector(points[j].point);
            value(points[j].separation);
            b3FeaturePair pair = points[j].pair;
            printf(" %d %d %d %d", pair.owner1, pair.index1, pair.owner2, pair.index2);
        }
        puts("");
    }
}

int main(void)
{
    hulls();
    float heights[] = {-0.8f, -1.002f, -1.012f, -1.012f, -1.2f, 0.8f};
    for (int i = 0; i < 6; ++i)
    {
        float y = heights[i];
        triangle(i, (b3Vec3){-3, y, -3}, (b3Vec3){0, y, 3}, (b3Vec3){3, y, -3}, i == 3);
    }
    // A clipped hull face that crosses a triangle edge.
    triangle(6, (b3Vec3){-0.1875f, 1.59375f, -1.71875f}, (b3Vec3){-1.46875f, -0.34375f, 1.5625f},
             (b3Vec3){-1.125f, -0.90625f, 1.6875f}, true);
    return 0;
}
