// Port of the slab sweep in Box3D 804557e test/test_hull.c, with full hull hashes.
#include "box3d/box3d.h"
#include <inttypes.h>
#include <stdio.h>

static float sample(uint32_t* state)
{
    *state = *state * 1664525u + 1013904223u;
    return (float)(*state >> 8) / 16777216.0f;
}

int main(void)
{
    float widths[] = {2e-5f, 4e-5f, 8e-5f, 1e-4f, 1.5e-4f, 2e-4f, 3e-4f, 1e-3f, 5e-3f, 0.05f, 0.2f, 1.0f};
    b3Vec3 points[400];
    for (int i = 0; i < 12; ++i)
    {
        int count = widths[i] < 0.01f ? 400 : 40;
        for (uint32_t seed = 1; seed <= 40; ++seed)
        {
            uint32_t state = seed;
            for (int j = 0; j < count; ++j)
            {
                points[j].x = sample(&state) * 10 - 5;
                points[j].y = (sample(&state) - 0.5f) * widths[i];
                points[j].z = sample(&state) * 10 - 5;
            }
            b3HullData* hull = b3CreateHull(points, count, B3_MAX_HULL_VERTICES);
            printf("%d %u %016" PRIx64 "\n", i, seed, hull == NULL ? UINT64_C(0) : hull->hash);
            if (hull != NULL)
            {
                b3DestroyHull(hull);
            }
        }
    }
}
