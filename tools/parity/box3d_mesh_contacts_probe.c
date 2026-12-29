// Mesh geometry and contact oracle from erincatto/box3d 804557e.
#include "box3d/box3d.h"
#include <inttypes.h>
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

static void run(int scene, b3MeshData* data)
{
    b3Mesh mesh = {.data = data, .scale = {1, 1, 1}};
    b3BoxHull box = b3MakeCubeHull(0.5f);
    b3Sphere sphere = {{0}, 0.5f};
    b3Vec3 centers[] = {{0, 0.495f, 0}, {0.25f, 0.51f, 0.25f}, {0.02f, 0.4f, -0.02f},
                        {0.35f, 0.495f, 0.45f}, {1.1f, 0.25f, 1.1f}, {1.45f, 0.1f, 0},
                        {0, 1.49f, 0}, {0, 4, 0}, {0.5f, 0.3f, 0.5f}, {0, 0, 0}};
    printf("mesh %d %d %d %d %d %016" PRIx64 "\n", scene, data->byteCount, data->edgeAngleOffset,
           data->vertexFlagOffset, data->vertexRingOffset, data->hash);
    for (int pose = 0; pose < 10; ++pose)
    {
        mesh.scale = pose == 3 ? (b3Vec3){-1.25f, 1.5f, 0.75f} : (b3Vec3){1, 1, 1};
        b3Transform xf = b3Transform_identity;
        xf.p = centers[pose];
        if (pose == 3 || pose == 8)
        {
            xf.q = (b3Quat){{0, 0, 0.28f}, 0.96f};
        }
        int capacity = pose == 5 ? 1 : 8;
        for (int mode = 0; mode < 8; ++mode)
        {
            b3Manifold out[8];
            int count = mode & 1 ? b3CollideMeshAndHull(out, capacity, &mesh, &box.base, xf, mode & 2, mode & 4)
                                 : b3CollideMeshAndSphere(out, capacity, &mesh, &sphere, xf, mode & 2, mode & 4);
            printf("%d %d %d %d", scene, pose, mode, count);
            for (int i = 0; i < count; ++i)
            {
                vector(out[i].normal);
                printf(" %d", out[i].pointCount);
                for (int j = 0; j < out[i].pointCount; ++j)
                {
                    const b3ManifoldPoint* p = out[i].points + j;
                    vector(p->anchorA);
                    vector(p->anchorB);
                    value(p->separation);
                    printf(" %u %d %d %d", p->featureId, p->triangleIndex, p->triangleFeature, p->meshFlags);
                }
            }
            printf("\n");
        }
    }
    b3DestroyMesh(data);
}

int main(void)
{
    run(0, b3CreateGridMesh(3, 3, 1, 1, true));
    run(1, b3CreateBoxMesh((b3Vec3){0}, (b3Vec3){1, 1, 1}, true));
    run(2, b3CreateHollowBoxMesh((b3Vec3){0}, (b3Vec3){0.4f, 0.4f, 0.4f}));
    run(3, b3CreateGridMesh(4, 4, 0.5f, 1, false));
    run(4, b3CreateWaveMesh(9, 9, 0.25f, 0.4f, 1.5f, 1.25f));
    run(5, b3CreateGridMesh(12, 12, 0.1f, 1, true));
    for (int i = 0; i < 3; ++i)
    {
        b3HeightFieldData* field = i == 0 ? b3CreateGrid(4, 5, (b3Vec3){1, 1, 1}, false)
                : b3CreateWave(9, 10, (b3Vec3){1, 2, 1}, 0.4f, 0.7f, i == 2);
        printf("height %d %d %d %016" PRIx64 "\n", i, field->byteCount, field->vertexFlagOffset, field->hash);
        b3DestroyHeightField(field);
    }
}
