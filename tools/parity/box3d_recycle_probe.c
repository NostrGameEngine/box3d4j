// Exercise a full packet and a partial packet with independent simultaneous impacts.
#include "box3d/box3d.h"
#include <stdio.h>
#include <string.h>

static unsigned bits(float x)
{
    unsigned result;
    memcpy(&result, &x, sizeof(result));
    return result;
}

int main(void)
{
    for (int kind = 0; kind < 9; ++kind)
    {
        b3WorldDef wd = b3DefaultWorldDef();
        wd.enableSleep = false;
        b3WorldId world = b3CreateWorld(&wd);
        if (kind >= 6)
        {
            b3World_SetContactRecycleDistance(world, 0);
        }
        b3BodyDef bd = b3DefaultBodyDef();
        b3BodyId ground = b3CreateBody(world, &bd);
        b3ShapeDef sd = b3DefaultShapeDef();
        b3BoxHull box = b3MakeBoxHull(50, 0.5f, 50);
        b3MeshData* mesh = NULL;
        b3HeightFieldData* field = NULL;
        if (kind % 3 == 0)
        {
            b3CreateHullShape(ground, &sd, &box.base);
        }
        else if (kind % 3 == 1)
        {
            mesh = b3CreateGridMesh(16, 16, 2, 1, true);
            b3CreateMeshShape(ground, &sd, mesh, (b3Vec3){1, 1, 1});
        }
        else
        {
            field = b3CreateGrid(17, 17, (b3Vec3){2, 1, 2}, false);
            b3CreateHeightFieldShape(ground, &sd, field);
        }
        b3BoxHull cube = b3MakeBoxHull(0.2f, 0.2f, 0.2f);
        b3BodyId bodies[11];
        for (int i = 0; i < 11; ++i)
        {
            bd.type = b3_dynamicBody;
            float x = i * 2 + (kind % 3 == 2 ? 0.25f : -9.75f);
            float y = kind < 6 ? 2 : kind == 6 ? 0.699f : 0.199f;
            bd.position = (b3Pos){x, y, 0.25f};
            bd.linearVelocity.y = kind < 6 ? -240 + 3 * i : 0;
            bodies[i] = b3CreateBody(world, &bd);
            b3Sphere sphere = {{0}, 0.2f};
            if (kind < 3)
            {
                b3CreateSphereShape(bodies[i], &sd, &sphere);
            }
            else
            {
                b3CreateHullShape(bodies[i], &sd, &cube.base);
            }
        }
        for (int step = 0; step < 32; ++step)
        {
            b3World_Step(world, step == 9 ? 0 : 1.0f / 60, 4);
            b3Counters c = b3World_GetCounters(world);
            printf("%d %d %d %d %d %d %d", kind, step, c.contactCount, c.recycledContactCount,
                   c.awakeContactCount, c.satCallCount, c.satCacheHitCount);
            for (int i = 0; i < B3_MAX_MANIFOLDS; ++i)
            {
                printf(" %d", c.manifoldCounts[i]);
            }
            for (int i = 0; i < 11; ++i)
            {
                b3Pos p = b3Body_GetPosition(bodies[i]);
                b3Vec3 v = b3Body_GetLinearVelocity(bodies[i]);
                printf(" %08x %08x", bits(p.y), bits(v.y));
            }
            puts("");
        }
        b3DestroyWorld(world);
        if (mesh != NULL)
        {
            b3DestroyMesh(mesh);
        }
        if (field != NULL)
        {
            b3DestroyHeightField(field);
        }
    }
}
