// Release-size current native benchmarks. Link shared/benchmarks.c, human.c and utils.c.
#include "box3d/box3d.h"
#include "benchmarks.h"
#include "body.h"
#include "physics_world.h"
#include <stdint.h>
#include <stdio.h>

static void WriteFrame(b3WorldId id, int frame)
{
    b3World* world = b3GetWorldFromId(id);
    b3Counters c = b3World_GetCounters(id);
    int header[] = {frame, c.bodyCount, c.shapeCount, c.jointCount, c.contactCount,
        b3World_GetAwakeBodyCount(id)};
    fwrite(header, sizeof(header), 1, stdout);
    for (int i = 0; i < world->bodies.count; ++i)
    {
        if (world->bodies.data[i].id == -1) continue;
        b3BodyId body = b3MakeBodyId(world, i);
        b3WorldTransform transform = b3Body_GetTransform(body);
        b3Vec3 v = b3Body_GetLinearVelocity(body), w = b3Body_GetAngularVelocity(body);
        b3MassData mass = b3Body_GetMassData(body);
        fwrite(&transform, 28, 1, stdout);
        fwrite(&v, 12, 1, stdout);
        fwrite(&w, 12, 1, stdout);
        fwrite(&mass.mass, 4, 1, stdout);
        fwrite(&mass.center, 12, 1, stdout);
        fwrite(&mass.inertia, 36, 1, stdout);
    }
}

int main(void)
{
    for (int scene = 0; scene < 4; ++scene)
    {
        b3WorldDef def = b3DefaultWorldDef();
        def.workerCount = 1;
        b3WorldId world = b3CreateWorld(&def);
        if (scene == 0) CreateMeshDropBenchmark(world);
        else if (scene == 1) CreateSpinner(world);
        else if (scene == 2) CreateSleep(world);
        else CreateVillage(world);
        for (int frame = 0; frame <= 180; ++frame)
        {
            if (frame == 0 || frame == 1 || frame == 10 || frame == 60 || frame == 180) WriteFrame(world, frame);
            if (scene == 2) StepSleep(world, frame);
            if (scene == 3) StepVillage(world, frame);
            b3World_Step(world, 1.0f / 60.0f, 4);
        }
        b3DestroyWorld(world);
        if (scene == 0) DestroyMeshDropBenchmark();
        else if (scene == 1) DestroySpinner();
        else if (scene == 3) DestroyVillage();
    }
    return ferror(stdout) ? 1 : 0;
}
