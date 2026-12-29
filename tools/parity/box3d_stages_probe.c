// Task batches and solver state from erincatto/box3d 804557e.
#include "box3d/box3d.h"
#include <stdio.h>
#include <string.h>

static void value(float x)
{
    uint32_t bits;
    memcpy(&bits, &x, sizeof(bits));
    printf(" %08x", bits);
}

static void trace(int workers, int bodies, bool push)
{
    b3WorldDef def = b3DefaultWorldDef();
    def.workerCount = workers;
    b3WorldId world = b3CreateWorld(&def);
    b3BodyDef bd = b3DefaultBodyDef();
    b3ShapeDef shape = b3DefaultShapeDef();
    b3Sphere sphere = {{0}, 1};
    b3BodyId body = b3CreateBody(world, &bd);
    b3CreateSphereShape(body, &shape, &sphere);
    if (bodies > 1)
    {
        b3ShapeDef sensor = b3DefaultShapeDef();
        sensor.isSensor = true;
        b3CreateSphereShape(body, &sensor, &sphere);
    }
    for (int i = 0; i < bodies; ++i)
    {
        bd.type = b3_dynamicBody;
        bd.position.x = 3.0f * i;
        bd.position.y = bodies == 1 ? 4.0f : 1.99f;
        bd.isBullet = i == 1;
        bd.linearVelocity.x = i == 1 ? 100.0f : 0.0f;
        body = b3CreateBody(world, &bd);
        b3CreateSphereShape(body, &shape, &sphere);
    }
    for (int step = 0; step < 4; ++step)
    {
        printf("%d %d %d %d", workers, bodies, push, step);
        float dt = step == 2 ? 0.0f : 1.0f / 60;
        if (push)
        {
            b3World_Step(world, dt, 4);
        }
        else
        {
            b3TaskBatch batch = b3World_BeginStep(world, dt, 4);
            while (batch.count)
            {
                printf(" /");
                for (int i = 0; i < batch.count; ++i)
                {
                    const b3Task* task = batch.tasks + i;
                    printf("%d%s", task->type, task->deferred ? "*" : "");
                    task->fcn(task->context);
                }
                for (int i = 0; i < batch.joinCount; ++i)
                {
                    printf("+%d", batch.joinTasks[i].type);
                }
                batch = b3World_ContinueStep(world);
            }
        }
        b3Counters c = b3World_GetCounters(world);
        printf(" %d %d %d", c.taskCount, c.enqueueCount, c.contactCount);
        value(b3Body_GetPosition(body).y);
        value(b3Body_GetLinearVelocity(body).y);
        printf("\n");
    }
    b3DestroyWorld(world);
}

int main(void)
{
    for (int workers = 1; workers <= 4; workers += 3)
    {
        int sizes[] = {0, 1, 2, 25};
        for (int i = 0; i < 4; ++i)
        {
            trace(workers, sizes[i], false);
            trace(workers, sizes[i], true);
        }
    }
}
