#pragma once

#include "broad_phase.h"
#include "parallel_for.h"
#include "physics_world.h"
#include "solver.h"
#include "platform.h"

static void RunPairTasks(b3StepContext* context)
{
    b3AtomicStoreInt(&context->pendingCount, context->batchTaskCount);
    for (int i = 0; i < context->batchTaskCount; ++i)
    {
        b3Task* task = context->tasks + context->batchTaskBase + i;
        task->fcn(task->context);
    }
    b3ResetTaskBatch(context);
}

// Exercise just the pair stages. A full world step would also update contacts.
static void UpdatePairs(b3World* world)
{
    b3StepContext* context = world->stepContext;
    context->world = world;
    b3ResetTaskBatch(context);
    if (b3BeginPairs(world))
    {
        RunPairTasks(context);
        b3StageSelfPairs(world);
        RunPairTasks(context);
        b3EndPairs(world);
        context->tasks[0].fcn(context->tasks[0].context);
        context->treeStaged = false;
    }
}
