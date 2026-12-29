#include <box3d/box3d.h>
#include "physics_world.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc, char** argv)
{
    if (argc == 3 && strcmp(argv[1], "validate") == 0)
    {
        b3Recording* recording = b3LoadRecordingFromFile(argv[2]);
        if (recording == NULL) return 3;
        bool ok = b3ValidateReplay(b3Recording_GetData(recording), b3Recording_GetSize(recording), 4);
        b3DestroyRecording(recording);
        printf("%d\n", ok ? 1 : 0);
        return ok ? 0 : 4;
    }
    if (argc != 4) return 1;

    int targetIndex = atoi(argv[2]);
    int targetGeneration = atoi(argv[3]);
    if (targetIndex < 1 || targetIndex > B3_MAX_WORLDS || targetGeneration < 0) return 1;

    b3WorldDef worldDef = b3DefaultWorldDef();
    worldDef.gravity = (b3Vec3){0.0f, 0.0f, 0.0f};
    b3WorldId holders[B3_MAX_WORLDS] = {0};
    for (int i = 1; i < targetIndex; ++i) holders[i - 1] = b3CreateWorld(&worldDef);
    for (int i = 0; i < targetGeneration; ++i)
    {
        b3WorldId burn = b3CreateWorld(&worldDef);
        b3DestroyWorld(burn);
    }
    b3WorldId world = b3CreateWorld(&worldDef);

    b3BodyDef bodyDef = b3DefaultBodyDef();
    bodyDef.type = b3_dynamicBody;
    b3ShapeDef shapeDef = b3DefaultShapeDef();
    b3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 0.25f};
    b3BodyId bodies[3];
    for (int i = 0; i < 3; ++i)
    {
        bodyDef.position = (b3Pos){2.0f * i, 0.0f, 0.0f};
        bodies[i] = b3CreateBody(world, &bodyDef);
        b3CreateSphereShape(bodies[i], &shapeDef, &sphere);
    }
    int rootCreate = b3GetWorldFromId(world)->broadPhase.trees[b3_dynamicBody].nodes[0].flagIndex;

    b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
    jointDef.length = 2.0f;
    jointDef.base.bodyIdA = bodies[0];
    jointDef.base.bodyIdB = bodies[1];
    b3CreateDistanceJoint(world, &jointDef);
    jointDef.base.bodyIdA = bodies[1];
    jointDef.base.bodyIdB = bodies[2];
    b3JointId removed = b3CreateDistanceJoint(world, &jointDef);
    b3DestroyJoint(removed, true);
    int rootDestroy = b3GetWorldFromId(world)->broadPhase.trees[b3_dynamicBody].nodes[0].flagIndex;

    // Reuse the freed slot with a static-static joint so this probe stays focused on the
    // pending island split without introducing another awake graph constraint.
    b3BodyDef staticDef = b3DefaultBodyDef();
    staticDef.position = (b3Pos){10.0f, 0.0f, 0.0f};
    b3BodyId spareA = b3CreateBody(world, &staticDef);
    staticDef.position = (b3Pos){12.0f, 0.0f, 0.0f};
    b3BodyId spareB = b3CreateBody(world, &staticDef);
    jointDef.base.bodyIdA = spareA;
    jointDef.base.bodyIdB = spareB;
    b3CreateDistanceJoint(world, &jointDef);

    int rootStep1 = -1;
    for (int i = 0; i < 30; ++i)
    {
        b3World_Step(world, 1.0f / 60.0f, 1);
        if (i == 0) rootStep1 = b3GetWorldFromId(world)->broadPhase.trees[b3_dynamicBody].nodes[0].flagIndex;
    }
    int rootStep30 = b3GetWorldFromId(world)->broadPhase.trees[b3_dynamicBody].nodes[0].flagIndex;
    if (b3World_GetAwakeBodyCount(world) != 3) return 5;

    b3Recording* recording = b3CreateRecording(64);
    b3World_StartRecording(world, recording);
    b3World_Step(world, 1.0f / 60.0f, 1);
    int rootStep31 = b3GetWorldFromId(world)->broadPhase.trees[b3_dynamicBody].nodes[0].flagIndex;
    b3World_StopRecording(world);
    int ok = b3SaveRecordingToFile(recording, argv[1]);
    printf("roots %d %d %d %d %d\n", rootCreate, rootDestroy, rootStep1, rootStep30, rootStep31);
    printf("%d\n", b3Recording_GetSize(recording));
    b3DestroyRecording(recording);
    b3DestroyWorld(world);
    for (int i = 0; i < targetIndex - 1; ++i) b3DestroyWorld(holders[i]);
    return ok ? 0 : 2;
}
