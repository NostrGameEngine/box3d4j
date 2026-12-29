// SPDX-License-Identifier: MIT
#include "box3d/box3d.h"
#include <stdio.h>

int main(void) {
    b3WorldDef worldDef = b3DefaultWorldDef();
    worldDef.gravity = (b3Vec3){0.0f, 0.0f, 0.0f};
    b3WorldId world = b3CreateWorld(&worldDef);
    b3BodyDef bodyDef = b3DefaultBodyDef();
    bodyDef.type = b3_dynamicBody;
    b3BodyId body = b3CreateBody(world, &bodyDef);
    b3ShapeDef shapeDef = b3DefaultShapeDef();
    b3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 1.0f};
    b3CreateSphereShape(body, &shapeDef, &sphere);
    for (int step = 1; step <= 40; ++step) {
        b3World_Step(world, 1.0f / 60.0f, 1);
        b3BodyEvents events = b3World_GetBodyEvents(world);
        if (!b3Body_IsAwake(body) || step == 1 || step == 30) {
            printf("step %d awake %d awakeCount %d moves %d asleep %d\n", step, b3Body_IsAwake(body),
                   b3World_GetAwakeBodyCount(world), events.moveCount,
                   events.moveCount > 0 ? events.moveEvents[0].fellAsleep : -1);
        }
    }
    b3Body_SetAwake(body, true);
    printf("wake %d %d\n", b3Body_IsAwake(body), b3World_GetAwakeBodyCount(world));
    b3World_EnableSleeping(world, false);
    for (int step = 0; step < 40; ++step) b3World_Step(world, 1.0f / 60.0f, 1);
    printf("disabled %d %d\n", b3Body_IsAwake(body), b3World_GetAwakeBodyCount(world));
    b3DestroyWorld(world);

    world = b3CreateWorld(&worldDef);
    bodyDef = b3DefaultBodyDef(); bodyDef.type = b3_dynamicBody;
    bodyDef.position = (b3Pos){0.0f, 0.0f, 0.0f};
    b3BodyId bodyA = b3CreateBody(world, &bodyDef);
    b3CreateSphereShape(bodyA, &shapeDef, &sphere);
    bodyDef.position = (b3Pos){2.0f, 0.0f, 0.0f};
    b3BodyId bodyB = b3CreateBody(world, &bodyDef);
    b3CreateSphereShape(bodyB, &shapeDef, &sphere);
    for (int step = 1; step <= 35; ++step) {
        b3World_Step(world, 1.0f / 60.0f, 1);
        if (!b3Body_IsAwake(bodyA)) {
            b3BodyEvents events = b3World_GetBodyEvents(world);
            printf("island %d %d %d %d %d %d\n", step, b3Body_IsAwake(bodyA), b3Body_IsAwake(bodyB),
                   b3World_GetAwakeBodyCount(world), events.moveCount,
                   events.moveCount > 0 ? events.moveEvents[0].fellAsleep + events.moveEvents[1].fellAsleep : -1);
            break;
        }
    }
    b3Body_ApplyLinearImpulseToCenter(bodyA, (b3Vec3){1.0f, 0.0f, 0.0f}, true);
    printf("island-wake %d %d %d\n", b3Body_IsAwake(bodyA), b3Body_IsAwake(bodyB),
           b3World_GetAwakeBodyCount(world));
    b3DestroyWorld(world);

    // Removing a constraint leaves one dirty island. Native defers exactly one selected split to
    // the next step, so the bodies remain awake at the sleep threshold and sleep one frame later.
    world = b3CreateWorld(&worldDef);
    b3Sphere smallSphere = {{0.0f, 0.0f, 0.0f}, 0.25f};
    bodyDef = b3DefaultBodyDef(); bodyDef.type = b3_dynamicBody;
    bodyDef.position = (b3Pos){0.0f, 0.0f, 0.0f};
    bodyA = b3CreateBody(world, &bodyDef);
    b3CreateSphereShape(bodyA, &shapeDef, &smallSphere);
    bodyDef.position = (b3Pos){2.0f, 0.0f, 0.0f};
    bodyB = b3CreateBody(world, &bodyDef);
    b3CreateSphereShape(bodyB, &shapeDef, &smallSphere);
    bodyDef.position = (b3Pos){4.0f, 0.0f, 0.0f};
    b3BodyId bodyC = b3CreateBody(world, &bodyDef);
    b3CreateSphereShape(bodyC, &shapeDef, &smallSphere);
    b3DistanceJointDef jointDef = b3DefaultDistanceJointDef();
    jointDef.base.bodyIdA = bodyA;
    jointDef.base.bodyIdB = bodyB;
    jointDef.length = 2.0f;
    b3CreateDistanceJoint(world, &jointDef);
    jointDef.base.bodyIdA = bodyB;
    jointDef.base.bodyIdB = bodyC;
    b3JointId removed = b3CreateDistanceJoint(world, &jointDef);
    b3DestroyJoint(removed, true);
    for (int step = 1; step <= 31; ++step) {
        b3World_Step(world, 1.0f / 60.0f, 1);
        if (step >= 29) {
            b3BodyEvents events = b3World_GetBodyEvents(world);
            int fellAsleep = 0;
            for (int i = 0; i < events.moveCount; ++i) fellAsleep += events.moveEvents[i].fellAsleep;
            printf("dirty %d %d %d %d %d %d %d\n", step,
                   b3Body_IsAwake(bodyA), b3Body_IsAwake(bodyB), b3Body_IsAwake(bodyC),
                   b3World_GetAwakeBodyCount(world), events.moveCount, fellAsleep);
        }
    }
    b3DestroyWorld(world);

    // A non-benchmark pyramid keeps sleeping enabled. Track the whole stack so regressions in
    // island merging, sleep velocity, or the sleep transition show up under contact load.
    b3WorldDef pyramidDef = b3DefaultWorldDef();
    world = b3CreateWorld(&pyramidDef);
    bodyDef = b3DefaultBodyDef();
    bodyDef.position = (b3Pos){0.0f, -1.0f, 0.0f};
    b3BodyId ground = b3CreateBody(world, &bodyDef);
    b3BoxHull groundBox = b3MakeBoxHull(40.0f, 1.0f, 40.0f);
    shapeDef = b3DefaultShapeDef();
    b3CreateHullShape(ground, &shapeDef, &groundBox.base);
    bodyDef = b3DefaultBodyDef();
    bodyDef.type = b3_dynamicBody;
    shapeDef = b3DefaultShapeDef();
    shapeDef.density = 100.0f;
    b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
    for (int i = 0; i < 20; ++i) {
        float y = (2.0f * i + 1.0f) * 0.5f;
        for (int j = i; j < 20; ++j) {
            float x = (i + 1.0f) * 0.5f + 2.0f * (j - i) * 0.5f - 10.0f;
            bodyDef.position = (b3Pos){x, y, 0.0f};
            b3BodyId stackBody = b3CreateBody(world, &bodyDef);
            b3CreateHullShape(stackBody, &shapeDef, &box.base);
        }
    }
    for (int step = 1; step <= 300; ++step) {
        b3World_Step(world, 1.0f / 60.0f, 4);
        if (step == 1 || step == 30 || step == 60 || step == 120 || step == 180 ||
            step == 240 || step == 300) {
            printf("pyramid %d awake %d\n", step, b3World_GetAwakeBodyCount(world));
        }
    }
    b3DestroyWorld(world);
    return 0;
}
