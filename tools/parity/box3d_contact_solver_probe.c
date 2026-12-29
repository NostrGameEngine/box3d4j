// SPDX-License-Identifier: MIT
#include "box3d/box3d.h"
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint32_t B(float v) { uint32_t x; memcpy(&x, &v, 4); return x; }
static void V(const char* name, b3Vec3 v) {
    printf("%s %08x %08x %08x\n", name, B(v.x), B(v.y), B(v.z));
}

int main(void) {
    b3WorldDef worldDef = b3DefaultWorldDef();
    worldDef.gravity = (b3Vec3){0.0f, 0.0f, 0.0f};
    b3WorldId world = b3CreateWorld(&worldDef);

    b3BodyDef groundDef = b3DefaultBodyDef();
    b3BodyId ground = b3CreateBody(world, &groundDef);
    b3ShapeDef shapeDef = b3DefaultShapeDef();
    shapeDef.baseMaterial.friction = 0.0f;
    b3Sphere sphere = {{0.0f, 0.0f, 0.0f}, 1.0f};
    b3CreateSphereShape(ground, &shapeDef, &sphere);

    b3BodyDef bodyDef = b3DefaultBodyDef();
    bodyDef.type = b3_dynamicBody;
    bodyDef.position = (b3Pos){1.9f, 0.0f, 0.0f};
    bodyDef.linearVelocity = (b3Vec3){-2.0f, 0.0f, 0.0f};
    b3BodyId body = b3CreateBody(world, &bodyDef);
    shapeDef.density = 1.0f;
    b3CreateSphereShape(body, &shapeDef, &sphere);

    b3World_Step(world, 1.0f / 60.0f, 4);
    b3Pos p = b3Body_GetPosition(body);
    printf("pose %08x %08x %08x\n", B(p.x), B(p.y), B(p.z));
    V("linear", b3Body_GetLinearVelocity(body));
    V("angular", b3Body_GetAngularVelocity(body));

    b3ContactData data[1];
    int count = b3Body_GetContactData(body, data, 1);
    const b3Manifold* m = data[0].manifolds;
    const b3ManifoldPoint* mp = m[0].points;
    printf("contact %d %d %08x %08x %08x %08x\n", count, m[0].pointCount,
           B(mp[0].normalImpulse), B(mp[0].totalNormalImpulse),
           B(mp[0].normalVelocity), B(mp[0].separation));
    V("normal", m[0].normal);

    b3DestroyWorld(world);

    worldDef = b3DefaultWorldDef();
    worldDef.gravity = (b3Vec3){0.0f, 0.0f, 0.0f};
    world = b3CreateWorld(&worldDef);
    groundDef = b3DefaultBodyDef();
    ground = b3CreateBody(world, &groundDef);
    shapeDef = b3DefaultShapeDef();
    shapeDef.baseMaterial.friction = 0.7f;
    shapeDef.baseMaterial.restitution = 0.5f;
    shapeDef.baseMaterial.userMaterialId = 11;
    shapeDef.enableHitEvents = true;
    b3CreateSphereShape(ground, &shapeDef, &sphere);
    bodyDef = b3DefaultBodyDef();
    bodyDef.type = b3_dynamicBody;
    bodyDef.position = (b3Pos){1.95f, 0.0f, 0.0f};
    bodyDef.linearVelocity = (b3Vec3){-5.0f, 3.0f, 1.0f};
    body = b3CreateBody(world, &bodyDef);
    shapeDef.density = 1.0f;
    shapeDef.baseMaterial.userMaterialId = 22;
    b3CreateSphereShape(body, &shapeDef, &sphere);
    b3World_Step(world, 1.0f / 60.0f, 4);
    p = b3Body_GetPosition(body);
    printf("friction-pose %08x %08x %08x\n", B(p.x), B(p.y), B(p.z));
    V("friction-linear", b3Body_GetLinearVelocity(body));
    V("friction-angular", b3Body_GetAngularVelocity(body));
    count = b3Body_GetContactData(body, data, 1);
    m = data[0].manifolds;
    mp = m[0].points;
    printf("friction-contact %d %08x %08x %08x\n", count, B(mp[0].normalImpulse),
           B(mp[0].totalNormalImpulse), B(mp[0].normalVelocity));
    V("friction-impulse", m[0].frictionImpulse);
    printf("twist %08x\n", B(m[0].twistImpulse));
    b3ContactEvents events = b3World_GetContactEvents(world);
    b3ContactHitEvent hit = events.hitEvents[0];
    printf("hit %d %d %d %d %08x %08x %08x %08x %08x %08x %08x %llu %llu\n", events.hitCount,
           hit.shapeIdA.index1, hit.shapeIdB.index1, hit.contactId.index1, B(hit.point.x), B(hit.point.y),
           B(hit.point.z), B(hit.normal.x), B(hit.normal.y), B(hit.normal.z), B(hit.approachSpeed),
           (unsigned long long)hit.userMaterialIdA, (unsigned long long)hit.userMaterialIdB);
    b3DestroyWorld(world);

    worldDef = b3DefaultWorldDef();
    worldDef.gravity = (b3Vec3){0.0f, 0.0f, 0.0f};
    world = b3CreateWorld(&worldDef);
    shapeDef = b3DefaultShapeDef();
    shapeDef.baseMaterial.friction = 0.0f;
    shapeDef.baseMaterial.restitution = 0.25f;
    bodyDef = b3DefaultBodyDef();
    bodyDef.type = b3_dynamicBody;
    bodyDef.position = (b3Pos){-0.9f, 0.0f, 0.0f};
    bodyDef.linearVelocity = (b3Vec3){2.0f, 0.0f, 0.0f};
    b3BodyId bodyA = b3CreateBody(world, &bodyDef);
    shapeDef.density = 1.0f;
    b3CreateSphereShape(bodyA, &shapeDef, &sphere);
    bodyDef.position = (b3Pos){0.9f, 0.0f, 0.0f};
    bodyDef.linearVelocity = (b3Vec3){-1.0f, 0.0f, 0.0f};
    b3BodyId bodyB = b3CreateBody(world, &bodyDef);
    shapeDef.density = 2.0f;
    b3CreateSphereShape(bodyB, &shapeDef, &sphere);
    b3World_Step(world, 1.0f / 60.0f, 4);
    p = b3Body_GetPosition(bodyA);
    printf("pair-a-pose %08x %08x %08x\n", B(p.x), B(p.y), B(p.z));
    V("pair-a-linear", b3Body_GetLinearVelocity(bodyA));
    p = b3Body_GetPosition(bodyB);
    printf("pair-b-pose %08x %08x %08x\n", B(p.x), B(p.y), B(p.z));
    V("pair-b-linear", b3Body_GetLinearVelocity(bodyB));
    count = b3Body_GetContactData(bodyA, data, 1);
    m = data[0].manifolds;
    mp = m[0].points;
    printf("pair-contact %d %08x %08x %08x\n", count, B(mp[0].normalImpulse),
           B(mp[0].totalNormalImpulse), B(mp[0].normalVelocity));
    V("pair-normal", m[0].normal);
    b3DestroyWorld(world);

    worldDef = b3DefaultWorldDef();
    worldDef.gravity = (b3Vec3){0.0f, -10.0f, 0.0f};
    world = b3CreateWorld(&worldDef);
    groundDef = b3DefaultBodyDef();
    groundDef.position = (b3Pos){0.0f, -0.5f, 0.0f};
    ground = b3CreateBody(world, &groundDef);
    shapeDef = b3DefaultShapeDef();
    shapeDef.baseMaterial.friction = 0.6f;
    shapeDef.baseMaterial.restitution = 0.0f;
    b3BoxHull groundBox = b3MakeBoxHull(2.0f, 0.5f, 2.0f);
    b3CreateHullShape(ground, &shapeDef, &groundBox.base);
    bodyDef = b3DefaultBodyDef();
    bodyDef.type = b3_dynamicBody;
    bodyDef.position = (b3Pos){0.0f, 0.45f, 0.0f};
    bodyDef.linearVelocity = (b3Vec3){1.0f, -2.0f, 0.5f};
    bodyDef.angularVelocity = (b3Vec3){0.1f, 0.2f, -0.15f};
    body = b3CreateBody(world, &bodyDef);
    b3BoxHull box = b3MakeBoxHull(0.5f, 0.5f, 0.5f);
    shapeDef.density = 1.0f;
    b3CreateHullShape(body, &shapeDef, &box.base);
    b3World_Step(world, 1.0f / 60.0f, 4);
    p = b3Body_GetPosition(body);
    b3Quat q = b3Body_GetRotation(body);
    printf("box-pose %08x %08x %08x %08x %08x %08x %08x\n", B(p.x), B(p.y), B(p.z),
           B(q.v.x), B(q.v.y), B(q.v.z), B(q.s));
    V("box-linear", b3Body_GetLinearVelocity(body));
    V("box-angular", b3Body_GetAngularVelocity(body));
    count = b3Body_GetContactData(body, data, 1);
    m = data[0].manifolds;
    printf("box-contact %d %d\n", count, m[0].pointCount);
    for (int i = 0; i < m[0].pointCount; ++i) {
        printf("box-point %d %08x %08x %08x\n", i, B(m[0].points[i].normalImpulse),
               B(m[0].points[i].totalNormalImpulse), B(m[0].points[i].normalVelocity));
    }
    V("box-friction", m[0].frictionImpulse);
    printf("box-twist %08x\n", B(m[0].twistImpulse));
    b3DestroyWorld(world);
    return 0;
}
