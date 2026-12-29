#include <box3d/box3d.h>

#include "physics_world.h"
#include "recording.h"

#include <stdio.h>

static void Print(const char* label, b3WorldId worldId)
{
	printf("%s %016llx\n", label, (unsigned long long)b3HashWorldState(b3GetWorldFromId(worldId)));
}

int main(void)
{
	b3WorldDef worldDef=b3DefaultWorldDef();worldDef.gravity=(b3Vec3){0,-3,0};b3WorldId worldId=b3CreateWorld(&worldDef);
	b3BodyDef staticDef=b3DefaultBodyDef();staticDef.position=(b3Vec3){-2,1,4};b3CreateBody(worldId,&staticDef);
	b3BodyDef dynamicDef=b3DefaultBodyDef();dynamicDef.type=b3_dynamicBody;dynamicDef.position=(b3Vec3){1,2,3};
	dynamicDef.rotation=b3MakeQuatFromAxisAngle((b3Vec3){0,0,1},.25f);dynamicDef.linearVelocity=(b3Vec3){2,-1,.5f};dynamicDef.angularVelocity=(b3Vec3){.1f,.2f,.3f};
	b3BodyId body=b3CreateBody(worldId,&dynamicDef);Print("initial",worldId);
	b3World_Step(worldId,1.0f/60.0f,2);Print("step",worldId);
	b3Body_SetAwake(body,false);Print("sleep",worldId);
	b3DestroyBody(body);Print("destroy",worldId);
	b3BodyDef reuseDef=b3DefaultBodyDef();reuseDef.type=b3_dynamicBody;reuseDef.position=(b3Vec3){9,8,7};reuseDef.isAwake=false;b3CreateBody(worldId,&reuseDef);Print("reuse",worldId);
	b3DestroyWorld(worldId);return 0;
}
