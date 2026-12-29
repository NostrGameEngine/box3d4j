#include <box3d/box3d.h>

#include "physics_world.h"
#include "recording.h"
#include "world_snapshot.h"

#include <stdio.h>

int main(int argc,char**argv)
{
	if(argc!=2)return 1;
	b3WorldDef worldDef=b3DefaultWorldDef();
	b3WorldId id=b3CreateWorld(&worldDef);
	b3BodyDef bodyDef=b3DefaultBodyDef();
	bodyDef.position=(b3Vec3){1.25f,-2.5f,3.75f};
	bodyDef.linearDamping=0.125f;
	bodyDef.angularDamping=0.25f;
	bodyDef.gravityScale=1.5f;
	bodyDef.sleepThreshold=0.075f;
	bodyDef.name="static-snapshot";
	bodyDef.motionLocks.linearX=true;
	bodyDef.motionLocks.angularZ=true;
	bodyDef.isBullet=true;
	bodyDef.allowFastRotation=true;
	b3CreateBody(id,&bodyDef);
	b3World*world=b3GetWorldFromId(id);
	b3Recording*rec=b3CreateRecording(64);
	b3RecBuffer buffer={0};
	int size=b3SerializeWorld(world,&buffer,rec);
	FILE*f=fopen(argv[1],"wb");if(f==NULL)return 2;
	fwrite(buffer.data,1,(size_t)size,f);fclose(f);
	printf("%d\n",size);
	b3RecBufFree(&buffer);b3DestroyRecording(rec);b3DestroyWorld(id);
	return 0;
}
