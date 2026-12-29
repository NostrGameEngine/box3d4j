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
	b3BodyDef bodyDef=b3DefaultBodyDef();bodyDef.position=(b3Vec3){2.0f,3.0f,-4.0f};bodyDef.name="sphere-body";
	b3BodyId body=b3CreateBody(id,&bodyDef);
	b3ShapeDef shapeDef=b3DefaultShapeDef();shapeDef.density=750.0f;shapeDef.explosionScale=0.8f;shapeDef.baseMaterial.friction=0.35f;shapeDef.baseMaterial.restitution=0.6f;shapeDef.baseMaterial.rollingResistance=0.12f;shapeDef.baseMaterial.tangentVelocity=(b3Vec3){1.0f,2.0f,3.0f};shapeDef.baseMaterial.userMaterialId=0x123456789abcdef0ULL;shapeDef.baseMaterial.customColor=0x7f112233u;shapeDef.filter.categoryBits=0x12ULL;shapeDef.filter.maskBits=0x345ULL;shapeDef.filter.groupIndex=-7;shapeDef.enableCustomFiltering=true;shapeDef.enableContactEvents=true;shapeDef.enableHitEvents=true;shapeDef.enablePreSolveEvents=true;
	b3Sphere sphere={.center={0.25f,-0.5f,0.75f},.radius=1.25f};b3CreateSphereShape(body,&shapeDef,&sphere);
	b3World*world=b3GetWorldFromId(id);b3Recording*rec=b3CreateRecording(64);b3RecBuffer buffer={0};int size=b3SerializeWorld(world,&buffer,rec);
	FILE*f=fopen(argv[1],"wb");if(f==NULL)return 2;fwrite(buffer.data,1,(size_t)size,f);fclose(f);printf("%d\n",size);
	b3RecBufFree(&buffer);b3DestroyRecording(rec);b3DestroyWorld(id);return 0;
}
