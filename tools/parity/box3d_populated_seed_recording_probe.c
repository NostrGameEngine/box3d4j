#include <box3d/box3d.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int main(int argc,char**argv)
{
	if(argc==3&&strcmp(argv[1],"validate")==0){b3Recording*rec=b3LoadRecordingFromFile(argv[2]);if(rec==NULL)return 3;bool ok=b3ValidateReplay(b3Recording_GetData(rec),b3Recording_GetSize(rec),1);b3DestroyRecording(rec);printf("%d\n",ok?1:0);return ok?0:4;}
	if(argc!=4)return 1;int targetIndex=atoi(argv[2]),targetGeneration=atoi(argv[3]);if(targetIndex<1||targetIndex>B3_MAX_WORLDS||targetGeneration<0)return 1;
	b3WorldDef worldDef=b3DefaultWorldDef();b3WorldId holders[B3_MAX_WORLDS]={0};for(int i=1;i<targetIndex;++i)holders[i-1]=b3CreateWorld(&worldDef);for(int i=0;i<targetGeneration;++i){b3WorldId burn=b3CreateWorld(&worldDef);b3DestroyWorld(burn);}b3WorldId world=b3CreateWorld(&worldDef);
	b3BodyDef bodyDef=b3DefaultBodyDef();bodyDef.position=(b3Vec3){2.0f,3.0f,-4.0f};bodyDef.name="seed-body";b3BodyId body=b3CreateBody(world,&bodyDef);
	b3ShapeDef shapeDef=b3DefaultShapeDef();shapeDef.baseMaterial.friction=0.35f;shapeDef.baseMaterial.restitution=0.6f;shapeDef.filter.categoryBits=0x12ULL;shapeDef.filter.maskBits=0x345ULL;b3Sphere sphere={.center={0.25f,-0.5f,0.75f},.radius=1.25f};b3CreateSphereShape(body,&shapeDef,&sphere);
	b3Recording*recording=b3CreateRecording(64);b3World_StartRecording(world,recording);b3World_Step(world,1.0f/60.0f,2);b3World_StopRecording(world);int ok=b3SaveRecordingToFile(recording,argv[1]);printf("%d\n",b3Recording_GetSize(recording));b3DestroyRecording(recording);b3DestroyWorld(world);for(int i=0;i<targetIndex-1;++i)b3DestroyWorld(holders[i]);return ok?0:2;
}
