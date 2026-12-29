#include <box3d/box3d.h>

#include <stdio.h>
#include <stdlib.h>

int main(int argc,char**argv)
{
	if(argc!=4)return 1;int targetIndex=atoi(argv[2]),targetGeneration=atoi(argv[3]);if(targetIndex<1||targetIndex>B3_MAX_WORLDS||targetGeneration<0)return 1;b3WorldDef worldDef=b3DefaultWorldDef();b3WorldId holders[B3_MAX_WORLDS]={0};for(int i=1;i<targetIndex;++i)holders[i-1]=b3CreateWorld(&worldDef);for(int i=0;i<targetGeneration;++i){b3WorldId burn=b3CreateWorld(&worldDef);b3DestroyWorld(burn);}b3WorldId world=b3CreateWorld(&worldDef);b3Recording*recording=b3CreateRecording(64);b3World_StartRecording(world,recording);b3BodyDef bodyDef=b3DefaultBodyDef();b3BodyId body=b3CreateBody(world,&bodyDef);b3SurfaceMaterial material=b3DefaultSurfaceMaterial();material.friction=0.29f;material.userMaterialId=77;b3CompoundSphereDef sphere={{{0.5f,-0.25f,0.75f},1.2f},material};b3CompoundDef compoundDef={0};compoundDef.spheres=&sphere;compoundDef.sphereCount=1;b3CompoundData*compound=b3CreateCompound(&compoundDef);b3ShapeDef shapeDef=b3DefaultShapeDef();b3CreateBakedCompoundShape(body,&shapeDef,compound);b3World_Step(world,1.0f/60.0f,2);b3World_StopRecording(world);int ok=b3SaveRecordingToFile(recording,argv[1]);printf("%d\n",b3Recording_GetSize(recording));b3DestroyRecording(recording);b3DestroyWorld(world);b3DestroyCompound(compound);for(int i=0;i<targetIndex-1;++i)b3DestroyWorld(holders[i]);return ok?0:2;
}
