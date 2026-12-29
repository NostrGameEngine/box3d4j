#include <box3d/box3d.h>

#include "recording.h"

#include <stdio.h>

int main(void)
{
	b3Recording* rec=b3CreateRecording(1);b3WorldId world={7,11};
	b3RecArgs_Step step={world,1.0f/60.0f,4};b3RecWrite_Step(rec,&step);
	b3RecArgs_StateHash hash={world,0xFEDCBA9876543210ull};b3RecWrite_StateHash(rec,&hash);
	b3RecArgs_DestroyWorld destroy={world};b3RecWrite_DestroyWorld(rec,&destroy);
	b3RecArgs_RecordingBounds bounds={{{-1,-2,-3},{4,5,6}}};b3RecWrite_RecordingBounds(rec,&bounds);
	const uint8_t* data=b3Recording_GetData(rec);int size=b3Recording_GetSize(rec);printf("%d\n",size);for(int i=0;i<size;++i)printf("%02x",data[i]);printf("\n");b3DestroyRecording(rec);return 0;
}
