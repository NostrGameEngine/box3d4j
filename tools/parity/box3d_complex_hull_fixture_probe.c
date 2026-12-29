// Generate against f36d061 with scalar C and -ffp-contract=off.
#include "box3d/box3d.h"
#include <stdint.h>
#include <stdio.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void logToError(const char*message){fprintf(stderr,"%s\n",message);}
int main(void){b3SetLogFcn(logToError);float radii[]={0,.001f,.25f,1,2,10,-1};w32(sizeof(radii)/sizeof(*radii));for(int i=0;i<(int)(sizeof(radii)/sizeof(*radii));i++){union{float f;uint32_t u;}r={radii[i]};w32(r.u);b3HullData*h=b3CreateComplexHull(r.f);w32(h?h->byteCount:0);if(h){fwrite(h,1,(size_t)h->byteCount,stdout);b3DestroyHull(h);}}return ferror(stdout)?1:0;}
