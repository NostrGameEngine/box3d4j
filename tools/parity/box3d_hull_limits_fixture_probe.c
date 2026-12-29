// Generate against f36d061. Coordinates are serialized so the Java test does not depend on libm setup.
#include "box3d/box3d.h"
#include <stdint.h>
#include <stdio.h>
#include <math.h>
static void w32(uint32_t v){uint8_t b[4]={(uint8_t)v,(uint8_t)(v>>8),(uint8_t)(v>>16),(uint8_t)(v>>24)};fwrite(b,1,4,stdout);}
static void wf(float v){union{float f;uint32_t u;}x={v};w32(x.u);}
static void logMessage(const char* message){fprintf(stderr,"%s\n",message);}
int main(void){b3SetLogFcn(logMessage);w32(20);for(int sample=0;sample<20;sample++){
 int prism=sample>=16,n=prism?(sample<18?42:43):(int[]){42,63,64,65}[sample/4];
 int budget=prism?(sample%2?255:128):(int[]){8,16,128,INT32_MAX}[sample%4];
 int count=prism?2*n:n+1;b3Vec3 p[130];
 for(int i=0;i<n;i++){double angle=6.28318530717958647692*(double)i/(double)n;p[i]=(b3Vec3){(float)cos(angle),0,(float)sin(angle)};if(prism)p[n+i]=(b3Vec3){p[i].x,2,p[i].z};}
 if(!prism)p[n]=(b3Vec3){0,2,0};
 b3HullData*h=b3CreateHull(p,count,budget);w32(sample);w32(budget);w32(count);for(int i=0;i<count;i++){wf(p[i].x);wf(p[i].y);wf(p[i].z);}w32(h?(uint32_t)h->byteCount:0);if(h){fwrite(h,1,(size_t)h->byteCount,stdout);fprintf(stderr,"sample %d n%d budget%d vertices%d faces%d halfedges%d\n",sample,n,budget,h->vertexCount,h->faceCount,h->edgeCount);}else fprintf(stderr,"sample %d n%d budget%d rejected\n",sample,n,budget);if(h)b3DestroyHull(h);
}return ferror(stdout)?1:0;}
