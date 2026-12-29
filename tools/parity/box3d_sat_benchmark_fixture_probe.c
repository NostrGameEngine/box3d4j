#include "sat_benchmark.h"
#include <stdio.h>
#include <stdint.h>
static void I(int x){fwrite(&x,4,1,stdout);}static void F(float x){fwrite(&x,4,1,stdout);}
int main(void){for(int a=0;a<3;a++)for(int b=0;b<3;b++){SatBenchmarkData*d=CreateSatBenchmark(a,b);I(a);I(b);F(d->targetDistance);F(d->maxPlacementError);for(int i=0;i<SAT_PAIR_COUNT;i++){fwrite(d->transforms+i,28,1,stdout);b3SimplexCache*c=d->caches+i;F(c->metric);I(c->count);for(int j=0;j<4;j++)I(c->indexA[j]);for(int j=0;j<4;j++)I(c->indexB[j]);}for(int sphere=0;sphere<2;sphere++){EnableSatInscribedSphere(d,sphere!=0);for(int warm=0;warm<2;warm++){SatBenchmarkResult r=RunSatBenchmark(d,1,warm!=0);I(r.queryCount);F(r.averageDistance);F(r.averageSeparation);F(r.averageIterations);I(r.earlyReturnCount);}}DestroySatBenchmark(d);}return 0;}
