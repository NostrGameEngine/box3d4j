// SPDX-License-Identifier: MIT

#include "box3d/box3d.h"
#include "box3d/math_functions.h"
#include "physics_world.h"
#include "recording.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static uint64_t NowNanos( void )
{
    struct timespec value;
    clock_gettime( CLOCK_MONOTONIC, &value );
    return (uint64_t)value.tv_sec * UINT64_C( 1000000000 ) + (uint64_t)value.tv_nsec;
}

static int CompareU64( const void* left, const void* right )
{
    uint64_t a = *(const uint64_t*)left;
    uint64_t b = *(const uint64_t*)right;
    return ( a > b ) - ( a < b );
}

static void CreateLargePyramid( b3WorldId worldId )
{
    b3World_EnableSleeping( worldId, false );

    b3BodyDef groundDef = b3DefaultBodyDef();
    groundDef.position = (b3Pos){ 0.0f, -1.0f, 0.0f };
    b3BodyId groundId = b3CreateBody( worldId, &groundDef );
    b3BoxHull ground = b3MakeBoxHull( 400.0f, 1.0f, 400.0f );
    b3ShapeDef groundShape = b3DefaultShapeDef();
    b3CreateHullShape( groundId, &groundShape, &ground.base );

    b3BodyDef bodyDef = b3DefaultBodyDef();
    bodyDef.type = b3_dynamicBody;
    b3ShapeDef shapeDef = b3DefaultShapeDef();
    shapeDef.density = 100.0f;
    const float halfExtent = 0.5f;
    b3BoxHull box = b3MakeBoxHull( halfExtent, halfExtent, halfExtent );
    const int baseCount = 100;
    for ( int i = 0; i < baseCount; ++i )
    {
        float y = ( 2.0f * i + 1.0f ) * halfExtent;
        for ( int j = i; j < baseCount; ++j )
        {
            float x = ( i + 1.0f ) * halfExtent + 2.0f * ( j - i ) * halfExtent
                - halfExtent * baseCount;
            bodyDef.position = (b3Pos){ x, y, 0.0f };
            b3BodyId bodyId = b3CreateBody( worldId, &bodyDef );
            b3CreateHullShape( bodyId, &shapeDef, &box.base );
        }
    }
}

int main( int argc, char** argv )
{
    int workers = argc > 1 ? atoi( argv[1] ) : 1;
    int warmup = argc > 2 ? atoi( argv[2] ) : 120;
    int measured = argc > 3 ? atoi( argv[3] ) : 360;
    int rounds = argc > 4 ? atoi( argv[4] ) : 5;
    const char* scenario = argc > 5 ? argv[5] : "large";
    int subSteps = strcmp( scenario, "wide" ) == 0 ? 32 : 4;
    if ( workers < 1 || warmup < 1 || measured < 1 || rounds < 1 )
    {
        fprintf( stderr, "arguments must be positive\n" );
        return 2;
    }

    size_t sampleCount = (size_t)measured * (size_t)rounds;
    uint64_t* samples = malloc( sampleCount * sizeof( uint64_t ) );
    if ( samples == NULL ) return 3;
    double solveTotal = 0.0;
    double prepareTotal = 0.0;
    double warmTotal = 0.0;
    double impulseTotal = 0.0;
    double relaxTotal = 0.0;
    uint64_t stateHash = 0;
    b3Counters counters = { 0 };

    for ( int round = 0; round < rounds; ++round )
    {
        b3WorldDef worldDef = b3DefaultWorldDef();
        worldDef.workerCount = workers;
        b3WorldId worldId = b3CreateWorld( &worldDef );
        CreateLargePyramid( worldId );
        for ( int i = 0; i < warmup; ++i ) b3World_Step( worldId, 1.0f / 60.0f, subSteps );
        for ( int i = 0; i < measured; ++i )
        {
            uint64_t start = NowNanos();
            b3World_Step( worldId, 1.0f / 60.0f, subSteps );
            samples[(size_t)round * (size_t)measured + (size_t)i] = NowNanos() - start;
            b3Profile profile = b3World_GetProfile( worldId );
            solveTotal += profile.solve;
            prepareTotal += profile.prepareConstraints;
            warmTotal += profile.warmStart;
            impulseTotal += profile.solveImpulses;
            relaxTotal += profile.relaxImpulses;
        }
        counters = b3World_GetCounters( worldId );
        stateHash = b3HashWorldState( b3GetWorldFromId( worldId ) );
        b3DestroyWorld( worldId );
    }

    qsort( samples, sampleCount, sizeof( uint64_t ), CompareU64 );
    long double nanos = 0.0;
    for ( size_t i = 0; i < sampleCount; ++i ) nanos += samples[i];
    size_t medianIndex = ( sampleCount - 1 ) / 2;
    size_t p95Index = ( 95 * sampleCount + 99 ) / 100 - 1;
    double count = (double)sampleCount;
#if defined( BOX3D4J_NATIVE_DISABLE_AUTOVECTORIZE )
    const char* backend = "c-scalar-strict";
#elif defined( BOX3D_DISABLE_SIMD )
    const char* backend = "c-scalar-autovec";
#else
    const char* backend = "c-simd";
#endif
    printf( "RESULT backend=%s scenario=%s workers=%d warmup=%d measured=%d rounds=%d "
            "meanStepMs=%.6Lf medianStepMs=%.6f p95StepMs=%.6f meanSolveMs=%.6f "
            "meanPrepareMs=%.6f meanWarmMs=%.6f meanImpulseMs=%.6f meanRelaxMs=%.6f "
            "bodies=%d contacts=%d stateHash=%016" PRIx64 "\n",
        backend, scenario, workers, warmup, measured, rounds, nanos / count * 1.0e-6L,
        samples[medianIndex] * 1.0e-6, samples[p95Index] * 1.0e-6,
        solveTotal / count, prepareTotal / count, warmTotal / count,
        impulseTotal / count, relaxTotal / count, counters.bodyCount,
        counters.contactCount, stateHash );
    free( samples );
    return 0;
}
