// SPDX-License-Identifier: MIT

#include "box3d/box3d.h"
#include "box3d/base.h"
#include "core.h"

#include <stdint.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>

static int g_allocCount;
static int g_freeCount;
static int g_lastSize;
static int g_lastAlignment;

static void* ProbeAlloc( size_t size, int alignment )
{
    g_allocCount += 1;
    g_lastSize = (int)size;
    g_lastAlignment = alignment;
    return aligned_alloc( (size_t)alignment, (size_t)size );
}

static void ProbeFree( void* memory, size_t size )
{
    (void)size;
    g_freeCount += 1;
    free( memory );
}

int main( void )
{
    b3SetAllocator( ProbeAlloc, ProbeFree );

    void* zero = b3Alloc( 0 );
    printf( "zero %d %d %" PRId64 "\n", zero == NULL, g_allocCount, b3GetByteCount() );

    void* memory = b3Alloc( 65 );
    printf( "alloc65 %d %d %d %d %" PRId64 "\n", memory != NULL, g_lastSize, g_lastAlignment, g_allocCount, b3GetByteCount() );
    b3Free( memory, 65 );
    printf( "free65 %d %" PRId64 "\n", g_freeCount, b3GetByteCount() );

    memory = b3Alloc( 32 );
    printf( "alloc32 %d %d %d %d %" PRId64 "\n", memory != NULL, g_lastSize, g_lastAlignment, g_allocCount, b3GetByteCount() );
    b3Free( memory, 32 );
    printf( "free32 %d %" PRId64 "\n", g_freeCount, b3GetByteCount() );

    b3SetAllocator( NULL, NULL );
    return 0;
}
