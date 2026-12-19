#include "ringBufferGraph-float.h"

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>

// Mutex wrappers keep FreeRTOS details out of the buffer implementation.
static inline RbufMutex rbufMutexCreate() {
#if RBUF_USE_FREERTOS
    return xSemaphoreCreateMutex();
#else
    return { false };
#endif
}

static inline bool rbufMutexValid( RbufMutex mutex ) {
#if RBUF_USE_FREERTOS
    return mutex != nullptr;
#else
    (void)mutex;
    return true;
#endif
}

static inline bool rbufMutexTake( RbufMutex mutex ) {
#if RBUF_USE_FREERTOS
    return mutex != nullptr && xSemaphoreTake( mutex, portMAX_DELAY ) == pdTRUE;
#else
    (void)mutex;
    return true;
#endif
}

static inline void rbufMutexGive( RbufMutex mutex ) {
#if RBUF_USE_FREERTOS
    if( mutex != nullptr ) {
        xSemaphoreGive( mutex );
    }
#else
    (void)mutex;
#endif
}

static inline void rbufMutexDelete( RbufMutex mutex ) {
#if RBUF_USE_FREERTOS
    if( mutex != nullptr ) {
        vSemaphoreDelete( mutex );
    }
#else
    (void)mutex;
#endif
}

// Lock helpers. Use these for direct access to rb fields or data.
// Do not call another locking rbuf function while holding this lock.
bool rbufLock( struct rbuf *rb ) { return rb != nullptr && rbufMutexValid( rb->mutex ) && rbufMutexTake( rb->mutex ); }

void rbufUnlock( struct rbuf *rb ) {
    if( rb != nullptr ) {
        rbufMutexGive( rb->mutex );
    }
}

struct rbuf *rbufAlloc( int size ) {
    if( size <= 0 ) {
        Serial.println( "invalid size in rbufAlloc" );
        return nullptr;
    }

    struct rbuf *rb = (struct rbuf *)calloc( 1, sizeof( struct rbuf ) );

    if( rb == nullptr ) {
        Serial.println( "out of memory in rbufAlloc" );
        return nullptr;
    }

    rb->mutex = rbufMutexCreate();

    if( !rbufMutexValid( rb->mutex ) ) {
        Serial.println( "could not create rbuf mutex" );
        free( rb );
        return nullptr;
    }

    rb->size = size;
    rb->data = (float *)calloc( rb->size, sizeof( float ) );

    if( rb->data == nullptr ) {
        Serial.println( "out of memory in rbufAlloc->data" );
        rbufMutexDelete( rb->mutex );
        free( rb );
        return nullptr;
    }

    return rb;
}

void rbufFree( struct rbuf *rb ) {
    if( rb == nullptr ) {
        return;
    }

    free( rb->data );
    rbufMutexDelete( rb->mutex );
    free( rb );
}

struct rbufGraph *rbufGraphInit( int maxScale, int dataPoints ) {
    // The largest shift used by rbufCycle is 1UL << 30.
    if( maxScale <= 0 || maxScale > 31 || dataPoints <= 0 ) {
        Serial.println( "invalid dimensions in rbufGraphInit" );
        return nullptr;
    }

    struct rbufGraph *rbg = (struct rbufGraph *)calloc( 1, sizeof( struct rbufGraph ) );

    if( rbg == nullptr ) {
        Serial.println( "out of memory in rbufGraphInit" );
        return nullptr;
    }

    rbg->maxScale = maxScale;
    rbg->dataPoints = dataPoints;
    rbg->curScale = 0;

    rbg->cycleMutex = rbufMutexCreate();

    if( !rbufMutexValid( rbg->cycleMutex ) ) {
        Serial.println( "could not create graph cycle mutex" );
        free( rbg );
        return nullptr;
    }

    rbg->rb = (struct rbuf **)calloc( maxScale, sizeof( struct rbuf * ) );

    if( rbg->rb == nullptr ) {
        Serial.println( "out of memory in rbufGraphInit->rb" );
        rbufGraphFree( rbg );
        return nullptr;
    }

    for( int i = 0; i < maxScale; ++i ) {
        rbg->rb[i] = rbufAlloc( dataPoints );

        if( rbg->rb[i] == nullptr ) {
            rbufGraphFree( rbg );
            return nullptr;
        }
    }

    return rbg;
}

void rbufGraphFree( struct rbufGraph *rbg ) {
    if( rbg == nullptr ) {
        return;
    }

    if( rbg->rb != nullptr ) {
        for( int i = 0; i < rbg->maxScale; ++i ) {
            rbufFree( rbg->rb[i] );
        }
        free( rbg->rb );
    }

    rbufMutexDelete( rbg->cycleMutex );
    free( rbg );
}

// Caller must stop any tasks using this graph before freeing it.
void rbufGraphFreeTasksMustBeStopped( struct rbufGraph *rbg ) { rbufGraphFree( rbg ); }

void rbufPush( struct rbuf *rb, float val ) {
    if( !rbufLock( rb ) ) {
        return;
    }

    if( rb->size == 0 || rb->data == nullptr ) {
        rbufUnlock( rb );
        return;
    }

    if( rb->count == rb->size ) {
        // The buffer is full, so this write evicts the oldest sample.
        rb->sum -= rb->data[rb->head];
    } else {
        ++rb->count;
    }

    rb->data[rb->head] = val;
    rb->sum += val;
    rb->avg = rb->sum / rb->count;

    ++rb->head;
    if( rb->head >= rb->size ) {
        rb->head = 0;
    }

    rbufUnlock( rb );
}

// Returns the highest full scale index, or 0 if none are full.
int rbufMaxScale( struct rbufGraph *rbg ) {
    if( rbg == nullptr || rbg->rb == nullptr ) {
        return -1;
    }

    int highestFullScale = 0;

    for( int i = 0; i < rbg->maxScale; ++i ) {
        struct rbuf *rb = rbg->rb[i];

        if( !rbufLock( rb ) ) {
            continue;
        }

        if( rb->count == rb->size ) {
            highestFullScale = i;
        }

        rbufUnlock( rb );
    }

    return highestFullScale;
}

// Calculates statistics over the most recent num valid samples.
// If num exceeds the valid sample count, uses all valid samples.
void rbufCalcRange( struct rbuf *rb, int num ) {
    if( !rbufLock( rb ) ) {
        return;
    }

    rbufCalcRangeUnlocked( rb, num );
    rbufUnlock( rb );
}

// Caller must hold rb->mutex.

void rbufCalcRangeUnlocked( struct rbuf *rb, int num ) {
    if( rb == nullptr || rb->data == nullptr || rb->size == 0 ) {
        return;
    }

    if( rb->count == 0 ) {
        rb->min = 0.0f;
        rb->max = 0.0f;
        rb->avg = 0.0f;
        return;
    }

    if( num <= 0 ) {
        return;
    }

    if( num > rb->count ) {
        num = rb->count;
    }

    // Samples are logically ordered from oldest at size - count
    // through newest at size - 1.
    int start = rb->size - rb->count;

    // Select the most recent `num` valid samples.
    start += rb->count - num;

    int firstIndex = rbufMapUnlocked( rb, start );

    if( firstIndex < 0 ) {
        return;
    }

    float low = rb->data[firstIndex];
    float high = low;
    float sum = 0.0f;

    for( int i = 0; i < num; ++i ) {
        int index = rbufMapUnlocked( rb, start + i );

        if( index < 0 ) {
            return;
        }

        float val = rb->data[index];

        if( val < low ) {
            low = val;
        }

        if( val > high ) {
            high = val;
        }

        sum += val;
    }

    rb->min = low;
    rb->max = high;
    rb->avg = sum / num;
}

void rbufCalcRangeUnlockedOld( struct rbuf *rb, int num ) {
    if( rb == nullptr || rb->data == nullptr || rb->size == 0 ) {
        return;
    }

    if( rb->count == 0 ) {
        rb->min = 0.0f;
        rb->max = 0.0f;
        rb->avg = 0.0f;
        return;
    }

    if( num <= 0 ) {
        return;
    }

    if( num > rb->count ) {
        num = rb->count;
    }

    // Logical indices 0..size-1 refer to buffer slots ordered from oldest
    // to newest. The valid samples occupy the final count logical slots.
    int start = rb->size - num;
    int firstIndex = rbufMapUnlocked( rb, start );

    if( firstIndex < 0 ) {
        return;
    }

    float low = rb->data[firstIndex];
    float high = low;
    float sum = 0.0f;

    for( int i = 0; i < num; ++i ) {
        int index = rbufMapUnlocked( rb, start + i );

        if( index < 0 ) {
            return;
        }

        float val = rb->data[index];

        if( val < low ) {
            low = val;
        }
        if( val > high ) {
            high = val;
        }

        sum += val;
    }

    rb->min = low;
    rb->max = high;
    rb->avg = sum / num;
}

float rbufGetNewest( struct rbuf *rb ) {
    if( !rbufLock( rb ) ) {
        return 0.0f;
    }

    float result = rbufGetNewestUnlocked( rb );
    rbufUnlock( rb );
    return result;
}

// Caller must hold rb->mutex.
float rbufGetNewestUnlocked( struct rbuf *rb ) {
    if( rb == nullptr || rb->count == 0 ) {
        return 0.0f;
    }

    int index = rbufMapUnlocked( rb, rb->size - 1 );
    return index >= 0 ? rb->data[index] : 0.0f;
}

float rbufGetOldest( struct rbuf *rb ) {
    if( !rbufLock( rb ) ) {
        return 0.0f;
    }

    float result = rbufGetOldestUnlocked( rb );
    rbufUnlock( rb );
    return result;
}

// Caller must hold rb->mutex.
float rbufGetOldestUnlocked( struct rbuf *rb ) {
    if( rb == nullptr || rb->count == 0 ) {
        return 0.0f;
    }

    int oldestLogicalIndex = rb->size - rb->count;
    int index = rbufMapUnlocked( rb, oldestLogicalIndex );

    return index >= 0 ? rb->data[index] : 0.0f;
}

void rbufCycle( struct rbufGraph *rbg, float val ) {
    if( rbg == nullptr || rbg->rb == nullptr || !rbufMutexValid( rbg->cycleMutex ) ) {
        return;
    }

    if( !rbufMutexTake( rbg->cycleMutex ) ) {
        return;
    }

    ++rbg->counter;

    for( int i = 0; i < rbg->maxScale; ++i ) {
        uint32_t period = 1UL << i;

        if( ( rbg->counter % period ) == 0 && rbg->rb[i] != nullptr ) {
            // rbufPush takes and releases this buffer's own mutex.
            rbufPush( rbg->rb[i], val );
        }
    }

    rbufMutexGive( rbg->cycleMutex );
}

// Internal mapping helper. Caller must hold rb->mutex.
int rbufMapUnlocked( struct rbuf *rb, int lIndex ) {
    if( rb == nullptr || rb->size == 0 || lIndex < 0 || lIndex >= rb->size ) {
        return -1;
    }

    return ( rb->head + lIndex ) % rb->size;
}

// Locks only while computing the index. If you also read mapped data,
// hold the lock across both operations instead.
int rbufMap( struct rbuf *rb, int lIndex ) {
    if( !rbufLock( rb ) ) {
        return -1;
    }

    int result = rbufMapUnlocked( rb, lIndex );
    rbufUnlock( rb );
    return result;
}

void rbufCalc( struct rbuf *rb ) {
    if( !rbufLock( rb ) ) {
        return;
    }

    if( rb->data == nullptr || rb->size == 0 ) {
        rbufUnlock( rb );
        return;
    }

    if( rb->count == 0 ) {
        rb->min = 0.0f;
        rb->max = 0.0f;
        rb->avg = 0.0f;
        rbufUnlock( rb );
        return;
    }

    int start = rb->size - rb->count;
    int firstIndex = rbufMapUnlocked( rb, start );

    if( firstIndex < 0 ) {
        rbufUnlock( rb );
        return;
    }

    rb->min = rb->data[firstIndex];
    rb->max = rb->data[firstIndex];

    for( int i = 1; i < rb->count; ++i ) {
        int index = rbufMapUnlocked( rb, start + i );

        if( index < 0 ) {
            rbufUnlock( rb );
            return;
        }

        float val = rb->data[index];

        if( val < rb->min ) {
            rb->min = val;
        }
        if( val > rb->max ) {
            rb->max = val;
        }
    }

    rb->avg = rb->sum / rb->count;
    rbufUnlock( rb );
}

float rbufCalcSlope( struct rbuf *rb ) {
    if( rb == nullptr || !rbufLock( rb ) ) {
        return NAN;
    }

    float sumX = 0.0f;
    float sumY = 0.0f;
    float sumXX = 0.0f;
    float sumXY = 0.0f;
    int count = 0;

    for( int i = 0; i < rb->count; ++i ) {
        int index = rbufMapUnlocked( rb, i );

        if( index >= 0 && index < rb->size ) {
            float x = i;
            float y = rb->data[index];

            sumX += x;
            sumY += y;
            sumXX += x * x;
            sumXY += x * y;
            ++count;
        } else {
            Serial.println( "rbuf index out of range" );
        }
    }

    rbufUnlock( rb );

    if( count < 2 ) {
        return NAN;
    }

    float denominator = count * sumXX - sumX * sumX;

    if( denominator == 0.0f ) {
        return NAN;
    }

    float slopePerSample = ( count * sumXY - sumX * sumY ) / denominator;

    return slopePerSample / 0.1f; // °C/s for 0.1 s sample intervals.
}

void rbufTest() {
    const int DP = 4;
    struct rbufGraph *rbg = rbufGraphInit( 10, DP );

    if( rbg == nullptr ) {
        return;
    }

    struct rbuf *rb = rbg->rb[0];

    for( int i = 0; i < DP + 2; ++i ) {
        Serial.printf( "\n---\nInserting item %d\n", i );
        rbufCycle( rbg, i + 10.25f );

        // Snapshot the table under the buffer mutex.
        float table[DP];

        if( rbufLock( rb ) ) {
            for( int j = 0; j < DP; ++j ) {
                int index = rbufMapUnlocked( rb, j );
                table[j] = ( index >= 0 ) ? rb->data[index] : 0.0f;
            }
            rbufUnlock( rb );
        } else {
            for( int j = 0; j < DP; ++j ) {
                table[j] = 0.0f;
            }
        }

        Serial.println( "Printing whole table:" );
        for( int j = 0; j < DP; ++j ) {
            Serial.printf( "data[%d] = %.3f\n", j, table[j] );
        }

        Serial.printf( "oldest = %.3f  newest = %.3f\n", rbufGetOldest( rb ), rbufGetNewest( rb ) );
    }

    // Ensure no other task is using rbg before freeing it.
    rbufGraphFree( rbg );
}

void rbufClearAll( struct rbufGraph *rbg ) {
    if( rbg == nullptr || rbg->rb == nullptr || !rbufMutexValid( rbg->cycleMutex ) ) {
        return;
    }

    // Serialize with rbufCycle while clearing the buffers.
    if( !rbufMutexTake( rbg->cycleMutex ) ) {
        return;
    }

    for( int i = 0; i < rbg->maxScale; ++i ) {
        struct rbuf *rb = rbg->rb[i];

        if( !rbufLock( rb ) ) {
            continue;
        }

        if( rb->data != nullptr ) {
            for( int j = 0; j < rb->size; ++j ) {
                rb->data[j] = 0.0f;
            }
        }

        rb->head = 0;
        rb->count = 0;
        rb->sum = 0.0f;
        rb->min = 0.0f;
        rb->max = 0.0f;
        rb->avg = 0.0f;

        rbufUnlock( rb );
    }

    rbufMutexGive( rbg->cycleMutex );
}
