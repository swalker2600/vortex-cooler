#ifndef RING_BUFFER_GRAPH_FLOAT_H
#define RING_BUFFER_GRAPH_FLOAT_H

#include <stddef.h>
#include <stdint.h>

#ifndef RBUF_USE_FREERTOS
#define RBUF_USE_FREERTOS 1
#endif

#if RBUF_USE_FREERTOS
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
typedef SemaphoreHandle_t RbufMutex;
#else
struct RbufMutex {
    bool unused;
};
#endif

struct rbuf {
    float *data;
    size_t size;
    size_t head;
    size_t count;

    float sum;
    float min;
    float max;
    float avg;

    RbufMutex mutex;
};

struct rbufGraph {
    struct rbuf **rb;
    int maxScale;
    int dataPoints;
    int curScale;
    uint32_t counter;

    RbufMutex cycleMutex;
};

bool rbufLock( struct rbuf *rb );
void rbufUnlock( struct rbuf *rb );

struct rbuf *rbufAlloc( int size );
void rbufFree( struct rbuf *rb );

struct rbufGraph *rbufGraphInit( int maxScale, int dataPoints );
void rbufGraphFree( struct rbufGraph *rbg );

// Caller must stop every task that can access rbg before calling this.
void rbufGraphFreeTasksMustBeStopped( struct rbufGraph *rbg );

void rbufPush( struct rbuf *rb, float val );
void rbufCycle( struct rbufGraph *rbg, float val );

int rbufMaxScale( struct rbufGraph *rbg );

void rbufCalc( struct rbuf *rb );
void rbufCalcRange( struct rbuf *rb, int num );
void rbufCalcRangeUnlocked( struct rbuf *rb, int num );

float rbufGetNewest( struct rbuf *rb );
float rbufGetNewestUnlocked( struct rbuf *rb );

float rbufGetOldest( struct rbuf *rb );
float rbufGetOldestUnlocked( struct rbuf *rb );

int rbufMap( struct rbuf *rb, int lIndex );
int rbufMapUnlocked( struct rbuf *rb, int lIndex );

float rbufCalcSlope( struct rbuf *rb );

void rbufClearAll( struct rbufGraph *rbg );
void rbufTest();

#endif // RING_BUFFER_GRAPH_FLOAT_H
