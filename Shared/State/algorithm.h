#ifndef __ALGORITHMS_H__
#define __ALGORITHMS_H__

#include <stdint.h>

// Worker thread an algorithm runs on. Values index the STM worker threads
// (see Platform/STM/stm_main.c), so keep them contiguous from 0.
typedef enum {
    THREAD_20HZ  = 0, // 50 ms period
    THREAD_30HZ  = 1, // 33 ms period
    THREAD_50HZ  = 2, // 20 ms period
    THREAD_100HZ = 3, // 10 ms period
    THREAD_RADIO_SEND = 4, // 100ms period
    THREAD_RADIO_RECV = 5, // 100ms period
    THREAD_COUNT
} ThreadIdx;

typedef struct Algorithm Algorithm;
typedef struct PlatformRuntime PlatformRuntime; 

struct Algorithm {
    void (*start)(Algorithm *self, PlatformRuntime *runtime);
    void (*loop)(Algorithm *self, PlatformRuntime *runtime);
    void (*stop)(Algorithm *self, PlatformRuntime *runtime);

    void *context; // working context for the algorithm, can be modified
    const void* params; // parameters passed into the specific algorithm object; can include stuff like pointers to other variables
    const void* configs; // static configs, typically passed from config.h; typically should just be constants
    ThreadIdx thread_idx; // worker thread to run on
};

#endif