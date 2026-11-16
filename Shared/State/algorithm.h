#ifndef __ALGORITHMS_H__
#define __ALGORITHMS_H__

#include <stdint.h>

// Worker thread an algorithm runs on. Values index the STM worker threads
// (see Platform/STM/stm_main.c), so keep them contiguous from 0.
typedef enum {
    THREAD_10HZ  = 0, // 100 ms period
    THREAD_20HZ  = 1, // 50 ms period
    THREAD_30HZ  = 2, // 33 ms period
    THREAD_50HZ  = 3, // 20 ms period
    THREAD_100HZ = 4, // 10 ms period
    THREAD_RADIO_SEND = 5, // RADIO_SEND_THREAD_PERIOD
    THREAD_RADIO_RECV = 6, // 100 ms period
    THREAD_COUNT
} ThreadIdx;

// radio send period (ms); the sim sends as fast as possible for debugging
#ifdef SIM
#define RADIO_SEND_THREAD_PERIOD 10
#else
#define RADIO_SEND_THREAD_PERIOD 500
#endif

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