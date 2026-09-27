#ifndef __ALGORITHMS_H__
#define __ALGORITHMS_H__

#include <stdint.h>

typedef struct Algorithm Algorithm;
typedef struct PlatformRuntime PlatformRuntime; 

struct Algorithm {
    void (*start)(Algorithm *self, PlatformRuntime *runtime);
    void (*loop)(Algorithm *self, PlatformRuntime *runtime);
    void (*stop)(Algorithm *self, PlatformRuntime *runtime);

    void *context; // working context for the algorithm, can be modified
    const void* params; // parameters passed into the specific algorithm object; can include stuff like pointers to other variables
    const void* configs; // static configs, typically passed from config.h; typically should just be constants
    uint8_t thread_idx; // thread index to run on (0 = 50Hz, 1 = 33Hz, 2 = 10Hz)
};

#endif