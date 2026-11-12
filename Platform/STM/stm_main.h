#ifndef __STM_MAIN_H__
#define __STM_MAIN_H__

// #define HITL_SIM

void stm_main(void); 

#ifdef HITL_SIM
void hitl_thread(void *arg);
#endif

#endif