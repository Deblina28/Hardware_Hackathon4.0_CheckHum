/* Cooperative task-boundary pause; never suspends a driver lock owner. */
#ifndef DIAGNOSTIC_GATE_H
#define DIAGNOSTIC_GATE_H
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
typedef struct { atomic_bool requested,acknowledged,started; } diagnostic_gate_t;
/* Called only between transactions by the resource owner. */
static inline bool diagnostic_gate_poll(diagnostic_gate_t *gate)
{
    bool paused=atomic_load(&gate->requested);
    if(paused){atomic_store(&gate->acknowledged,true);while(atomic_load(&gate->requested)){vTaskDelay(1);}atomic_store(&gate->acknowledged,false);}return paused;
}
/* Timeout withdraws the request and grants no access. */
static inline bool diagnostic_gate_take(diagnostic_gate_t *gate)
{
    if(!atomic_load(&gate->started)){return false;}atomic_store(&gate->requested,true);int64_t start=esp_timer_get_time();
    while(!atomic_load(&gate->acknowledged)){if(esp_timer_get_time()-start>2500000){atomic_store(&gate->requested,false);return false;}vTaskDelay(1);}return true;
}
static inline void diagnostic_gate_release(diagnostic_gate_t *gate){atomic_store(&gate->requested,false);while(atomic_load(&gate->acknowledged)){vTaskDelay(1);}}
#endif
