/** @file test_submit.c
 * @brief Exercise the real CAN producer entry with unavailable and busy mailboxes.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "app_rtos.h"
#include "app_rtos_objects.h"
#include "app_task_can_internal.h"
#include "app_task_monitor.h"
#include "app_vehicle_can.h"
#include "app_tasks.h"

static unsigned drops, notifications, acquires;
static bool busy;
static unsigned handles;

bool app_rtos_object_queue(osMessageQueueId_t *queue, const char *name, uint32_t depth,
                           uint32_t size)
{
    assert(name && depth && size);
    *queue = (void *)(uintptr_t)++handles;
    return true;
}
bool app_rtos_object_mutex(osMutexId_t *mutex, const char *name)
{
    assert(name);
    *mutex = (void *)(uintptr_t)++handles;
    return true;
}
osStatus_t osMutexAcquire(osMutexId_t mutex, uint32_t timeout)
{
    assert(mutex && timeout == 0); /* A producer may never wait, even when busy. */
    ++acquires;
    return busy ? osErrorResource : osOK;
}
osStatus_t osMutexRelease(osMutexId_t mutex)
{
    assert(mutex && !busy);
    return osOK;
}
void app_rtos_count(unsigned index)
{
    assert(index == COUNT_CTRL_CAN_DROP);
    ++drops;
}
void app_rtos_notify_task(unsigned task, uint32_t flags)
{
    assert(task == TASK_CAN && flags == APP_RTOS_TF_DATA_READY);
    ++notifications;
}

/* MinGW keeps exported functions in the linked CAN object. These dependencies
 * belong to receive/worker paths; this producer test must never execute them. */
osStatus_t osMessageQueuePut(osMessageQueueId_t q, const void *m, uint8_t p, uint32_t t)
{
    (void)q;
    (void)m;
    (void)p;
    (void)t;
    assert(false);
    return osError;
}
osStatus_t osMessageQueueGet(osMessageQueueId_t q, void *m, uint8_t *p, uint32_t t)
{
    (void)q;
    (void)m;
    (void)p;
    (void)t;
    assert(false);
    return osError;
}
uint32_t osMessageQueueGetCount(osMessageQueueId_t q)
{
    (void)q;
    assert(false);
    return 0;
}
bool app_rtos_snapshot_read(osMutexId_t m, const void *s, void *d, size_t n)
{
    (void)m;
    (void)s;
    (void)d;
    (void)n;
    assert(false);
    return false;
}
void app_rtos_snapshot_write(osMutexId_t m, void *d, const void *s, size_t n)
{
    (void)m;
    (void)s;
    (void)d;
    (void)n;
    assert(false);
}
app_vehicle_can_result_t app_vehicle_can_decode(const app_can_frame_t *f, app_can_feedback_t *v,
                                                app_can_ctrl_msg_t *c, unsigned *i)
{
    (void)f;
    (void)v;
    (void)c;
    (void)i;
    assert(false);
    return APP_VEHICLE_CAN_INVALID;
}
unsigned app_vehicle_can_encode(const app_ctrl_can_msg_t *m,
                                app_can_frame_t f[APP_VEHICLE_CAN_MAX_FRAMES])
{
    (void)m;
    (void)f;
    assert(false);
    return 0;
}
void app_rtos_module_update(unsigned m, bool valid, uint32_t tick)
{
    (void)m;
    (void)valid;
    (void)tick;
    assert(false);
}
uint32_t app_rtos_init_status(void)
{
    assert(false);
    return 0;
}
uint32_t osKernelGetTickCount(void)
{
    assert(false);
    return 0;
}
bool app_rtos_can_transmit(const app_can_frame_t *f)
{
    (void)f;
    assert(false);
    return false;
}
void app_tasks_check_startup(unsigned task)
{
    (void)task;
    assert(false);
}
void app_tasks_wait_start(unsigned task)
{
    (void)task;
    assert(false);
}
uint32_t app_rtos_cycles(void)
{
    assert(false);
    return 0;
}
void app_tasks_profile_end(unsigned task, uint32_t start)
{
    (void)task;
    (void)start;
    assert(false);
}
void app_rtos_heartbeat(unsigned task)
{
    (void)task;
    assert(false);
}
void app_tasks_wait_event(unsigned task, uint32_t timeout)
{
    (void)task;
    (void)timeout;
    assert(false);
}
osStatus_t osDelay(uint32_t ticks)
{
    (void)ticks;
    assert(false);
    return osError;
}
void app_rtos_object_queue_delete(osMessageQueueId_t *q)
{
    (void)q;
    assert(false);
}
void app_rtos_object_mutex_delete(osMutexId_t *m)
{
    (void)m;
    assert(false);
}

/* Include the worker once so the existing expiry boundary tests can exercise
 * its static helper without exporting a production interface for tests. */
#include "../../Self_core/App/Modules/can/app_task_can.c"

static void test_output_expiry(void)
{
    app_can_frame_t f = {.bus = 2, .std_id = 0x1fe, .tick = 100};
    memset(f.data, 255, 8);
    assert(app_can_frame_prepare(&f, 120) && f.data[0] == 255);
    assert(app_can_frame_prepare(&f, 121) && f.data[0] == 0);
    f.bus = 1;
    f.std_id = 0x111;
    assert(app_can_frame_prepare(&f, 201) && f.data[1] == 0);
    f.std_id = 0x124;
    assert(!app_can_frame_prepare(&f, 121));
}

int main(void)
{
    test_output_expiry();
    app_ctrl_can_msg_t current = {.type = APP_CAN_GIM_CURRENT};
    app_rtos_ctrl_send(&current); /* Service not initialized. */
    assert(drops == 1 && acquires == 0 && notifications == 0);
    assert(app_task_can_init());
    app_rtos_ctrl_send(NULL);
    current.type = APP_CAN_OUTPUT_COUNT;
    app_rtos_ctrl_send(&current);
    assert(drops == 3 && acquires == 0);
    current.type = APP_CAN_GIM_CURRENT;
    app_rtos_ctrl_send(&current);
    current.value.current[0] = 42;
    app_rtos_ctrl_send(&current); /* Repeated type is a valid latest-value submission. */
    assert(notifications == 2 && drops == 3);
    busy = true;
    app_rtos_ctrl_send(&current);
    assert(drops == 4 && notifications == 2);
    app_can_frame_t heat = {.bus = 1, .std_id = 0x151, .dlc = 2};
    assert(!app_rtos_core_can_submit(&heat));
    assert(drops == 5 && notifications == 2);
    busy = false;
    assert(app_rtos_core_can_submit(&heat));
    assert(notifications == 3);
    heat.dlc = 8;
    assert(!app_rtos_core_can_submit(&heat));
    assert(notifications == 3);
    puts("PASS CAN producer: zero-wait, contention, invalid input, drop counters and auxiliary "
         "result");
    return 0;
}

app_vehicle_can_result_t app_vehicle_can2_decode(const app_can_frame_t *f, app_can_feedback_t *v,
                                                 unsigned *i)
{
    (void)f;
    (void)v;
    (void)i;
    assert(false);
    return APP_VEHICLE_CAN_INVALID;
}
unsigned app_vehicle_can2_encode(const app_ctrl_can_msg_t *m,
                                 app_can_frame_t f[APP_VEHICLE_CAN_MAX_FRAMES])
{
    (void)m;
    (void)f;
    assert(false);
    return 0;
}
