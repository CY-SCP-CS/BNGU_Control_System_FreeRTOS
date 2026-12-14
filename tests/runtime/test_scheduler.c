/* Native regression with deterministic preemption at the first health sample. */
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include "app_rtos.h"
#include "app_tasks.h"
#include "app_rtos_config.h"
#include "app_rtos_runtime_internal.h"
#include "app_rtos_objects.h"
#include "app_task_health_internal.h"
#include "app_rtos_time.h"

static jmp_buf stop;
static uint32_t now, flags, within_us;
static int delay_race;
static osThreadId_t can_handle;
const app_rtos_task_desc_t app_rtos_task_table[TASK_COUNT] = {
    [TASK_CAN] = {.enabled = 1, .handle = &can_handle, .start_flags = APP_RTOS_EVT_PORT_READY},
    [TASK_HEALTH] = {.start_flags = APP_RTOS_EVT_PORT_READY, .diagnostic_on_failure = 1},
};
const app_rtos_module_desc_t app_rtos_module_table[APP_HEALTH_MODULE_COUNT] = {
    [MODULE_IMU] = {"sample", 10, 1},
    [MODULE_POWER] = {"boundary", 10, 1},
    [MODULE_MAG] = {"expired", 10, 1},
};
uint32_t osKernelGetTickCount(void) { return now; }
uint32_t app_rtos_wakeup_delay_us(uint32_t tick) { return (now - tick) * 1000U + within_us; }
uint32_t app_rtos_cycles(void) { return 0; }
uint32_t app_rtos_elapsed_us(uint32_t start) { return within_us - start; }
uint32_t app_rtos_irq_lock(void) { return 0; }
void app_rtos_irq_unlock(uint32_t key) { assert(key == 0); }
osStatus_t osDelayUntil(uint32_t tick)
{
    now = tick;
    if (delay_race)
    {
        now += delay_race - 1;
        delay_race = 0;
        return osErrorParameter;
    }
    return osOK;
}
osStatus_t osDelay(uint32_t ticks)
{
    assert(ticks == APP_RTOS_EVENT_WAIT);
    longjmp(stop, 1);
}
uint32_t osThreadGetStackSpace(osThreadId_t id) { (void)id; return 512; }
uint32_t osThreadFlagsWait(uint32_t mask, uint32_t mode, uint32_t ticks)
{
    (void)mask; (void)mode; (void)ticks;
    return osFlagsErrorTimeout;
}
uint32_t osThreadFlagsSet(osThreadId_t id, uint32_t bits) { (void)id; return bits; }
osEventFlagsId_t osEventFlagsNew(const osEventFlagsAttr_t *attr)
{
    assert(attr);
    flags = 0;
    return &flags;
}
osStatus_t osEventFlagsDelete(osEventFlagsId_t id) { assert(id == &flags); return osOK; }
uint32_t osEventFlagsGet(osEventFlagsId_t id) { assert(id == &flags); return flags; }
uint32_t osEventFlagsSet(osEventFlagsId_t id, uint32_t bits)
{
    assert(id == &flags);
    flags |= bits;
    return flags;
}
uint32_t osEventFlagsWait(osEventFlagsId_t id, uint32_t wanted, uint32_t mode, uint32_t timeout)
{
    assert(id == &flags && (flags & wanted) && (mode & osFlagsNoClear) && timeout);
    return flags;
}
osStatus_t osMutexAcquire(osMutexId_t id, uint32_t ticks)
{
    (void)id; (void)ticks; return osOK;
}
osStatus_t osMutexRelease(osMutexId_t id) { (void)id; return osOK; }
bool app_rtos_object_mutex(osMutexId_t *m, const char *name)
{
    (void)m; (void)name; return true;
}
void app_rtos_object_mutex_delete(osMutexId_t *m) { (void)m; }
void app_rtos_memory_read(app_rtos_memory_t *m) { *m = (app_rtos_memory_t){8192, 4096, 4096}; }
bool app_rtos_snapshot_read(osMutexId_t m, const void *src, void *out, size_t size)
{
    (void)m; (void)src; (void)out; (void)size; return false;
}
bool app_rtos_module_read(unsigned i, app_rtos_module_status_t *v)
{
    if (i == MODULE_IMU)
    {
        ++now; /* an active producer refreshes across UINT32_MAX -> 0 */
        app_rtos_heartbeat(TASK_CAN);
    }
    v->valid = 1;
    v->tick = now - (i == MODULE_POWER ? 10U : i == MODULE_MAG ? 11U : 0U);
    return true;
}
void app_rtos_snapshot_write(osMutexId_t m, void *dst, const void *src, size_t size)
{
    (void)m; (void)dst;
    const app_sys_health_snapshot_t *h = src;
    assert(size == sizeof(*h) && h->tick == UINT32_MAX && now == 0);
    assert(h->module[MODULE_IMU].online && h->module[MODULE_POWER].online);
    assert(!h->module[MODULE_MAG].online && h->task[TASK_CAN].alive);
    longjmp(stop, 2);
}

int main(void)
{
    assert(app_rtos_startup_objects_init());
    app_rtos_publish_init(APP_RTOS_EVT_PORT_READY);
    app_tasks_wait_start(TASK_CAN);
    app_tasks_check_startup(TASK_CAN);
    app_rtos_publish_init(APP_RTOS_EVT_SYS_INIT_FAILED);
    if (!setjmp(stop)) { app_tasks_check_startup(TASK_CAN); assert(0); }
    if (!setjmp(stop)) { app_tasks_wait_start(TASK_CAN); assert(0); }
    app_tasks_wait_start(TASK_HEALTH);
    app_tasks_check_startup(TASK_HEALTH);
    app_rtos_startup_objects_deinit();
    assert(app_rtos_startup_objects_init());
    app_rtos_publish_init(APP_RTOS_EVT_PORT_READY | APP_RTOS_EVT_SYS_READY);
    uint32_t next = UINT32_MAX;
    now = 0;
    app_tasks_period_wait(TASK_CHAS, &next, 1);
    assert(next == 1 && app_rtos_task_stats[TASK_CHAS].missed == 2);
    within_us = 850;
    app_tasks_profile_end(TASK_CHAS, 100);
    assert(app_rtos_task_stats[TASK_CHAS].max_completion_us == 850);
    assert(app_rtos_task_stats[TASK_CHAS].deadline_misses == 0);
    within_us = 0;
    next = 2;
    delay_race = 1;
    app_tasks_period_wait(TASK_CHAS, &next, 1);
    now++;
    app_tasks_profile_end(TASK_CHAS, 0);
    assert(app_rtos_task_stats[TASK_CHAS].deadline_misses == 1);
    assert(app_rtos_task_stats[TASK_CHAS].max_completion_us == 1000);
    next = 4;
    delay_race = 2;
    app_tasks_period_wait(TASK_CHAS, &next, 1);
    assert(next == 6 && app_rtos_task_stats[TASK_CHAS].missed == 4);
    assert(!app_rtos_task_stats[TASK_CHAS].delay_errors);
    app_tasks_profile_end(TASK_CAN, 0);
    assert(!app_rtos_task_stats[TASK_CAN].deadline_misses);
    now = UINT32_MAX - APP_RTOS_HEALTH_PERIOD;
    switch (setjmp(stop))
    {
        case 0: Start_sys_health_Task(NULL); return 1;
        case 2: break;
        default: return 1;
    }
    puts("PASS startup ordering, periodic deadlines, tick wrap and health preemption");
    return 0;
}
