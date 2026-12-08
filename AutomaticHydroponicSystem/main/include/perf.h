// by claude code
/* perf.h -- Phase 1 real-time measurement infrastructure (STM32L4 / Cortex-M4 + FreeRTOS)
 *
 * Header-only; include once from main.c (inside USER CODE 0).
 *
 *  - DWT->CYCCNT cycle counter (core clock = 32 MHz in your config -> 31.25 ns/tick,
 *    wraps every ~134 s, so only ever subtract timestamps, never compare them)
 *  - per-task in-RAM stats: count, exec/response/latency min-max-avg, start-to-start gap,
 *    deadline misses
 *  - fixed-size TaskMeasurement records in a RAM ring (lock-free consumer)
 *  - SD flush (PERF.CSV, STATS.CSV, HW.CSV) done from the SD task, never from measured tasks
 *  - hardware/queue counters: CAN traffic, ring/queue high-water marks, drops
 *  - instrumentation self-cost (cycles spent inside measurement_record)
 *
 * Set PERF_ENABLE to 0 to compile all instrumentation out (A/B comparison).
 */
#ifndef PERF_H
#define PERF_H

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "stm32l4xx.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "sd_functions.h"

#ifndef PERF_ENABLE
#define PERF_ENABLE 1
#endif

/* ---- configuration ------------------------------------------------------ */
#define PERF_RING_SIZE        512U    /* power of two; 24 B each -> 12 KB of .bss */
#define PERF_FLUSH_THRESHOLD  128U    /* flush to SD when this many records are pending */
#define PERF_FLUSH_CHUNK      32U     /* records per f_write (must fit perf_fmt_buf) */
#define PERF_STATS_PERIOD_MS  10000U  /* STATS.CSV / HW.CSV snapshot period */
#define PERF_SD_POLL_MS       250U    /* SD task wakes at least this often to flush */

#define PERF_FLAG_MISS        0x01U

/* Task IDs (shared with the print/log code) */
#define TASK_ID_CAN_MSG_PROCESS 0
#define TASK_ID_SD_CARD         1
#define TASK_ID_PACING          2
#define TASK_ID_THROTTLE        3
#define TASK_ID_WIPER           4
#define TASK_ID_LCD             5
#define TASK_ID_LOG             6
#define TASK_ID_TELEMETRY       7   /* the SD flush job itself (measurement only) */
#define PERF_TASK_COUNT         8

#define PERF_MS_TO_CYCLES(ms) ((uint32_t)((SystemCoreClock / 1000U) * (uint32_t)(ms)))

typedef struct {
    const char *name;
    uint32_t deadline_us;   /* response-time deadline (release -> finish); 0 = none.  TUNE THESE. */
    uint32_t log_every;     /* write every Nth sample to PERF.CSV (stats always see every sample);
                               deadline misses are always logged.  Keeps SD traffic sane. */
} perf_task_cfg_t;

static const perf_task_cfg_t perf_cfg[PERF_TASK_COUNT] = {
    /* CAN_MSG_PROCESS */ {"CAN_MSG_PROCESS",  10000, 10},
    /* SD_CARD         */ {"SD_CARD",         500000,  1},
    /* PACING          */ {"PACING",           50000,  1},
    /* THROTTLE        */ {"THROTTLE",         50000,  1},
    /* WIPER           */ {"WIPER",            10000, 10},
    /* LCD             */ {"LCD",             100000,  1},
    /* LOG             */ {"LOG",                  0, 20},
    /* TELEMETRY       */ {"TELEMETRY",           0,  1},
};

/* ---- data types --------------------------------------------------------- */
typedef struct {
    uint32_t sequence;      /* global, increments for every record that wanted to be logged
                               (a gap in the CSV = ring overflow) */
    uint32_t task_count;    /* this task's total sample number (shows decimation) */
    uint32_t release_time;  /* DWT cycles */
    uint32_t start_time;
    uint32_t finish_time;
    uint8_t  task_id;
    uint8_t  flags;         /* bit0 = deadline missed */
} TaskMeasurement;

typedef struct {
    uint32_t count;
    uint32_t exec_min, exec_max;  uint64_t exec_sum;   /* start  -> finish  (cycles) */
    uint32_t resp_min, resp_max;  uint64_t resp_sum;   /* release-> finish  (cycles) */
    int32_t  lat_min,  lat_max;   int64_t  lat_sum;    /* release-> start   (cycles, signed) */
    uint32_t gap_min,  gap_max;   uint32_t last_start; /* start-to-start (meaningful for periodic tasks) */
    uint32_t misses;
} perf_stats_t;

typedef struct {
    uint32_t dev_id, dwt_ok;
    uint32_t can_rx_frames, can_rx_bytes, can_rx_ext, can_rx_dropped;
    uint32_t can_ring_max, can_sem_max;
    uint32_t print_q_max, print_q_fail, lcd_q_max, lcd_q_fail;
    uint32_t sd_notify_lost;
    uint32_t ring_overflow, ring_pending_max;
    uint32_t flush_count, flush_fail, flush_records;
    uint32_t ovh_min, ovh_max, ovh_n;  uint64_t ovh_sum;   /* cost of measurement_record() */
} perf_hw_t;

typedef struct { uint32_t release, start; bool open; } perf_span_t;

/* ---- state -------------------------------------------------------------- */
static TaskMeasurement perf_ring[PERF_RING_SIZE];
static volatile uint32_t perf_head = 0;   /* producers (under critical section) */
static volatile uint32_t perf_tail = 0;   /* single consumer: SD task */
static uint32_t perf_seq = 0;
static perf_stats_t perf_stats[PERF_TASK_COUNT];
static perf_hw_t perf_hw;
static uint32_t perf_deadline_cycles[PERF_TASK_COUNT];
static volatile uint32_t perf_sd_release_cycles = 0;  /* set by CAN task when it signals the SD task */
static char perf_fmt_buf[2048];
static uint32_t perf_last_stats_tick = 0;
static bool perf_hdr_done[3] = {false, false, false};

/* ---- timestamps --------------------------------------------------------- */
static void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static inline uint32_t measurement_timestamp(void)
{
    return DWT->CYCCNT;
}

static void perf_init(void)
{
    DWT_Init();
#if PERF_ENABLE
    memset(perf_stats, 0, sizeof(perf_stats));
    memset(&perf_hw, 0, sizeof(perf_hw));
    for (int i = 0; i < PERF_TASK_COUNT; i++) {
        perf_stats[i].exec_min = perf_stats[i].resp_min = perf_stats[i].gap_min = UINT32_MAX;
        perf_stats[i].lat_min = INT32_MAX;
        perf_stats[i].lat_max = INT32_MIN;
        perf_deadline_cycles[i] =
            (uint32_t)(((uint64_t)perf_cfg[i].deadline_us * SystemCoreClock) / 1000000ULL);
    }
    perf_hw.ovh_min = UINT32_MAX;
    perf_hw.dev_id  = DBGMCU->IDCODE & 0xFFFU;                       /* e.g. 0x415 = L47x/L48x, 0x461 = L49x/L4Ax */
    perf_hw.dwt_ok  = (DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) ? 0U : 1U;  /* 1 = CYCCNT implemented */
    printf("PERF: dev_id=0x%03lX dwt=%lu core=%lu Hz\r\n",
           (unsigned long)perf_hw.dev_id, (unsigned long)perf_hw.dwt_ok,
           (unsigned long)SystemCoreClock);
#endif
}

/* ---- recording ---------------------------------------------------------- */
/* Called by the measured task AFTER its work is finished. No printf, no blocking. */
static void measurement_record(uint8_t task_id, uint32_t release, uint32_t start, uint32_t finish)
{
#if PERF_ENABLE
    if (task_id >= PERF_TASK_COUNT) return;

    uint32_t t0   = DWT->CYCCNT;
    uint32_t exec = finish - start;
    uint32_t resp = finish - release;
    int32_t  lat  = (int32_t)(start - release);
    uint8_t  flags = 0;
    if (perf_deadline_cycles[task_id] != 0U && resp > perf_deadline_cycles[task_id]) {
        flags |= PERF_FLAG_MISS;
    }

    taskENTER_CRITICAL();

    perf_stats_t *s = &perf_stats[task_id];
    if (s->count != 0U) {
        uint32_t gap = start - s->last_start;
        if (gap < s->gap_min) s->gap_min = gap;
        if (gap > s->gap_max) s->gap_max = gap;
    }
    s->last_start = start;
    s->count++;
    if (exec < s->exec_min) s->exec_min = exec;
    if (exec > s->exec_max) s->exec_max = exec;
    s->exec_sum += exec;
    if (resp < s->resp_min) s->resp_min = resp;
    if (resp > s->resp_max) s->resp_max = resp;
    s->resp_sum += resp;
    if (lat < s->lat_min) s->lat_min = lat;
    if (lat > s->lat_max) s->lat_max = lat;
    s->lat_sum += lat;
    if (flags & PERF_FLAG_MISS) s->misses++;

    uint32_t every = perf_cfg[task_id].log_every ? perf_cfg[task_id].log_every : 1U;
    if ((flags & PERF_FLAG_MISS) || (s->count % every) == 0U) {
        uint32_t seq = perf_seq++;
        uint32_t pending = perf_head - perf_tail;
        if (pending >= PERF_RING_SIZE) {
            perf_hw.ring_overflow++;                 /* seq gap shows up in the CSV */
        } else {
            TaskMeasurement *m = &perf_ring[perf_head & (PERF_RING_SIZE - 1U)];
            m->sequence     = seq;
            m->task_count   = s->count;
            m->release_time = release;
            m->start_time   = start;
            m->finish_time  = finish;
            m->task_id      = task_id;
            m->flags        = flags;
            __DMB();
            perf_head++;
            if (pending + 1U > perf_hw.ring_pending_max) perf_hw.ring_pending_max = pending + 1U;
        }
    }

    uint32_t ovh = DWT->CYCCNT - t0;
    if (ovh < perf_hw.ovh_min) perf_hw.ovh_min = ovh;
    if (ovh > perf_hw.ovh_max) perf_hw.ovh_max = ovh;
    perf_hw.ovh_sum += ovh;
    perf_hw.ovh_n++;

    taskEXIT_CRITICAL();
#else
    (void)task_id; (void)release; (void)start; (void)finish;
#endif
}

/* Span helper: close the previous iteration at the TOP of the loop so `continue`
 * and early exits are measured correctly. */
static inline void perf_span_begin(perf_span_t *sp, uint32_t release)
{
    sp->release = release;
    sp->start   = measurement_timestamp();
    sp->open    = true;
}

static inline void perf_span_end(uint8_t task_id, perf_span_t *sp)
{
    if (sp->open) {
        sp->open = false;
        measurement_record(task_id, sp->release, sp->start, measurement_timestamp());
    }
}

/* ---- counters / high-water marks --------------------------------------- */
/* ISR context (CAN RX callback). Single writer for these fields. */
static inline void perf_note_can_rx(uint8_t dlc, bool ext, bool dropped,
                                    uint32_t ring_depth, uint32_t sem_count)
{
#if PERF_ENABLE
    perf_hw.can_rx_frames++;
    perf_hw.can_rx_bytes += dlc;
    if (ext) perf_hw.can_rx_ext++;
    if (dropped) perf_hw.can_rx_dropped++;
    if (ring_depth > perf_hw.can_ring_max) perf_hw.can_ring_max = ring_depth;
    if (sem_count  > perf_hw.can_sem_max)  perf_hw.can_sem_max  = sem_count;
#else
    (void)dlc; (void)ext; (void)dropped; (void)ring_depth; (void)sem_count;
#endif
}

/* Task context only. */
static inline void perf_note_print_put(osStatus_t st, uint32_t depth)
{
#if PERF_ENABLE
    taskENTER_CRITICAL();
    if (st != osOK) perf_hw.print_q_fail++;
    if (depth > perf_hw.print_q_max) perf_hw.print_q_max = depth;
    taskEXIT_CRITICAL();
#else
    (void)st; (void)depth;
#endif
}

static inline void perf_note_lcd_put(osStatus_t st, uint32_t depth)
{
#if PERF_ENABLE
    taskENTER_CRITICAL();
    if (st != osOK) perf_hw.lcd_q_fail++;
    if (depth > perf_hw.lcd_q_max) perf_hw.lcd_q_max = depth;
    taskEXIT_CRITICAL();
#else
    (void)st; (void)depth;
#endif
}

static inline void perf_note_sd_notify(osStatus_t st)
{
#if PERF_ENABLE
    if (st != osOK) perf_hw.sd_notify_lost++;   /* binary semaphore already pending */
#else
    (void)st;
#endif
}

/* ---- SD flush (call from the SD task only) ----------------------------- */
#if PERF_ENABLE
static bool perf_flush_records(void)    /* SD must be mounted */
{
    uint32_t head = perf_head;
    while (perf_tail != head) {
        uint32_t n = head - perf_tail;
        if (n > PERF_FLUSH_CHUNK) n = PERF_FLUSH_CHUNK;
        int off = 0;
        bool add_hdr = !perf_hdr_done[0];
        if (add_hdr) {
            off += snprintf(perf_fmt_buf, sizeof(perf_fmt_buf),
                            "seq,task,n,release,start,finish,flags\n");
        }
        for (uint32_t i = 0; i < n; i++) {
            const TaskMeasurement *m = &perf_ring[(perf_tail + i) & (PERF_RING_SIZE - 1U)];
            off += snprintf(perf_fmt_buf + off, sizeof(perf_fmt_buf) - (size_t)off,
                            "%lu,%u,%lu,%lu,%lu,%lu,%u\n",
                            (unsigned long)m->sequence, (unsigned)m->task_id,
                            (unsigned long)m->task_count, (unsigned long)m->release_time,
                            (unsigned long)m->start_time, (unsigned long)m->finish_time,
                            (unsigned)m->flags);
        }
        if (sd_append_file("PERF.CSV", perf_fmt_buf) != FR_OK) {
            perf_hw.flush_fail++;
            return false;                 /* keep records, retry next time */
        }
        if (add_hdr) perf_hdr_done[0] = true;
        perf_tail += n;
        perf_hw.flush_records += n;
    }
    return true;
}

static void perf_write_stats(uint32_t t_ms)   /* SD must be mounted */
{
    static perf_stats_t snap[PERF_TASK_COUNT];
    static perf_hw_t hw;

    taskENTER_CRITICAL();
    memcpy(snap, perf_stats, sizeof(snap));
    hw = perf_hw;
    taskEXIT_CRITICAL();

    /* STATS.CSV: one row per task per snapshot (all times in DWT cycles) */
    int off = 0;
    if (!perf_hdr_done[1]) {
        off += snprintf(perf_fmt_buf, sizeof(perf_fmt_buf),
            "t_ms,task,name,count,exec_min,exec_avg,exec_max,resp_min,resp_avg,resp_max,"
            "lat_min,lat_avg,lat_max,gap_min,gap_max,miss\n");
    }
    for (int i = 0; i < PERF_TASK_COUNT; i++) {
        const perf_stats_t *s = &snap[i];
        if (s->count == 0U) continue;
        off += snprintf(perf_fmt_buf + off, sizeof(perf_fmt_buf) - (size_t)off,
            "%lu,%d,%s,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%lu,%lu,%lu\n",
            (unsigned long)t_ms, i, perf_cfg[i].name, (unsigned long)s->count,
            (unsigned long)s->exec_min, (unsigned long)(s->exec_sum / s->count), (unsigned long)s->exec_max,
            (unsigned long)s->resp_min, (unsigned long)(s->resp_sum / s->count), (unsigned long)s->resp_max,
            (long)s->lat_min, (long)(s->lat_sum / (int64_t)s->count), (long)s->lat_max,
            (unsigned long)(s->gap_min == UINT32_MAX ? 0U : s->gap_min), (unsigned long)s->gap_max,
            (unsigned long)s->misses);
        if (off >= (int)sizeof(perf_fmt_buf) - 200) break;
    }
    if (sd_append_file("STATS.CSV", perf_fmt_buf) == FR_OK) perf_hdr_done[1] = true;
    else perf_hw.flush_fail++;

    /* HW.CSV: global counters / high-water marks */
    off = 0;
    if (!perf_hdr_done[2]) {
        off += snprintf(perf_fmt_buf, sizeof(perf_fmt_buf),
            "t_ms,core_hz,dev_id,dwt_ok,can_frames,can_bytes,can_ext,can_drop,can_ring_max,can_sem_max,"
            "print_q_max,print_q_fail,lcd_q_max,lcd_q_fail,sd_notify_lost,ring_overflow,ring_pending_max,"
            "flush_count,flush_fail,flush_records,ovh_min,ovh_avg,ovh_max,ovh_n\n");
    }
    off += snprintf(perf_fmt_buf + off, sizeof(perf_fmt_buf) - (size_t)off,
        "%lu,%lu,0x%03lX,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu\n",
        (unsigned long)t_ms, (unsigned long)SystemCoreClock, (unsigned long)hw.dev_id, (unsigned long)hw.dwt_ok,
        (unsigned long)hw.can_rx_frames, (unsigned long)hw.can_rx_bytes, (unsigned long)hw.can_rx_ext,
        (unsigned long)hw.can_rx_dropped, (unsigned long)hw.can_ring_max, (unsigned long)hw.can_sem_max,
        (unsigned long)hw.print_q_max, (unsigned long)hw.print_q_fail,
        (unsigned long)hw.lcd_q_max, (unsigned long)hw.lcd_q_fail,
        (unsigned long)hw.sd_notify_lost, (unsigned long)hw.ring_overflow, (unsigned long)hw.ring_pending_max,
        (unsigned long)hw.flush_count, (unsigned long)hw.flush_fail, (unsigned long)hw.flush_records,
        (unsigned long)(hw.ovh_n ? hw.ovh_min : 0U),
        (unsigned long)(hw.ovh_n ? (uint32_t)(hw.ovh_sum / hw.ovh_n) : 0U),
        (unsigned long)hw.ovh_max, (unsigned long)hw.ovh_n);
    if (sd_append_file("HW.CSV", perf_fmt_buf) == FR_OK) perf_hdr_done[2] = true;
    else perf_hw.flush_fail++;
}
#endif /* PERF_ENABLE */

/* Call once per SD-task loop iteration (after the GPS write is finished and its span closed). */
static void perf_service(void)
{
#if PERF_ENABLE
    uint32_t now = osKernelGetTickCount();
    uint32_t period_ticks = (PERF_STATS_PERIOD_MS * osKernelGetTickFreq()) / 1000U;
    bool due_stats = (uint32_t)(now - perf_last_stats_tick) >= period_ticks;
    bool due_flush = (perf_head - perf_tail) >= PERF_FLUSH_THRESHOLD;
    if (!due_stats && !due_flush) return;

    uint32_t t0 = measurement_timestamp();

    // if (sd_mount() != FR_OK) {
    //     perf_hw.flush_fail++;
    //     return;
    // }
    perf_flush_records();
    if (due_stats) {
        perf_last_stats_tick = now;
        perf_write_stats((uint32_t)(((uint64_t)now * 1000U) / osKernelGetTickFreq()));
    }
    // sd_unmount();

    perf_hw.flush_count++;
    measurement_record(TASK_ID_TELEMETRY, t0, t0, measurement_timestamp());
#endif
}

#endif /* PERF_H */
