/*
 * app_cpu_stats.c
 *
 *  CPU 佔用統計的實作。設計理由見 app_cpu_stats.h 檔頭。
 *  ─────────────────────────────────────────────
 *  時間怎麼被拆開（TIM2 @100kHz，計時源由 app_runtime_stats.c 設定）：
 *
 *      SWITCHED_IN(t0) ────── task 執行 ────── SWITCHED_OUT(t1)
 *          └ 其間若有 ISR，時間記進 s_isr_in_slice，結算時從 task 扣掉
 *
 *      SWITCHED_OUT(t1) ── vTaskSwitchContext 選 task ── SWITCHED_IN(t2)
 *          └ (t2 - t1) 記進 [SCHED]
 *
 *  所以 Σ(各 task) + [ISR] + [SCHED] = 牆鐘時間，百分比會加總到 100%。
 *
 *  兩個已知的量測邊界（刻意接受，換取零額外 task 與極短的 hot path）：
 *    - PendSV 的組語 context save/restore 沒被括起來（它在 trace hook 之外），
 *      那幾十個 cycle 會落在 task 的切片裡。
 *    - ISR 呼叫 portYIELD_FROM_ISR() 之後到 handler 結束那幾行會落在 task 的
 *      切片裡（見 cpustats_isr_enter 上方的註解）。
 *
 *  Created on: Aug 20, 2026
 *      Author: xushu
 */

#include <string.h>

#include "stm32f407xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "app_cpu_stats.h"
#include "isr_port_config.h" /* 本檔提供 cpustats_isr_enter/exit 的實作 */

#define CPUSTATS_NAME_LEN   configMAX_TASK_NAME_LEN

/* 單一 ISR 的合理上限（TIM2 @100kHz → 10000 = 100ms）。超過就當成計數器
 * 狀態被打亂，整筆丟棄：累加器是單調遞增的，混進一筆垃圾會永久污染。 */
#define CPUSTATS_ISR_MAX    10000U

/* 直接讀 TIM2->CNT。不呼叫 ulGetRunTimeCounterValue()：這條路徑每次
 * context switch 都會走，省掉一次函式呼叫。TIM2 的設定歸 app_runtime_stats.c 管。 */
static inline uint32_t cpustats_cnt(void)
{
    return TIM2->CNT;
}

/* ───────────── hot path 狀態（PendSV / ISR 脈絡更新）─────────────
 * 這些只在「中斷被遮蔽」的情境下被改：
 *   - trace hook 跑在 vTaskSwitchContext 內，basepri 已擋掉 prio >= 5 的 IRQ。
 *   - ISR hook 自己把 basepri 拉到 MAX_SYSCALL(5)。不能再靠「app IRQ 同優先權、
 *     彼此不搶」：I2C1 是 prio 5，會打斷 prio 6 的 USART / DMA / EXTI。
 *   - 取快照的 cpustats_snapshot 用 taskENTER_CRITICAL，一樣是 basepri = 5。 */
static volatile uint32_t s_acc[CPUSTATS_SLOTS];          /* 各 slot 累計 counter */
static void    *volatile s_handle[CPUSTATS_TASK_SLOTS];
static char              s_name[CPUSTATS_TASK_SLOTS][CPUSTATS_NAME_LEN];
static volatile uint32_t s_ntasks;

static volatile uint32_t s_cur;          /* 目前執行中 task 的 slot */
static volatile uint8_t  s_cur_valid;    /* 0 = 還不知道（BSS 歸零即為初始值）*/
static volatile uint32_t s_t_in;         /* 最近一次 SWITCHED_IN 的 TIM2 值 */
static volatile uint32_t s_t_out;        /* 最近一次 SWITCHED_OUT 的 TIM2 值 */
static volatile uint8_t  s_have_out;
static volatile uint32_t s_t_start;      /* 第一次 SWITCHED_IN（= 統計起點）*/
static volatile uint8_t  s_started;

static volatile uint32_t s_isr_in_slice; /* 本切片內累積的 ISR 時間 */
static volatile uint8_t  s_isr_active;
static volatile uint32_t s_isr_owner;    /* 開始這段計時的 ISR（IPSR 例外編號）*/
static volatile uint32_t s_isr_t0;

/* ───────────── 取樣器狀態（只在 task 脈絡碰）─────────────
 * Display(prio1) 寫、Console(prio2) 讀，後者會搶前者，故用
 * vTaskSuspendAll() 互斥——不必遮中斷，比 critical section 溫和。 */
static uint32_t s_prev[CPUSTATS_SLOTS];
static uint32_t s_prev_t;
static uint8_t  s_prev_valid;
static uint16_t s_hist[CPUSTATS_SLOTS][CPUSTATS_HIST_LEN];   /* 千分比，環形 */
static uint32_t s_hist_head;             /* 下一個要寫的位置 */
static uint32_t s_hist_count;
static uint16_t s_peak[CPUSTATS_SLOTS];

/* ═════════════════════ hot path hooks ═════════════════════ */

void cpustats_switched_out(void)
{
    uint32_t now = cpustats_cnt();

    if (s_cur_valid) {
        /* 減法用 uint32 模運算，TIM2 繞回（約 11.9 小時）自動正確。 */
        uint32_t slice = now - s_t_in;
        uint32_t isr   = s_isr_in_slice;
        if (isr > slice) {
            isr = slice;              /* 理論上不會發生；夾住免得下溢 */
        }
        s_acc[s_cur] += slice - isr;
    }

    /* 把「未結算區間的起點」推到現在。正常流程下 switched_in 馬上會再覆寫它，
     * 這行只是維持 s_t_in 的不變式（= 尚未計入 s_acc 的那段從哪開始），
     * 免得日後有人在 OUT→IN 之間取快照時把同一段時間算兩次。 */
    s_t_in     = now;
    s_isr_in_slice = 0;

    s_t_out    = now;
    s_have_out = 1;
}

void cpustats_switched_in(void *tcb)
{
    uint32_t now = cpustats_cnt();
    uint32_t idx = CPUSTATS_TASK_SLOTS;   /* = 沒找到 */

    if (!s_started) {
        s_started = 1;
        s_t_start = now;                  /* 統計起點：排程器啟動的那一刻 */
    } else if (s_have_out) {
        /* OUT → IN 之間就是 vTaskSwitchContext 選 task 的成本。 */
        s_acc[CPUSTATS_SLOT_SCHED] += now - s_t_out;
    }
    s_have_out = 0;

    for (uint32_t i = 0; i < s_ntasks; i++) {
        if (s_handle[i] == tcb) {
            idx = i;
            break;
        }
    }

    /* 第一次見到這支 task：登記，並且「當場複製名字」。不能只存指標之後再查——
     * task 被刪除後 TCB 會還給 heap，屆時 pcTaskGetName 就是 use-after-free
     * （本專案的 bootstrap task 就會自我刪除）。整支程式最多只走進來 12 次。 */
    if ((idx == CPUSTATS_TASK_SLOTS) && (s_ntasks < CPUSTATS_TASK_SLOTS)) {
        const char *nm = pcTaskGetName((TaskHandle_t)tcb);
        uint32_t    k  = 0;

        idx = s_ntasks;
        s_handle[idx] = tcb;
        while ((k < (CPUSTATS_NAME_LEN - 1U)) && (nm[k] != '\0')) {
            s_name[idx][k] = nm[k];
            k++;
        }
        s_name[idx][k] = '\0';
        s_ntasks = idx + 1U;
    }

    if (idx < CPUSTATS_TASK_SLOTS) {
        s_cur       = idx;
        s_cur_valid = 1;
    } else {
        s_cur_valid = 0;                  /* slot 用完了，這支不計 */
    }

    s_t_in         = now;
    s_isr_in_slice = 0;
}

/*
 * ISR 進出 —— ISR_PORT_ENTER/EXIT 巨集的實作，由 isr_port_config.h 接上。
 * driver 只認巨集，不認本模組；沒有 config 檔的專案巨集為空，這兩支不會被連結。
 *
 * 巢狀：enter 記下開始計時的是哪支 ISR（owner），只有 owner 的 exit 才結算。
 * I2C1(prio 5) 打斷 prio 6 的 ISR 時，I2C 的 enter / exit 都不動，回到外層的
 * exit 才把整段算進 [ISR]。
 *
 * 多出來的 exit 會被忽略：callback 裡的 portYIELD_FROM_ISR() 自帶
 * traceISR_EXIT()，會先結算（之後到 handler 結束那幾行算進 task），handler
 * 最後的 ISR_PORT_EXIT() 就落空。漏掉 exit 則不行，[ISR] 會停止累計 ——
 * 每條 return 路徑都要走到 ISR_PORT_EXIT()（isr_port.h 的使用約定）。
 *
 * 遮中斷：I2C1(prio 5) 會打斷 prio 6 的 ISR，enter / exit 又都是
 * read-modify-write，被插在中間就會重複計算或 lost update。basepri 拉到
 * MAX_SYSCALL(5) 就擋得住；不能用 taskENTER_CRITICAL()，在 ISR 裡會踩
 * configASSERT。
 */

/* 目前執行中的例外編號（0 = thread mode；IRQn + 16 = 外部中斷）。 */
static inline uint32_t cpustats_ipsr(void)
{
    uint32_t ipsr;
    __asm volatile ("mrs %0, ipsr" : "=r" (ipsr));
    return ipsr;
}

void cpustats_isr_enter(void)
{
    UBaseType_t mask = portSET_INTERRUPT_MASK_FROM_ISR();

    if (!s_isr_active) {                  /* 已在計時 = 巢狀進來的，不動 */
        s_isr_active = 1;
        s_isr_owner  = cpustats_ipsr();
        s_isr_t0     = cpustats_cnt();
    }

    portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);
}

void cpustats_isr_exit(void)
{
    UBaseType_t mask = portSET_INTERRUPT_MASK_FROM_ISR();

    /* 只有一個出口：中途 return 會漏掉恢復 basepri。
     * 沒在計時（多出來的 exit）或不是 owner（巢狀進來的 ISR）：忽略。 */
    if (s_isr_active && (s_isr_owner == cpustats_ipsr())) {
        uint32_t d = cpustats_cnt() - s_isr_t0;

        s_isr_active = 0;
        if (d <= CPUSTATS_ISR_MAX) {      /* 超過上限：當成計數器亂掉，整筆丟棄 */
            s_isr_in_slice           += d;    /* 結算切片時要從 task 扣掉 */
            s_acc[CPUSTATS_SLOT_ISR] += d;
        }
    }

    portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);
}

/* ═════════════════════ 取樣與查詢（task 脈絡）═════════════════════ */

/*
 * 把累加表複製出來，並且「虛擬結算」當下這支 task 的未完成切片。
 * 少了這一步，呼叫者（Display 或 Console）永遠低報自己，而且各 slot
 * 加總不到 100%——這正是 kernel 內建 run-time stats 的老問題。
 * 只加在複製出來的副本上，不動 s_acc，所以不影響下一次的差值計算。
 */
static void cpustats_snapshot(uint32_t *dst, uint32_t *p_now, uint32_t *p_ntasks)
{
    taskENTER_CRITICAL();
    {
        uint32_t now = cpustats_cnt();

        for (uint32_t i = 0; i < CPUSTATS_SLOTS; i++) {
            dst[i] = s_acc[i];
        }
        if (s_cur_valid) {
            uint32_t slice = now - s_t_in;
            uint32_t isr   = s_isr_in_slice;
            if (isr > slice) {
                isr = slice;
            }
            dst[s_cur] += slice - isr;
        }
        *p_now = now;
        /* s_ntasks 一併在鎖內讀：新 task 是在 PendSV 脈絡註冊的，鎖外讀會
         * 拿到跟 dst[] 不同一刻的數量。 */
        if (p_ntasks != NULL) {
            *p_ntasks = s_ntasks;
        }
    }
    taskEXIT_CRITICAL();
}

void cpustats_sample(void)
{
    uint32_t cur[CPUSTATS_SLOTS];
    uint32_t now;

    cpustats_snapshot(cur, &now, NULL);

    vTaskSuspendAll();
    {
        if (!s_prev_valid) {
            memcpy(s_prev, cur, sizeof(s_prev));
            s_prev_t     = now;
            s_prev_valid = 1;
        } else {
            uint32_t dt = now - s_prev_t;

            if (dt != 0U) {
                for (uint32_t i = 0; i < CPUSTATS_SLOTS; i++) {
                    uint32_t d  = cur[i] - s_prev[i];
                    /* 先乘後除、用 64-bit：區間 100ms 時分母才 10000，
                     * 兩段式整數除法的量化誤差會吃掉整個小數位。 */
                    uint32_t pm = (uint32_t)(((uint64_t)d * 1000U) / dt);

                    if (pm > 1000U) {
                        pm = 1000U;       /* 邊界誤差夾住 */
                    }
                    s_hist[i][s_hist_head] = (uint16_t)pm;
                    if ((uint16_t)pm > s_peak[i]) {
                        s_peak[i] = (uint16_t)pm;
                    }
                    s_prev[i] = cur[i];
                }
                s_prev_t = now;

                s_hist_head = (s_hist_head + 1U) % CPUSTATS_HIST_LEN;
                if (s_hist_count < CPUSTATS_HIST_LEN) {
                    s_hist_count++;
                }
            }
        }
    }
    (void)xTaskResumeAll();
}

/* 最近 n 筆取樣的平均（千分比）。呼叫端已持有 vTaskSuspendAll()。 */
static uint16_t cpustats_recent_avg(uint32_t slot, uint32_t n)
{
    uint32_t sum = 0;
    uint32_t idx = s_hist_head;

    if (s_hist_count == 0U) {
        return 0;
    }
    if (n > s_hist_count) {
        n = s_hist_count;
    }
    for (uint32_t k = 0; k < n; k++) {
        idx = (idx + CPUSTATS_HIST_LEN - 1U) % CPUSTATS_HIST_LEN;
        sum += s_hist[slot][idx];
    }
    return (uint16_t)(sum / n);
}

uint32_t cpustats_get(cpustats_slot_t *out, uint32_t max)
{
    uint32_t cur[CPUSTATS_SLOTS];
    uint32_t now;
    uint32_t elapsed;
    uint32_t ntasks;
    uint32_t n;

    cpustats_snapshot(cur, &now, &ntasks);
    elapsed = now - s_t_start;

    n = ntasks + 2U;                      /* task + [ISR] + [SCHED] */
    if (n > max) {
        n = max;
    }

    vTaskSuspendAll();
    {
        for (uint32_t i = 0; i < n; i++) {
            uint32_t slot;

            if (i < ntasks) {
                slot          = i;
                out[i].name   = s_name[i];
                out[i].handle = s_handle[i];
            } else {
                slot          = CPUSTATS_TASK_SLOTS + (i - ntasks);
                out[i].name   = (slot == CPUSTATS_SLOT_ISR) ? "[ISR]" : "[SCHED]";
                out[i].handle = NULL;
            }

            /* CPU%：最近 1 秒（10 筆 100ms 取樣）的平均。單看最後一筆會
             * 太跳，看開機至今又會被啟動後的閒置稀釋掉。 */
            out[i].slot    = (uint8_t)slot;
            out[i].cur_pm  = cpustats_recent_avg(slot, 1000U / CPUSTATS_SAMPLE_MS);
            out[i].peak_pm = s_peak[slot];
            out[i].avg_pm  = (elapsed != 0U)
                           ? (uint16_t)(((uint64_t)cur[slot] * 1000U) / elapsed)
                           : (uint16_t)0U;
        }
    }
    (void)xTaskResumeAll();

    return n;
}

uint32_t cpustats_hist(uint32_t slot, uint16_t *out, uint32_t max)
{
    uint32_t n;

    if (slot >= CPUSTATS_SLOTS) {
        return 0;
    }

    vTaskSuspendAll();
    {
        n = (s_hist_count < max) ? s_hist_count : max;
        /* 由舊到新：head 是下一個要寫的位置，往回推 n 格就是最舊的一筆。 */
        for (uint32_t k = 0; k < n; k++) {
            uint32_t idx = (s_hist_head + CPUSTATS_HIST_LEN - n + k) % CPUSTATS_HIST_LEN;
            out[k] = s_hist[slot][idx];
        }
    }
    (void)xTaskResumeAll();

    return n;
}

void cpustats_reset(void)
{
    vTaskSuspendAll();
    {
        memset(s_peak, 0, sizeof(s_peak));
        memset(s_hist, 0, sizeof(s_hist));
        s_hist_head  = 0;
        s_hist_count = 0;
        s_prev_valid = 0;                 /* 下一次取樣重新建立基準 */
    }
    (void)xTaskResumeAll();
}
