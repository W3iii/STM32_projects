/*
 * driver_i2c1.c
 *
 * I2C1 driver implementation
 *
 *  Created on: May 18, 2026
 *      Author: xushu
 */

#include "driver_i2c1.h"
#include "stm32f407xx.h"
#include "systick.h"
#include "driver_rcc.h"     /* rcc_pclk1_hz()：I2C1 在 APB1 */
#include "bus_port.h"       /* 非同步交易的等待/喚醒（RTOS 中立）*/
#include "isr_port.h"       /* ISR 計時掛勾；沒有 isr_port_config.h 時展開成空 */

/* ========================================================================= */
/*                       Register bit definitions                            */
/* (stm32f407xx.h 沒提供 I2C bit macro，這裡自己定義，避免裸 (1<<n))         */
/* ========================================================================= */

/* CR1 */
#define I2C_CR1_PE          (1U << 0)    /* Peripheral enable */
#define I2C_CR1_START       (1U << 8)    /* Start generation */
#define I2C_CR1_STOP        (1U << 9)    /* Stop generation */
#define I2C_CR1_ACK         (1U << 10)   /* ACK enable */
#define I2C_CR1_POS         (1U << 11)   /* ACK position (for 2-byte read) */
#define I2C_CR1_SWRST       (1U << 15)   /* Software reset */

/* SR1 */
#define I2C_SR1_SB          (1U << 0)    /* Start bit sent */
#define I2C_SR1_ADDR        (1U << 1)    /* Address sent / matched */
#define I2C_SR1_BTF         (1U << 2)    /* Byte transfer finished */
#define I2C_SR1_RXNE        (1U << 6)    /* RX data register not empty */
#define I2C_SR1_TXE         (1U << 7)    /* TX data register empty */
#define I2C_SR1_AF          (1U << 10)   /* Acknowledge failure (= NACK) */
#define I2C_SR1_ARLO        (1U << 9)    /* Arbitration lost */
#define I2C_SR1_BERR        (1U << 8)    /* Bus error */
#define I2C_SR1_OVR         (1U << 11)   /* Overrun/underrun */

/* SR2 */
#define I2C_SR2_MSL         (1U << 0)    /* Master mode */
#define I2C_SR2_BUSY        (1U << 1)    /* Bus busy */

/* CCR：時序設定 */
#define I2C_CCR_FS          (1U << 15)   /* 0 = standard mode, 1 = fast mode */
#define I2C_CCR_DUTY        (1U << 14)   /* fast mode 的 Tlow/Thigh 比例 */

/* CR2：中斷致能（中斷驅動的非同步讀取用，polling 路徑不會開這些）*/
#define I2C_CR2_ITERREN     (1U << 8)    /* 錯誤中斷（BERR/ARLO/AF/OVR）*/
#define I2C_CR2_ITEVTEN     (1U << 9)    /* 事件中斷（SB/ADDR/BTF/STOPF）*/
#define I2C_CR2_ITBUFEN     (1U << 10)   /* 緩衝區中斷（TXE/RXNE），與 ITEVTEN 併用 */

/* ========================================================================= */
/*                          Configuration                                    */
/* ========================================================================= */

/* I2C1 在 APB1 → fCK = rcc_pclk1_hz()（目前 42MHz）。CR2 FREQ / CCR / TRISE
 * 都由它即時推導（見 i2c1_init），改 PLL 設定不用再動這裡。 */

/* 每個 flag 等待的 timeout（ms）
 * 400kHz 下讀 14 byte 約 0.4ms，100ms 綽綽有餘，
 * 又不會在真的斷線時讓使用者等太久。
 */
#define I2C_TIMEOUT_MS      100U


/* ========================================================================= */
/*                          GPIO setup (shared)                              */
/* ========================================================================= */

/*
 * 設定 PB8/PB9 為 I2C1 AF mode（open-drain + pull-up）
 * init 和 bus_recovery 結束後都會呼叫，所以抽成 static helper（決策 2）
 */
static void i2c1_gpio_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;

    /* PB8 = I2C1_SCL, PB9 = I2C1_SDA → AF mode
     * （SCL 從 PB6 改到 PB8，把 PB6 讓給 USART1_TX）*/
    GPIOB->MODER &= ~(0x3U << (8 * 2));
    GPIOB->MODER |=  (GPIO_MODER_AF << (8 * 2));
    GPIOB->MODER &= ~(0x3U << (9 * 2));
    GPIOB->MODER |=  (GPIO_MODER_AF << (9 * 2));

    /* PB8/PB9 都在 AFRH（pin 8~15）*/
    GPIOB->AFRH &= ~(0xFU << ((8 - 8) * 4));
    GPIOB->AFRH |=  (GPIO_AF4_I2C1 << ((8 - 8) * 4));
    GPIOB->AFRH &= ~(0xFU << ((9 - 8) * 4));
    GPIOB->AFRH |=  (GPIO_AF4_I2C1 << ((9 - 8) * 4));

    /* I2C 必須 open-drain + pull-up */
    GPIOB->OTYPER |= (1U << 8);
    GPIOB->OTYPER |= (1U << 9);
    GPIOB->PUPDR &= ~(0x3U << (8 * 2));
    GPIOB->PUPDR |=  (0x1U << (8 * 2));
    GPIOB->PUPDR &= ~(0x3U << (9 * 2));
    GPIOB->PUPDR |=  (0x1U << (9 * 2));
}


/* ========================================================================= */
/*                          Wait helpers                                     */
/* ========================================================================= */

/*
 * 等某個 SR1 flag 變 1，有 timeout。
 * 用於 SB / TXE / BTF / RXNE 這些「正常情況一定會來」的 flag。
 *
 * 回傳：
 *   I2C_OK          flag 來了
 *   I2C_ERR_TIMEOUT 超時（bus stuck）
 */
static i2c_status_t wait_flag(uint32_t flag)
{
    uint32_t start = systick_get_ms();
    while (!(I2C1->SR1 & flag)) {
        if ((systick_get_ms() - start) >= I2C_TIMEOUT_MS) {
            return I2C_ERR_TIMEOUT;
        }
    }
    return I2C_OK;
}

/*
 * 專門等 ADDR flag，因為送完位址後有兩種結果：
 *   - slave 存在 → 回 ACK → ADDR flag 置位
 *   - slave 不存在 → 回 NACK → AF flag 置位
 * 所以這裡要同時監看 ADDR 和 AF。
 *
 * 回傳：
 *   I2C_OK          ADDR 來了（slave 有回應）
 *   I2C_ERR_NACK    AF 置位（slave 沒回應），已清 AF + 送 STOP
 *   I2C_ERR_TIMEOUT 兩個都沒來
 */
static i2c_status_t wait_addr(void)
{
    uint32_t start = systick_get_ms();
    while (!(I2C1->SR1 & I2C_SR1_ADDR)) {
        if (I2C1->SR1 & I2C_SR1_AF) {
            I2C1->SR1 &= ~I2C_SR1_AF;       /* 清 AF flag */
            I2C1->CR1 |= I2C_CR1_STOP;      /* 收尾，釋放 bus */
            return I2C_ERR_NACK;
        }
        if ((systick_get_ms() - start) >= I2C_TIMEOUT_MS) {
            return I2C_ERR_TIMEOUT;
        }
    }
    return I2C_OK;
}

/*
 * 每筆交易的開頭（polling / async / scan 都走這裡）：等上一筆的 STOP 真的
 * 送完，才碰 CR1，然後發 START。
 *
 * `CR1 |= STOP` 只是提出請求，函式寫完就 return 了，硬體還要 1～3µs 才在線上
 * 產生 STOP、把 CR1.STOP 清掉。RM0090 規定 STOP/START/PEC 還沒被硬體清除前，
 * 軟體不能寫 CR1：`CR1 |= X` 是讀-改-寫，讀到 STOP=1、硬體剛好在這時清掉、
 * 再寫回 1，就變成第二個 STOP 請求，會把下一筆剛發出的 START 打斷。
 *
 * 實際踩到：ina219_init() 是 polling 寫設定後馬上 async 讀回，async 開頭的
 * `CR1 |= ACK` 落進這個窗口。現場是 state=ADDR_W、只進過一次 ISR、SR1=0、
 * SR2=0（MSL/BUSY 都清了），每次開機都失敗；改到不相干的檔案、程式碼位置
 * 一移就會出現或消失。
 *
 * 所以規則是：STOP 之後不再寫 CR1（ACK/POS 不在交易結尾恢復），一律等到
 * 下一筆開頭，確定 STOP 清掉、bus 空了，才一次設好 ACK=1、POS=0 再 START。
 * 正常只等 1～3µs；真的卡住，上限約幾百µs，之後交給各自的逾時處理。
 */
static void i2c_begin(void)
{
    uint32_t spin = 20000U;     /* @168MHz 約數百µs */
    while ((I2C1->CR1 & I2C_CR1_STOP) && spin) {
        spin--;
    }
    spin = 20000U;
    while ((I2C1->SR2 & I2C_SR2_BUSY) && spin) {
        spin--;
    }

    I2C1->CR1 = (I2C1->CR1 | I2C_CR1_ACK) & ~I2C_CR1_POS;   /* 交易預設值 */
    I2C1->CR1 |= I2C_CR1_START;
}


/* ========================================================================= */
/*                          Initialization                                   */
/* ========================================================================= */

void i2c1_init(void)
{
    i2c1_gpio_init();

    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    /* 先 disable，才能改設定 */
    I2C1->CR1 &= ~I2C_CR1_PE;

    /* 軟體 reset 一下，清掉可能殘留的狀態（保險） */
    I2C1->CR1 |=  I2C_CR1_SWRST;
    I2C1->CR1 &= ~I2C_CR1_SWRST;

    uint32_t pclk1     = rcc_pclk1_hz();           /* APB1 實際頻率（Hz）*/
    uint32_t pclk1_mhz = pclk1 / 1000000U;         /* = 42 */

    /* CR2 FREQ：告訴硬體 APB1 頻率（MHz），有效範圍 2~50 */
    I2C1->CR2 = pclk1_mhz;

    /* CCR：fast mode 400kHz，DUTY = 0（Tlow/Thigh = 2）
     *   CCR = APB1 / (3 × I2C_speed) = 42M / (3 × 400k) = 35
     *
     * 為什麼從 100kHz 改成 400kHz：Sensor task 每 10ms 讀一次 MPU6050 的
     * 14-byte burst，100kHz 下這筆交易要 ~1.5ms，而 driver 是 busy-wait，
     * 那 1.5ms 全部算成 CPU 時間 —— 實測 sensor 佔 16.2%（`tasks` 指令）。
     * 400kHz 把傳輸時間壓到 ~0.4ms，同一筆交易的 CPU 成本降到約四分之一。
     *
     * MPU6050 與 INA219 都支援 fast mode（規格書皆標示 400kHz）。若換到
     * 拉電阻較弱或線較長的板子出現 NACK / bus stuck，把下面兩行改回
     * standard mode 即可（CCR = pclk1 / (2 × 100000)、TRISE = pclk1_mhz + 1）。 */
    I2C1->CCR = I2C_CCR_FS | (pclk1 / (3U * 400000U));

    /* TRISE：上升時間上限 / TPCLK1 + 1。
     * standard mode 上限 1000ns → pclk1_mhz + 1
     * fast mode     上限  300ns → pclk1_mhz × 300 / 1000 + 1 = 13 */
    I2C1->TRISE = (pclk1_mhz * 300U) / 1000U + 1U;

    /* 啟用 */
    I2C1->CR1 |= I2C_CR1_PE;

    /* NVIC：事件與錯誤兩支 IRQ，給中斷驅動的 i2c1_read_regs_async() 用。
     * 這裡只是「開起來」，CR2 的 ITEVTEN/ITBUFEN/ITERREN 預設是關的，所以
     * polling 路徑完全不受影響 —— 中斷只在 async 交易期間才會被打開。
     *
     * 優先權必須 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(=5)，因為
     * ISR 會透過 i2c1_xfer_signal() 呼叫 ...FromISR()。設 5：能呼叫 FromISR
     * 的最高一級，比 EXTI0 / USART1 / DMA 的 6 高一級。I2C 交易的每一步都要
     * ISR 推進，被 prio 6 的 ISR 擋住時 bus 就拉住 SCL 停著等；設 5 就能直接
     * 搶進去。kernel 的 critical section（basepri = 5）照樣擋得住它。
     *
     * 代價：它會巢狀打斷 prio 6 的 ISR，所以 ISR_PORT_ENTER/EXIT 的實作
     * （app_cpu_stats.c）不能再假設 ISR 之間不互搶，要自己遮中斷。 */
    NVIC_SetPriority(IRQ_I2C1_EV, 5);
    NVIC_SetPriority(IRQ_I2C1_ER, 5);
    NVIC_EnableIRQ(IRQ_I2C1_EV);
    NVIC_EnableIRQ(IRQ_I2C1_ER);
}


/* ========================================================================= */
/*                          Write register                                   */
/* ========================================================================= */

static i2c_status_t write_reg_once(uint8_t slave_addr, uint8_t reg_addr, uint8_t data)
{
    i2c_status_t st;

    /* 1. START（i2c_begin 會先等上一筆的 STOP 送完）*/
    i2c_begin();
    st = wait_flag(I2C_SR1_SB);
    if (st != I2C_OK) return st;

    /* 2. 送 slave + W（寫 DR 同時清 SB） */
    I2C1->DR = (slave_addr << 1) | 0;
    st = wait_addr();                       /* 同時檢查 NACK */
    if (st != I2C_OK) return st;

    /* 3. 清 ADDR（讀 SR1 + SR2） */
    (void)I2C1->SR1;
    (void)I2C1->SR2;

    /* 4. 送 reg_addr */
    st = wait_flag(I2C_SR1_TXE);
    if (st != I2C_OK) return st;
    I2C1->DR = reg_addr;

    /* 5. 送 data */
    st = wait_flag(I2C_SR1_TXE);
    if (st != I2C_OK) return st;
    I2C1->DR = data;

    /* 6. 等傳輸完成 */
    st = wait_flag(I2C_SR1_BTF);
    if (st != I2C_OK) return st;

    /* 7. STOP */
    I2C1->CR1 |= I2C_CR1_STOP;

    return I2C_OK;
}


static i2c_status_t write_reg16_once(uint8_t slave_addr, uint8_t reg_addr, uint16_t data)
{
    i2c_status_t st;

    /* 1. START（i2c_begin 會先等上一筆的 STOP 送完）*/
    i2c_begin();
    st = wait_flag(I2C_SR1_SB);
    if (st != I2C_OK) return st;

    /* 2. 送 slave + W */
    I2C1->DR = (slave_addr << 1) | 0;
    st = wait_addr();
    if (st != I2C_OK) return st;

    /* 3. 清 ADDR */
    (void)I2C1->SR1;
    (void)I2C1->SR2;

    /* 4. 送 reg_addr */
    st = wait_flag(I2C_SR1_TXE);
    if (st != I2C_OK) return st;
    I2C1->DR = reg_addr;

    /* 5. 送 data 高位元組 → 低位元組（I2C 慣例：MSB first）*/
    st = wait_flag(I2C_SR1_TXE);
    if (st != I2C_OK) return st;
    I2C1->DR = (uint8_t)(data >> 8);

    st = wait_flag(I2C_SR1_TXE);
    if (st != I2C_OK) return st;
    I2C1->DR = (uint8_t)(data & 0xFF);

    /* 6. 等傳輸完成 */
    st = wait_flag(I2C_SR1_BTF);
    if (st != I2C_OK) return st;

    /* 7. STOP */
    I2C1->CR1 |= I2C_CR1_STOP;

    return I2C_OK;
}


/* ========================================================================= */
/*                          Read registers                                   */
/* ========================================================================= */

static i2c_status_t read_regs_once(uint8_t slave, uint8_t reg, uint8_t *buf, uint8_t len)
{
    i2c_status_t st;

    if (buf == 0 || len == 0) {
        return I2C_ERR_PARAM;
    }

    /* ===== 前半段：寫 register address ===== */
    i2c_begin();
    st = wait_flag(I2C_SR1_SB);
    if (st != I2C_OK) return st;

    I2C1->DR = (slave << 1) | 0;            /* addr + W */
    st = wait_addr();
    if (st != I2C_OK) return st;
    (void)I2C1->SR1; (void)I2C1->SR2;       /* 清 ADDR */

    st = wait_flag(I2C_SR1_TXE);
    if (st != I2C_OK) return st;
    I2C1->DR = reg;

    st = wait_flag(I2C_SR1_BTF);            /* 等 reg 真的送出去 */
    if (st != I2C_OK) return st;

    /* ===== RESTART → 切讀 ===== */
    I2C1->CR1 |= I2C_CR1_START;
    st = wait_flag(I2C_SR1_SB);
    if (st != I2C_OK) return st;

    I2C1->DR = (slave << 1) | 1;            /* addr + R */

    /* ===== 依長度分三種 case ===== */
    if (len == 1) {
        /* ---- Case 1：讀單 byte ----
         * 清 ADDR 之前要先 ACK=0，這樣收完唯一一個 byte 後回 NACK
         */
        I2C1->CR1 &= ~I2C_CR1_ACK;

        st = wait_addr();
        if (st != I2C_OK) return st;
        (void)I2C1->SR1; (void)I2C1->SR2;

        I2C1->CR1 |= I2C_CR1_STOP;

        st = wait_flag(I2C_SR1_RXNE);
        if (st != I2C_OK) return st;
        buf[0] = (uint8_t)I2C1->DR;

    } else if (len == 2) {
        /* ---- Case 2：讀 2 byte（要設 POS）---- */
        I2C1->CR1 |= I2C_CR1_ACK;
        I2C1->CR1 |= I2C_CR1_POS;

        st = wait_addr();
        if (st != I2C_OK) return st;
        (void)I2C1->SR1; (void)I2C1->SR2;

        I2C1->CR1 &= ~I2C_CR1_ACK;          /* 給第 2 byte 用 */

        st = wait_flag(I2C_SR1_BTF);        /* 兩 byte 都進 shift+data reg */
        if (st != I2C_OK) return st;
        I2C1->CR1 |= I2C_CR1_STOP;

        buf[0] = (uint8_t)I2C1->DR;
        buf[1] = (uint8_t)I2C1->DR;

        /* POS 不在這裡清：STOP 剛設，不能寫 CR1。下一筆的 i2c_begin() 會清。 */

    } else {
        /* ---- Case 3：讀 N >= 3 byte ---- */
        I2C1->CR1 |= I2C_CR1_ACK;

        st = wait_addr();
        if (st != I2C_OK) return st;
        (void)I2C1->SR1; (void)I2C1->SR2;

        /* 讀前 N-3 byte，每次 ACK */
        for (int i = 0; i < len - 3; i++) {
            st = wait_flag(I2C_SR1_RXNE);
            if (st != I2C_OK) return st;
            buf[i] = (uint8_t)I2C1->DR;
        }

        /* 倒數第 3 byte：等 BTF，然後 ACK=0 */
        st = wait_flag(I2C_SR1_BTF);
        if (st != I2C_OK) return st;
        I2C1->CR1 &= ~I2C_CR1_ACK;

        buf[len - 3] = (uint8_t)I2C1->DR;   /* 讀倒數第 3 */

        st = wait_flag(I2C_SR1_BTF);
        if (st != I2C_OK) return st;
        I2C1->CR1 |= I2C_CR1_STOP;

        buf[len - 2] = (uint8_t)I2C1->DR;   /* 倒數第 2 */
        buf[len - 1] = (uint8_t)I2C1->DR;   /* 最後一 byte */
    }

    /* ACK 不在這裡設回 1：STOP 剛設，不能寫 CR1。下一筆的 i2c_begin() 會設。 */
    return I2C_OK;
}


/* ========================================================================= */
/*                  Interrupt-driven read (async)                            */
/* ========================================================================= */

/*
 * i2c1_read_regs_async() —— 與上面 i2c1_read_regs() 的匯流排時序完全相同，
 * 差別只在「等 flag」的方式：polling 版在 while 迴圈裡空轉，這裡把同樣的
 * 狀態轉移搬進 ISR，發起後 task 睡覺，整筆交易結束才被喚醒一次。
 *
 * 為什麼兩份都留：
 *   polling  給不在熱路徑、或不能依賴 RTOS 的呼叫端 —— i2c1_bus_scan
 *            （CLI 的 i2cscan）、i2c1_bus_recovery、寫暫存器，以及
 *            bare-metal 的 exp13。行為與時序一個字都沒改。
 *   async    給 Sensor task 的 100Hz 熱路徑（mpu6050 的 14-byte burst）。
 *
 * 狀態機（箭頭上是觸發的中斷事件）：
 *
 *   START ─SB─> addr+W ─ADDR─> 清ADDR+寫reg ─BTF─> RESTART
 *         ─SB─> addr+R ─ADDR─> 清ADDR ─RXNE/BTF─> 收 len byte ─> STOP
 *
 * 收尾依長度分三種，與 polling 版一致（RM0090 §27.3.3 Master receiver）：
 *   len == 1   清 ADDR 前先 ACK=0，清完立刻 STOP，等一次 RXNE
 *   len == 2   清 ADDR 前 POS=1/ACK=1，清完 ACK=0，等 BTF 一次讀兩 byte
 *   len >= 3   前面由 RXNE 驅動；剩 3 byte 時關掉 ITBUFEN 交棒給 BTF
 *              （BTF: ACK=0 → 讀一筆 → BTF: STOP → 讀兩筆）
 *
 * ── 兩個 ISR livelock 陷阱，設計上繞掉了 ──
 * 中斷旗標沒被清掉就離開 ISR，NVIC 會立刻再進來，變成空轉重入：
 *
 *   1. TXE：寫完 addr+W 後 DR 一空 TXE 就長期為真。所以這裡「不」用 TXE
 *      當狀態 —— 清完 ADDR 時 DR 本來就是空的，直接寫 reg，省掉一個狀態，
 *      也就不需要在寫入階段開 ITBUFEN。
 *   2. RXNE：len<=3 或剩 3 byte 時關掉 ITBUFEN，只讓 BTF 驅動尾巴，
 *      避免「RXNE 為真但這輪不該讀」的空轉。
 *
 * 唯一剩下的短暫重入是 AST_REG_BTF 送出 RESTART 後、硬體真的產生 START
 * 之前的那 ~2.5µs（BTF 由 START/STOP 硬體清除）。自限、且只有幾次。
 */

typedef enum {
    AST_IDLE = 0,
    AST_SB_W,       /* 等第一次 START 的 SB */
    AST_ADDR_W,     /* 等 addr+W 的 ADDR */
    AST_REG_BTF,    /* reg 已寫入 DR，等 BTF（真的送出去才能 RESTART）*/
    AST_SB_R,       /* 等 RESTART 的 SB */
    AST_ADDR_R,     /* 等 addr+R 的 ADDR */
    AST_RX,         /* 收資料中 */
} i2c_astate_t;

static struct {
    volatile i2c_astate_t state;
    volatile i2c_status_t status;
    volatile uint8_t      done;   /* 0 = 進行中；bare-metal 的 wait 盯這個 */
    volatile uint8_t      idx;
    uint8_t               slave;
    uint8_t               reg;
    uint8_t              *buf;
    uint8_t               len;
} s_a;

/* 非同步交易的失敗統計。三種失敗指向完全不同的方向，混在一起就沒辦法
 * 對症下藥：
 *   nack    slave 沒回應 —— 供電、接觸、位址
 *   bus     BERR/ARLO/OVR —— 電氣雜訊，或 ISR 被延遲太久（400kHz 下
 *           每 22.5µs 就來一個 byte，來不及服務就 overrun）
 *   timeout 狀態機根本沒被推動 —— 匯流排卡住
 * 只統計 async 路徑；polling 路徑的錯誤由各呼叫端自己處理。 */
static volatile uint32_t s_err_nack;
static volatile uint32_t s_err_bus;
static volatile uint32_t s_err_timeout;

void i2c1_async_err_counts(uint32_t *nack, uint32_t *bus, uint32_t *timeout)
{
    if (nack)    { *nack    = s_err_nack;    }
    if (bus)     { *bus     = s_err_bus;     }
    if (timeout) { *timeout = s_err_timeout; }
}

/* 收尾：關中斷、喚醒等待者。
 * 不在這裡把 ACK/POS 恢復成預設值：呼叫前多半剛設了 STOP，這時不能寫 CR1
 * （見 i2c_begin），交給下一筆交易開頭的 i2c_begin() 一次設好。 */
static void i2c_async_finish(i2c_status_t st)
{
    I2C1->CR2 &= ~(I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN);

    if (st == I2C_ERR_NACK) { s_err_nack++; }
    else if (st != I2C_OK)  { s_err_bus++;  }

    s_a.state  = AST_IDLE;
    s_a.status = st;
    s_a.done   = 1;
    i2c1_xfer_signal();
}

int i2c1_async_busy(void)
{
    return (s_a.done == 0);
}

void I2C1_EV_IRQHandler(void)
{
    ISR_PORT_ENTER();
    {
        uint32_t sr1 = I2C1->SR1;

        if (sr1 & I2C_SR1_SB) {
            /* SB 由「讀 SR1（上面已讀）+ 寫 DR」清除 */
            if (s_a.state == AST_SB_W) {
                I2C1->DR  = (uint8_t)((s_a.slave << 1) | 0U);
                s_a.state = AST_ADDR_W;
            } else {
                I2C1->DR = (uint8_t)((s_a.slave << 1) | 1U);
                /* ACK / POS 必須在清 ADDR 之前就位 */
                if (s_a.len == 1U) {
                    I2C1->CR1 &= ~I2C_CR1_ACK;
                } else if (s_a.len == 2U) {
                    I2C1->CR1 |= I2C_CR1_ACK;
                    I2C1->CR1 |= I2C_CR1_POS;
                } else {
                    I2C1->CR1 |= I2C_CR1_ACK;
                }
                s_a.state = AST_ADDR_R;
            }
        }
        else if (sr1 & I2C_SR1_ADDR) {
            if (s_a.state == AST_ADDR_W) {
                (void)I2C1->SR1; (void)I2C1->SR2;   /* 清 ADDR */
                /* 清完 ADDR 後 DR 是空的，直接寫 reg，不必等 TXE（見上方陷阱 1）*/
                I2C1->DR  = s_a.reg;
                s_a.state = AST_REG_BTF;
            } else {
                (void)I2C1->SR1; (void)I2C1->SR2;   /* 清 ADDR */

                if (s_a.len == 1U) {
                    I2C1->CR1 |= I2C_CR1_STOP;
                    I2C1->CR2 |= I2C_CR2_ITBUFEN;   /* 靠那唯一一次 RXNE */
                } else if (s_a.len == 2U) {
                    I2C1->CR1 &= ~I2C_CR1_ACK;      /* 給第 2 byte 用 */
                } else if (s_a.len > 3U) {
                    I2C1->CR2 |= I2C_CR2_ITBUFEN;   /* 前段由 RXNE 驅動 */
                }
                /* len == 3：ITBUFEN 保持關閉，三筆全由 BTF 驅動 */
                s_a.state = AST_RX;
            }
        }
        else if (sr1 & I2C_SR1_BTF) {
            if (s_a.state == AST_REG_BTF) {
                I2C1->CR1 |= I2C_CR1_START;         /* RESTART，切成讀 */
                s_a.state  = AST_SB_R;
            } else if (s_a.state == AST_RX) {
                uint8_t remain = (uint8_t)(s_a.len - s_a.idx);

                if (remain == 2U) {
                    /* len==2 的 POS 路徑與 len>=3 的尾巴在這裡會合 */
                    I2C1->CR1 |= I2C_CR1_STOP;
                    s_a.buf[s_a.idx++] = (uint8_t)I2C1->DR;
                    s_a.buf[s_a.idx++] = (uint8_t)I2C1->DR;
                    i2c_async_finish(I2C_OK);
                } else if (remain == 3U) {
                    I2C1->CR1 &= ~I2C_CR1_ACK;      /* 最後兩筆要 NACK */
                    s_a.buf[s_a.idx++] = (uint8_t)I2C1->DR;
                } else {
                    /* 不該發生；讀掉 DR 免得 BTF 一直為真卡住 ISR */
                    if (s_a.idx < s_a.len) {
                        s_a.buf[s_a.idx++] = (uint8_t)I2C1->DR;
                    } else {
                        (void)I2C1->DR;
                    }
                }
            }
        }
        else if ((sr1 & I2C_SR1_RXNE) && (s_a.state == AST_RX)) {
            if (s_a.len == 1U) {
                s_a.buf[0] = (uint8_t)I2C1->DR;
                s_a.idx    = 1U;
                i2c_async_finish(I2C_OK);
            } else if ((uint8_t)(s_a.len - s_a.idx) > 3U) {
                s_a.buf[s_a.idx++] = (uint8_t)I2C1->DR;
                if ((uint8_t)(s_a.len - s_a.idx) == 3U) {
                    I2C1->CR2 &= ~I2C_CR2_ITBUFEN;  /* 剩三筆，交棒給 BTF */
                }
            }
            /* 其餘情況不在這裡讀，交給 BTF 分支（見上方陷阱 2）*/
        }
    }
    ISR_PORT_EXIT();
}

void I2C1_ER_IRQHandler(void)
{
    ISR_PORT_ENTER();
    {
        uint32_t     sr1 = I2C1->SR1;
        i2c_status_t st  = I2C_ERR_BUS;

        if (sr1 & I2C_SR1_AF) {
            I2C1->SR1 &= ~I2C_SR1_AF;       /* slave 沒回應 */
            st = I2C_ERR_NACK;
        }
        if (sr1 & I2C_SR1_BERR) { I2C1->SR1 &= ~I2C_SR1_BERR; }
        if (sr1 & I2C_SR1_ARLO) { I2C1->SR1 &= ~I2C_SR1_ARLO; }
        /* OVR 也在 ITERREN 的致能範圍內，必須清掉 —— 留著的話旗標會
         * 髒在 SR1 裡帶進下一筆交易。400kHz 下每 22.5us 就來一個 byte，
         * ISR 被延遲就可能 overrun。 */
        if (sr1 & I2C_SR1_OVR)  { I2C1->SR1 &= ~I2C_SR1_OVR; }

        I2C1->CR1 |= I2C_CR1_STOP;          /* 收尾，釋放 bus */
        i2c_async_finish(st);
    }
    ISR_PORT_EXIT();
}

static i2c_status_t read_regs_async_once(uint8_t slave, uint8_t reg, uint8_t *buf, uint8_t len)
{
    if (buf == 0 || len == 0) {
        return I2C_ERR_PARAM;
    }

    /* 呼叫端必須已持有 i2c1_lock()，所以同一時間只會有一筆 async 交易，
     * s_a 這組狀態不需要額外保護。 */
    i2c1_xfer_reset();          /* 清掉上一筆逾時後才姍姍來遲的完成通知 */

    s_a.slave  = slave;
    s_a.reg    = reg;
    s_a.buf    = buf;
    s_a.len    = len;
    s_a.idx    = 0;
    s_a.status = I2C_ERR_TIMEOUT;
    s_a.done   = 0;
    s_a.state  = AST_SB_W;

    /* 清掉上一筆交易可能留下的錯誤旗標。
     *
     * SR1 的錯誤位元是準位觸發的：只要 AF/BERR/ARLO/OVR 還留著，下面那行
     * 一開 ITERREN，ER 中斷就會在 START 之前當場觸發 —— i2c_async_finish()
     * 會關掉中斷、give 號誌，於是這筆交易「還沒開始就結束了」，
     * i2c1_xfer_wait() 立刻返回並回報 NACK，而那個沒人收拾的 START 留在
     * 匯流排上，讓下一筆更容易產生 BERR。是會自我延續的失敗迴圈。
     *
     * 殘留從哪來：polling 路徑的 wait_flag()（等 SB/TXE/BTF/RXNE）不會清 AF，
     * 資料階段一旦 NACK 旗標就留著了。 */
    I2C1->SR1 &= ~(I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR);

    /* 先發 START，再開中斷。SB 同樣是準位觸發，所以就算 START 很快完成、
     * SB 在開中斷之前就置位，ITEVTEN 一開仍會立刻進 ISR，不會漏事件。
     * 反過來（先開中斷）就有上面說的空窗。
     * 寫入階段不開 ITBUFEN（見上方陷阱 1），讀取階段才依長度打開。
     *
     * i2c_begin() 先等上一筆的 STOP 送完、bus 空了才碰 CR1。ina219_init()
     * 是 polling 寫完馬上 async 讀，ina219_read() 是兩筆 async 背靠背，
     * 上一筆的 STOP 這時多半還在線上。 */
    i2c_begin();
    I2C1->CR2 |= (I2C_CR2_ITEVTEN | I2C_CR2_ITERREN);

    if (i2c1_xfer_wait() != 0) {
        /* 狀態機沒把交易推完（bus stuck、中斷沒來）。把周邊收乾淨再回報，
         * 否則下一筆交易會踩在半途的狀態上。ACK/POS 交給下一筆的
         * i2c_begin()：STOP 剛設，不能再寫 CR1。 */
        I2C1->CR2 &= ~(I2C_CR2_ITEVTEN | I2C_CR2_ITBUFEN | I2C_CR2_ITERREN);
        I2C1->CR1 |=  I2C_CR1_STOP;
        s_a.state  = AST_IDLE;
        s_a.done   = 1;
        s_err_timeout++;
        return I2C_ERR_TIMEOUT;
    }

    return s_a.status;
}


/* ========================================================================= */
/*                          Bus recovery                                     */
/* ========================================================================= */

/*
 * 簡單的 µs 級延遲（bus recovery 的 clock pulse 用）
 * 100kHz I2C → 半週期 5µs，這裡用粗略 busy loop 即可。
 * 迴圈次數隨 HCLK 縮放：16MHz 時 80 次 ≈ 5µs，168MHz（×10.5）→ 約 840 次。
 */
static void short_delay(void)
{
    for (volatile int i = 0; i < 840; i++) { __asm volatile("nop"); }
}

i2c_status_t i2c1_bus_recovery(void)
{
    /* 1. disable I2C peripheral，準備手動操作腳位 */
    I2C1->CR1 &= ~I2C_CR1_PE;

    /* 2. PB8(SCL)、PB9(SDA) 切成 GPIO output（open-drain 保留）*/
    GPIOB->MODER &= ~(0x3U << (8 * 2));
    GPIOB->MODER |=  (GPIO_MODER_OUTPUT << (8 * 2));
    GPIOB->MODER &= ~(0x3U << (9 * 2));
    GPIOB->MODER |=  (GPIO_MODER_OUTPUT << (9 * 2));
    /* OTYPER 在 gpio_init 已設 open-drain，SDA 拉高靠 pull-up。
     *
     * 腳位一律用 BSRR，不用 `ODR |=` / `ODR &=`：GPIOB 上還有 SD 的 CS（PB10）、
     * OLED 的 DC / RES（PB0、PB1），由 spi1_lock 保護，跟這裡的 i2c1_lock 是
     * 不同支鎖。ODR 的讀-改-寫如果被 SPI 那邊的 task 插在中間，寫回去的就是
     * 舊的 CS 值 —— SD 交易做到一半 CS 被拉高。BSRR 只動指定的 bit，一次寫入
     * 就完成，不會碰到別人的腳。recovery 現在會在 Display / Sensor 裡自動發生，
     * 更不能留這個洞。
     *
     * MODER 仍然是讀-改-寫，但執行期間只有這裡會改 GPIOB 的 MODER（SD / OLED /
     * USART 的腳位只在開機時設定），所以沒有人跟它搶。 */
    GPIOB->BSRR = (1U << 9);             /* SDA 放開（high）*/
    GPIOB->BSRR = (1U << 8);             /* SCL 放開（high）*/
    short_delay();

    /* 3. SCL 必須真的回到 high 才有得搖。slave 把 SCL 拉住不放（clock
     *    stretch 卡死）的話，下面的「脈衝」根本產生不了任何邊緣 —— 我們寫
     *    ODR high，線卻仍是 low，slave 收不到 clock 就永遠不會釋放 SDA。
     *    先擋掉還有一個理由：這種狀態下 SDA 很可能是 high（slave 根本沒在
     *    送資料），舊版會直接回 I2C_OK —— 匯流排明明是死的卻回報成功。
     *
     *    正常運作中的短暫 clock stretching 不會誤判：自動 recovery 只在交易
     *    逾時、而且等了幾百µs 匯流排還沒放開時才跑（見 i2c_bus_stuck），
     *    這時還撐著超過一個 short_delay() 就是真的卡死。 */
    if (!(GPIOB->IDR & (1U << 8))) {
        i2c1_init();                /* 腳位切回 AF，把周邊交還給硬體 */
        return I2C_ERR_SCL_STUCK;
    }

    /* 4. 送最多 9 個 clock pulse，每個 pulse 之後檢查 SDA 有沒有被釋放。
     *
     *    檢查必須在 pulse「之後」：slave 是在 SCL 下降沿才更新／釋放 SDA，
     *    所以最後一個 pulse 的效果要再看一眼才知道。舊版把檢查放在 pulse
     *    前面，9 次檢查全部發生在 9 個 pulse 之前，於是第 9 個 pulse 讓
     *    slave 放手的情況永遠看不到 —— 回報 I2C_ERR_BUS，但匯流排其實已經
     *    好了。i2cstuck 注入測試就是踩到這個：recovery 印 "SDA still low"，
     *    緊接著的 who_am_i 卻讀回 0x68。 */
    i2c_status_t result = (GPIOB->IDR & (1U << 9)) ? I2C_OK : I2C_ERR_BUS;
    for (int i = 0; (i < 9) && (result != I2C_OK); i++) {
        GPIOB->BSRR = (1U << (8 + 16));     /* SCL low：slave 在這個邊緣更新 SDA */
        short_delay();
        GPIOB->BSRR = (1U << 8);            /* SCL high */
        short_delay();

        if (!(GPIOB->IDR & (1U << 8))) {
            i2c1_init();            /* 搖到一半被 stretch 住，同樣沒救 */
            return I2C_ERR_SCL_STUCK;
        }
        if (GPIOB->IDR & (1U << 9)) {
            result = I2C_OK;
        }
    }

    /* 5. 產生一次 STOP condition（SDA 由 low → high 當 SCL high）*/
    GPIOB->BSRR = (1U << (8 + 16));     /* SCL low */
    short_delay();
    GPIOB->BSRR = (1U << (9 + 16));     /* SDA low */
    short_delay();
    GPIOB->BSRR = (1U << 8);            /* SCL high */
    short_delay();
    GPIOB->BSRR = (1U << 9);            /* SDA high → STOP */
    short_delay();

    /* 6. 重新 init I2C（gpio_init 會把腳位切回 AF mode）*/
    i2c1_init();

    return result;
}


/* ========================================================================= */
/*                  Bus 層級的錯誤處理（retry / 自動 recovery）              */
/* ========================================================================= */

/*
 * 匯流排卡住是匯流排的狀態，跟哪顆裝置無關，而且判斷要看的東西（BUSY、
 * SDA/SCL 腳位、周邊有沒有被關掉）只有 driver 看得到。所以 recovery 由這裡
 * 自動做，使用者（device driver / task）不呼叫它，只處理「裝置不見了 →
 * 重新 init、標成離線」。
 *
 * 依錯誤種類處理：
 *   NACK     裝置不在 / 沒上電，重送也一樣 → 不 retry，直接回報
 *   BUS      BERR/ARLO/OVR，一次性干擾 → 最多再試 I2C_BUS_RETRIES 次
 *   TIMEOUT  卡住的話先 recovery，再試一次；沒卡住也再試一次
 * 處理完還是失敗就往上丟。
 *
 * 只重送「整筆交易」，而且次數很少：timeout 一次就是 50～100ms，一直持有
 * i2c1_lock。要不要重讀資料（有些暫存器讀了就清）是使用者的事，不在這裡做。
 * 全部跑在 task 脈絡（呼叫端持有 i2c1_lock），不會在 ISR 裡做 recovery。
 */
#define I2C_BUS_RETRIES      2U      /* BUS 錯誤再試幾次 */
#define I2C_TIMEOUT_RETRIES  1U      /* TIMEOUT 再試幾次（含 recovery 之後那次）*/

static volatile uint32_t     s_rec_count;              /* 自動 recovery 次數 */
static volatile i2c_status_t s_rec_last = I2C_OK;      /* 最後一次的結果 */

/* 失敗後把周邊收乾淨，回傳匯流排是不是卡住了（1 = 需要 recovery）。
 *
 * polling 版逾時會直接 return，周邊可能還停在半途、佔著匯流排（MSL=1），
 * 那是我們自己抓著，送 STOP 放掉就好，不算卡住。async 版逾時、ER 中斷都已經
 * 送過 STOP，要先等它送完才能碰 CR1（見 i2c_begin）。 */
static int i2c_bus_stuck(void)
{
    if (!(I2C1->CR1 & I2C_CR1_PE)) {
        return 1;                   /* 周邊被關掉了（例如 i2cstuck 注入後）*/
    }

    uint32_t spin = 20000U;
    while ((I2C1->CR1 & I2C_CR1_STOP) && spin) {
        spin--;
    }
    if (I2C1->SR2 & I2C_SR2_MSL) {
        I2C1->CR1 |= I2C_CR1_STOP;  /* 還是 master：自己放掉 */
        spin = 20000U;
        while ((I2C1->CR1 & I2C_CR1_STOP) && spin) {
            spin--;
        }
    }
    spin = 20000U;
    while ((I2C1->SR2 & I2C_SR2_BUSY) && spin) {
        spin--;
    }

    return (I2C1->SR2 & I2C_SR2_BUSY)
        || !(GPIOB->IDR & (1U << 8))      /* SCL low */
        || !(GPIOB->IDR & (1U << 9));     /* SDA low */
}

/* 這次失敗要不要再試。attempt = 已經試過幾次（第一次失敗時是 0）。 */
static int i2c_retry(i2c_status_t st, uint32_t attempt)
{
    uint32_t limit;

    if (st == I2C_ERR_BUS) {
        limit = I2C_BUS_RETRIES;
    } else if (st == I2C_ERR_TIMEOUT) {
        limit = I2C_TIMEOUT_RETRIES;
    } else {
        return 0;                   /* OK / NACK / PARAM */
    }
    if (attempt >= limit) {
        return 0;
    }

    if (i2c_bus_stuck()) {
        i2c_status_t rc = i2c1_bus_recovery();
        s_rec_count++;
        s_rec_last = rc;
        if (rc != I2C_OK) {
            return 0;               /* 救不回來（SCL 卡死 / SDA 放不掉），往上丟 */
        }
    }
    return 1;
}

void i2c1_recovery_stats(uint32_t *count, i2c_status_t *last)
{
    if (count) { *count = s_rec_count; }
    if (last)  { *last  = s_rec_last;  }
}

/* ---- 公開的交易 API：單次交易 + 上面的錯誤處理 ---- */

i2c_status_t i2c1_write_reg(uint8_t slave_addr, uint8_t reg_addr, uint8_t data)
{
    i2c_status_t st;
    uint32_t     n = 0;
    do {
        st = write_reg_once(slave_addr, reg_addr, data);
    } while (i2c_retry(st, n++));
    return st;
}

i2c_status_t i2c1_write_reg16(uint8_t slave_addr, uint8_t reg_addr, uint16_t data)
{
    i2c_status_t st;
    uint32_t     n = 0;
    do {
        st = write_reg16_once(slave_addr, reg_addr, data);
    } while (i2c_retry(st, n++));
    return st;
}

i2c_status_t i2c1_read_regs(uint8_t slave, uint8_t reg, uint8_t *buf, uint8_t len)
{
    i2c_status_t st;
    uint32_t     n = 0;
    do {
        st = read_regs_once(slave, reg, buf, len);
    } while (i2c_retry(st, n++));
    return st;
}

i2c_status_t i2c1_read_regs_async(uint8_t slave, uint8_t reg, uint8_t *buf, uint8_t len)
{
    i2c_status_t st;
    uint32_t     n = 0;
    do {
        st = read_regs_async_once(slave, reg, buf, len);
    } while (i2c_retry(st, n++));
    return st;
}


/* ========================================================================= */
/*                          Fault injection (test only)                      */
/* ========================================================================= */

#if I2C1_FAULT_INJECT
/* 契約與原理見 driver_i2c1.h 的宣告。 */
int i2c1_inject_sda_stuck(uint8_t slave)
{
    /* 1. 關掉周邊，接管腳位（跟 bus_recovery 的前置一樣）*/
    I2C1->CR1 &= ~I2C_CR1_PE;

    GPIOB->MODER &= ~(0x3U << (8 * 2));
    GPIOB->MODER |=  (GPIO_MODER_OUTPUT << (8 * 2));
    GPIOB->MODER &= ~(0x3U << (9 * 2));
    GPIOB->MODER |=  (GPIO_MODER_OUTPUT << (9 * 2));

    GPIOB->BSRR = (1U << 9) | (1U << 8);     /* idle：兩條都放開（open-drain）*/
    short_delay();

    /* 2. START：SCL 保持 high 時 SDA high→low */
    GPIOB->BSRR = (1U << (9 + 16));
    short_delay();
    GPIOB->BSRR = (1U << (8 + 16));
    short_delay();

    /* 3. 送 addr + R 的 8 個 bit，MSB first。
     *    SCL low 時擺好 SDA，拉 high 讓 slave 取樣，再拉 low。 */
    uint8_t byte = (uint8_t)((slave << 1) | 1U);
    for (int i = 7; i >= 0; i--) {
        if (byte & (1U << i)) {
            GPIOB->BSRR = (1U << 9);
        } else {
            GPIOB->BSRR = (1U << (9 + 16));
        }
        short_delay();
        GPIOB->BSRR = (1U << 8);
        short_delay();
        GPIOB->BSRR = (1U << (8 + 16));
        short_delay();
    }

    /* 4. 第 9 個 clock = ACK。master 放開 SDA 交給 slave，拉 high SCL
     *    取樣後就「停手」—— 不給下降沿，slave 只能一直拉著 SDA。 */
    GPIOB->BSRR = (1U << 9);
    short_delay();
    GPIOB->BSRR = (1U << 8);
    short_delay();

    /* 5. 讀回線上的真實狀態。open-drain 寫 1 之後 IDR 才有意義：
     *    仍是 low 就代表被 slave 拉著 = 注入成功。 */
    return (GPIOB->IDR & (1U << 9)) ? 0 : 1;
}
#endif  /* I2C1_FAULT_INJECT */

/* ========================================================================= */
/*                          Bus scanner                                      */
/* ========================================================================= */

/*
 * 探測單一位址：送 START + addr+W，看回 ACK 還是 NACK。
 * 回傳 1 = 有裝置（ACK），0 = 沒有（NACK 或 timeout）。
 *
 * 注意：這裡不能直接用 wait_addr()，因為 wait_addr 在 NACK 時
 *       會自動送 STOP。掃描時我們也要送 STOP，邏輯剛好可重用，
 *       但 ACK 的情況要自己補 STOP。
 */
static int i2c1_bus_probe(uint8_t addr)
{
    /* START。掃描是 112 筆背靠背，上一筆的 STOP 多半還在送 */
    i2c_begin();
    if (wait_flag(I2C_SR1_SB) != I2C_OK) {
        return 0;
    }

    /* 送 addr + W */
    I2C1->DR = (addr << 1) | 0;

    /* 等 ADDR 或 AF */
    uint32_t start = systick_get_ms();
    int found = 0;
    while (1) {
        if (I2C1->SR1 & I2C_SR1_ADDR) {
            /* 有裝置：清 ADDR，送 STOP */
            (void)I2C1->SR1; (void)I2C1->SR2;
            I2C1->CR1 |= I2C_CR1_STOP;
            found = 1;
            break;
        }
        if (I2C1->SR1 & I2C_SR1_AF) {
            /* 沒裝置：清 AF，送 STOP */
            I2C1->SR1 &= ~I2C_SR1_AF;
            I2C1->CR1 |= I2C_CR1_STOP;
            found = 0;
            break;
        }
        if ((systick_get_ms() - start) >= I2C_TIMEOUT_MS) {
            I2C1->CR1 |= I2C_CR1_STOP;
            found = 0;
            break;
        }
    }
    return found;
}

int i2c1_bus_scan(uint8_t *found, int max)
{
    int count = 0;

    /* 0x00~0x07 和 0x78~0x7F 是 I2C 保留位址，不掃 */
    for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
        if (count >= max) {
            break;
        }
        if (i2c1_bus_probe(addr)) {
            found[count++] = addr;
        }
    }

    return count;
}