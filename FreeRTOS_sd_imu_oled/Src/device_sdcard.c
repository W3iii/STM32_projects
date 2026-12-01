/*
 * device_sdcard.c
 *
 *  SD 卡 (SPI 模式) driver — exp13
 *  ─────────────────────────────────────────────
 *  完整初始化流程：
 *    1. SPI 鮑率降到 ≤ 400kHz（規格要求，這裡用 250kHz），整段 init 都維持
 *    2. CS 拉高，送 ≥74 個 clock（10 個 0xFF）喚醒卡
 *    3. CMD0   (GO_IDLE_STATE)  → R1 = 0x01（進 idle state）
 *    4. CMD8   (SEND_IF_COND)   → 判斷 v1.x / v2.0+，並確認電壓範圍
 *    5. ACMD41 (SD_SEND_OP_COND)→ 反覆送直到 R1 = 0x00（卡離開 idle）
 *    6. CMD58  (READ_OCR)       → 讀 OCR，CCS bit 判斷 SDHC / SDSC
 *    7. 鮑率加速到 4MHz
 *  讀寫：
 *    sd_read_block  (CMD17) / sd_write_block (CMD24)，單一 512B block。
 *    SDHC 用 block 號定址、SDSC 用 byte 位址，由 sd_block_to_addr() 處理。
 *  ─────────────────────────────────────────────
 *
 *  Created on: Jun 16, 2026
 *      Author: xushu
 */

#include "device_sdcard.h"
#include "driver_spi1.h"
#include "bus_port.h"    /* spi1_poll_yield()：等卡 busy 時讓出 CPU（RTOS 中立） */
#include "dma_mem.h"     /* dma_mem_ok()：分類 spi1_send_buffer 的兩種失敗 */
#include "systick.h"
#include "stm32f407xx.h"

/* CS = PB10，軟體控制。BSRR 高 16 bit reset、低 16 bit set。 */
#define SD_CS_HIGH()   (GPIOB->BSRR = (1U << 10))        // set   PB10 = 1
#define SD_CS_LOW()    (GPIOB->BSRR = (1U << (10 + 16))) // reset PB10 = 0

/* SPI 鮑率（PCLK2 = 84MHz，BR = CR1[5:3]）
 * 升頻後分頻器要重算，否則 init 速率會超過 SD 規格的 ≤400kHz。 */
#define SD_BAUD_INIT   7   /* /256 = 328kHz，仍符合 init ≤ 400kHz 規定 */
#define SD_BAUD_FAST   4   /* /32  = 2.6MHz，init 完成後加速（麵包板保守值；
                            *        線路乾淨可改 3 → /16 = 5.25MHz）       */

/* ACMD41 等卡完成 init 的逾時（ms）。規格上限約 1 秒，留點餘裕。 */
#define SD_ACMD41_TIMEOUT_MS  1500

/* 讀：等 data token 的逾時；寫：等卡 busy 結束的逾時（ms）
 *
 * 寫入逾時從 500ms 提高到 1000ms：實測遇過一次寫入失敗，logger 的
 * Peak% 從 2.5% 跳到 90.8%（就是這個忙等把 CPU 燒滿），逾時後回
 * SD_ERR_WRITE → FatFs ABORT 把錯誤鎖進 fp->err → 之後每筆樣本都在
 * f_write 開頭被打回票。當次的根因是供電不穩，但 500ms 本來就偏緊：
 * SD 卡內部的 wear-leveling / block erase 停上幾百毫秒是正常行為，
 * 而逾時的代價是「整個 session 從此寫不進去」，寧可等久一點。 */
#define SD_READ_TIMEOUT_MS    200
#define SD_WRITE_TIMEOUT_MS   1000

/* 送讀寫命令前等卡 ready 的逾時。等的是「上一筆寫入還沒 program 完」，
 * 所以跟寫入 busy 用同一個上限。 */
#define SD_READY_TIMEOUT_MS   SD_WRITE_TIMEOUT_MS

/* sd_check_alive 送 CMD13 前等 ready 的逾時。只在 IDLE 呼叫，沒有上一筆
 * 寫入在 program，在線的卡第一個 byte 就是 0xFF；等不到就是卡不在。 */
#define SD_ALIVE_READY_MS     10

/* 「等卡」的迴圈先忙等幾次，之後才改成 spi1_poll_yield()。
 *
 * 64 次 × 3.1µs @2.6MHz ≈ 200µs。卡在正常狀況下就在這個範圍內回應
 * （讀的 NAC 典型 100µs、寫完一個 block 的 program time 通常 1~3ms），
 * 所以常見路徑一次 yield 都不會走到，不多付任何延遲；只有真的撞上
 * wear-leveling / block erase 那種停幾百毫秒的情況才切到 1ms 粒度輪詢。
 *
 * 反過來說，一開頭就直接睡會讓每次讀寫都無條件多付一個 tick，
 * mount 階段幾十次 sector 讀取加起來很有感。 */
#define SD_SPIN_BEFORE_YIELD  64U

/* 資料 token */
#define SD_TOKEN_START        0xFE   /* 單 block 讀/寫的起始 token */

/* 最後一次命令收到的原始 R1，給 main 印出來 debug 用：
 *   0xFF = 完全沒回應（卡沒電 / MISO 沒通 / CS 沒拉低）
 *   0x01 = 正常 idle
 *   其他 = R1 error bit（例如 0x05 = illegal command） */
volatile uint8_t sd_last_r1 = 0xFF;

/* 診斷：最後一次 sd_init() 的回傳碼（由 diskio 的 disk_initialize 設）。
 *   SD_ERR_CMD0(1)=卡完全沒回應(接線/MISO/電源)、ACMD41(3)=卡沒離開 idle(電源/挑卡)。 */
volatile uint8_t sd_last_init_rc = 0xFF;

/* 卡片類型（CMD8 判定結果），見 .h 的 SD_TYPE_* */
volatile uint8_t sd_card_type = SD_TYPE_UNKNOWN;

/* 最後一次 CMD55 (APP_CMD) 的 R1，debug 用：
 *   正常應該 = 0x01（idle）。若 = 0x05（illegal cmd）代表 CMD55 沒被認得，
 *   那 ACMD41 其實是被當成普通命令，永遠不會完成 init。 */
volatile uint8_t sd_last_cmd55_r1 = 0xFF;

/* CMD8 的 4-byte trailing（R7 後段），debug 用：
 *   r7[2] = 電壓範圍（0x01 = 2.7~3.6V）
 *   r7[3] = check pattern echo（應該 = 0xAA） */
volatile uint8_t sd_r7[4] = { 0 };

/* CMD58 讀回的 OCR（R3 後段，32-bit、MSB first），debug 用：
 *   ocr[0] bit7 = 卡 power-up 完成；ocr[0] bit6 = CCS（1 = SDHC/SDXC） */
volatile uint8_t sd_ocr[4] = { 0 };

/* 讀寫路徑最後一次失敗的現場，見 .h 的 SD_IO_*。不在成功時清掉。 */
volatile uint8_t  sd_last_io_err  = SD_IO_OK;
volatile uint8_t  sd_last_io_byte = 0;
volatile uint32_t sd_last_io_blk  = 0;
volatile uint32_t sd_write_retries = 0;
volatile uint32_t sd_read_retries  = 0;

/* 記一次 I/O 失敗。寫入順序刻意把 err 放最後：先備好 byte/blk，最後才讓
 * err 變成非 0，這樣 CLI 看到 err != 0 時另外兩個欄位一定已經是對的。 */
static void sd_io_fail(uint8_t code, uint8_t byte, uint32_t block)
{
    sd_last_io_byte = byte;
    sd_last_io_blk  = block;
    sd_last_io_err  = code;
}

const char *sd_io_err_str(uint8_t code)
{
    switch (code) {
        case SD_IO_OK:           return "ok";
        case SD_IO_RD_CMD_R1:    return "rd CMD17 R1";
        case SD_IO_RD_TOKEN_TMO: return "rd token timeout";
        case SD_IO_RD_ERR_TOKEN: return "rd error token";
        case SD_IO_WR_CMD_R1:    return "wr CMD24 R1";
        case SD_IO_WR_DMA_MEM:   return "wr buf not DMA-able";
        case SD_IO_WR_DMA_TMO:   return "wr DMA timeout";
        case SD_IO_WR_RESP:      return "wr resp rejected";
        case SD_IO_WR_BUSY_TMO:  return "wr busy timeout";
        case SD_IO_NOT_READY:    return "not ready before cmd";
        default:                 return "?";
    }
}

/* ============================================================================
 *                              CS GPIO
 * ============================================================================ */

void sd_cs_init(void)
{
    RCC->AHB1ENR |= (1 << 1);                  // GPIOB clock

    GPIOB->MODER  &= ~(0x3 << (10 * 2));
    GPIOB->MODER  |=  (0x1 << (10 * 2));        // PB10 = output
    GPIOB->OTYPER &= ~(1 << 10);               // 推挽
    GPIOB->OSPEEDR |= (0x3 << (10 * 2));        // high speed
    GPIOB->PUPDR  &= ~(0x3 << (10 * 2));        // 無上下拉

    SD_CS_HIGH();                              // 預設不選中
}

/* ============================================================================
 *                              Private helpers
 * ============================================================================ */

/* 拉高 CS 並補一個 dummy byte，讓卡釋放 DO（每次交易收尾用）。 */
static void sd_deselect(void)
{
    SD_CS_HIGH();
    spi1_transfer_byte(0xFF);
}

/* 等卡放開 DO（讀到 0xFF）。CS 要已經拉低。回傳最後讀到的 byte：0xFF = ready。
 *
 * 為什麼每筆讀寫前都要等：上一筆寫入如果在 busy 階段逾時放棄，卡其實還在
 * 寫 flash，MISO 被拉低回 0x00。這時直接送命令，sd_cmd_frame 會把那個 0x00
 * 當成 R1 = 0（「命令接受」），接著送出去的資料卡根本沒在聽 —— disk_write
 * 的重試會一路撞牆。先等卡閒下來，重試才有意義。ChaN 的範例 driver 也是在
 * 每個命令前 wait_ready。
 *
 * init 的命令（sd_send_cmd）不走這裡：CMD0 之前卡的狀態未知，那段有自己的
 * 重試。正常情況下卡早就 ready，第一個 byte 就是 0xFF，只多付約 3µs。 */
static uint8_t sd_wait_ready(uint32_t timeout_ms)
{
    uint32_t start = systick_get_ms();
    uint32_t spins = 0;
    uint8_t  b;
    while ((b = spi1_transfer_byte(0xFF)) != 0xFF) {
        if (systick_get_ms() - start > timeout_ms) {
            break;
        }
        if (++spins > SD_SPIN_BEFORE_YIELD) {
            spi1_poll_yield();
        }
    }
    return b;
}

/* 送一個命令 frame（6 byte）+ 讀 R1。不碰 CS —— 由呼叫者自己管。
 *   格式：6 bytes = [0x40|cmd][arg31..24][arg23..16][arg15..8][arg7..0][CRC]
 *   R1 的特徵：MSB = 0，所以連讀最多 8 次直到收到 MSB=0 的 byte。
 *
 *   讀寫 block 要在資料階段維持 CS 拉低，所以才把這段抽出來共用。 */
static uint8_t sd_cmd_frame(uint8_t cmd, uint32_t arg, uint8_t crc)
{
    spi1_transfer_byte(0xFF);                  // 同步用 dummy（讓卡準備好）

    spi1_transfer_byte(0x40 | cmd);
    spi1_transfer_byte((uint8_t)(arg >> 24));
    spi1_transfer_byte((uint8_t)(arg >> 16));
    spi1_transfer_byte((uint8_t)(arg >> 8));
    spi1_transfer_byte((uint8_t)(arg));
    spi1_transfer_byte(crc);

    /* 等 R1：MSB=0 才是有效回應，最多試 8 次 */
    uint8_t r1 = 0xFF;
    for (int i = 0; i < 8; i++) {
        r1 = spi1_transfer_byte(0xFF);
        if ((r1 & 0x80) == 0) {
            break;
        }
    }
    return r1;
}

/* 送一個短命令並回傳 R1，CS 自己拉低 / 拉高（init 階段那些命令用）。
 *   resp4 != NULL 時，在 R1 之後再讀 4 個 byte（給 R3/R7 用，例如 CMD8、CMD58）。 */
static uint8_t sd_send_cmd(uint8_t cmd, uint32_t arg, uint8_t crc, uint8_t *resp4)
{
    SD_CS_LOW();
    uint8_t r1 = sd_cmd_frame(cmd, arg, crc);

    /* R3 / R7：R1 之後固定再跟 4 個 byte */
    if (resp4) {
        for (int i = 0; i < 4; i++) {
            resp4[i] = spi1_transfer_byte(0xFF);
        }
    }

    sd_deselect();
    return r1;
}

/* 送一個 ACMD：規定先送 CMD55 (APP_CMD) 告訴卡「下一個是 app command」，
 * 再送真正的 ACMDxx。回傳 ACMD 的 R1。CRC 在這些命令是被忽略的，送 0x01 即可。 */
static uint8_t sd_send_acmd(uint8_t acmd, uint32_t arg)
{
    sd_last_cmd55_r1 = sd_send_cmd(55, 0x00000000, 0x01, 0);  // CMD55；idle 時 = 0x01
    return sd_send_cmd(acmd, arg, 0x01, 0);
}

/* ============================================================================
 *                              Public API
 * ============================================================================ */

uint8_t sd_init(void)
{
    sd_card_type = SD_TYPE_UNKNOWN;

    /* 1. 降速到 250kHz（init 規格 ≤ 400kHz），整段 init 都維持 */
    spi1_set_baud(SD_BAUD_INIT);

    /* 2. CS 拉高，送 ≥74 clock 喚醒卡（10 byte × 8 = 80 clock） */
    SD_CS_HIGH();
    for (int i = 0; i < 10; i++) {
        spi1_transfer_byte(0xFF);
    }

    /* 3. CMD0 (GO_IDLE_STATE)，重試幾次
     *    arg = 0，CRC = 0x95（CMD0 在 SPI 模式下 CRC 是固定值）
     *    線路有雜訊時第一發常常讀到 garbage（例如 0x7E），多送幾次同步上即可。 */
    uint8_t r1 = 0xFF;
    for (int i = 0; i < 10; i++) {
        r1 = sd_send_cmd(0, 0x00000000, 0x95, 0);
        if (r1 == 0x01) {
            break;
        }
        delay_ms(1);
    }
    sd_last_r1 = r1;
    if (r1 != 0x01) {                          // 期望 0x01 = in idle state
        return SD_ERR_CMD0;
    }

    /* 4. CMD8 (SEND_IF_COND)
     *    arg = 0x000001AA：VHS=1（2.7~3.6V）+ check pattern 0xAA
     *    CRC = 0x87（CMD8 在 SPI 模式下也是固定 CRC）
     *    這是 R7 回應：R1 + 4 byte。 */
    /* CMD8 比照 CMD0 加重試：R7 要讀 5 byte，麵包板雜訊常吃掉 trailing bytes，
     * 單發容易失敗。重試到讀出乾淨的合法回應為止。 */
    uint8_t r7[4];
    sd_card_type = SD_TYPE_UNKNOWN;
    for (int i = 0; i < 10; i++) {
        r1 = sd_send_cmd(8, 0x000001AA, 0x87, r7);
        sd_last_r1 = r1;
        sd_r7[0] = r7[0];
        sd_r7[1] = r7[1];
        sd_r7[2] = r7[2];
        sd_r7[3] = r7[3];

        if (r1 == 0x01 && r7[2] == 0x01 && r7[3] == 0xAA) {
            sd_card_type = SD_TYPE_V2;          // v2.0+：電壓 + pattern 都回對
            break;
        }
        if (r1 == 0x05) {
            /* idle(0x01)+illegal cmd(0x04) → 不認得 CMD8 → v1.x SD/MMC。
             * 用精確值 0x05 判，避免雜訊 0xFF（& 0x04 也成立）誤判成 v1。 */
            sd_card_type = SD_TYPE_V1;
            break;
        }
        delay_ms(1);                            // r1 idle 但 echo 不對 → 雜訊，重試
    }
    if (sd_card_type == SD_TYPE_UNKNOWN) {
        return SD_ERR_CMD8;                     // 重試完還是讀不到合法回應
    }

    /* 5. ACMD41 (SD_SEND_OP_COND)：反覆送，直到卡完成內部 init（R1 = 0x00）。
     *    bit30 HCS = 1 告訴卡「主機支援高容量(SDHC)」，只有 v2 卡要設；
     *    bit20 (0x00300000) = 3.2~3.4V 電壓視窗，有些挑的卡光 HCS 不夠，要連這個一起給。 */
    uint32_t acmd41_arg = (sd_card_type == SD_TYPE_V2) ? 0x40300000 : 0x00300000;
    uint32_t start = systick_get_ms();
    do {
        r1 = sd_send_acmd(41, acmd41_arg);
        if (r1 == 0x00) {
            break;                             // 0 = 離開 idle，init 完成
        }
        if (systick_get_ms() - start > SD_ACMD41_TIMEOUT_MS) {
            sd_last_r1 = r1;
            return SD_ERR_ACMD41;              // 逾時還沒好
        }
        delay_ms(1);                           // 別把匯流排塞滿，給卡喘息
    } while (1);
    sd_last_r1 = r1;

    /* 6. CMD58 (READ_OCR)：讀 OCR，看 CCS bit(30) 判斷定址方式。
     *    這是 R3 回應：R1 + 4 byte OCR（MSB first）。 */
    /* CMD58 也讀 5 byte（R1+4 OCR），同樣加重試抗雜訊 */
    uint8_t ocr[4] = { 0 };
    r1 = 0xFF;
    for (int i = 0; i < 10; i++) {
        r1 = sd_send_cmd(58, 0x00000000, 0x01, ocr);
        if (r1 == 0x00) {
            break;
        }
        delay_ms(1);
    }
    sd_last_r1 = r1;
    if (r1 != 0x00) {
        return SD_ERR_CMD58;
    }
    sd_ocr[0] = ocr[0];
    sd_ocr[1] = ocr[1];
    sd_ocr[2] = ocr[2];
    sd_ocr[3] = ocr[3];

    /* CCS = OCR bit30 = ocr[0] 的 bit6：
     *   1 → SDHC/SDXC：用 block(512B) 當位址單位
     *   0 → SDSC：用 byte 當位址單位 */
    if (sd_card_type == SD_TYPE_V2 && (ocr[0] & 0x40)) {
        sd_card_type = SD_TYPE_SDHC;
    }

    /* 7. init 全部完成，鮑率加速到 4MHz */
    spi1_set_baud(SD_BAUD_FAST);

    return SD_OK;
}

/* block 號 → 命令參數：SDHC/SDXC 用 block 號，SDSC 用 byte 位址(block*512)。 */
static uint32_t sd_block_to_addr(uint32_t block)
{
    return (sd_card_type == SD_TYPE_SDHC) ? block : (block * SD_BLOCK_SIZE);
}

uint8_t sd_read_block(uint32_t block, uint8_t *buf)
{
    SD_CS_LOW();

    uint8_t rdy = sd_wait_ready(SD_READY_TIMEOUT_MS);
    if (rdy != 0xFF) {
        sd_io_fail(SD_IO_NOT_READY, rdy, block);
        sd_deselect();
        return SD_ERR_READ;
    }

    /* CMD17 (READ_SINGLE_BLOCK)，CRC 被忽略送 0x01 */
    uint8_t r1 = sd_cmd_frame(17, sd_block_to_addr(block), 0x01);
    if (r1 != 0x00) {
        sd_io_fail(SD_IO_RD_CMD_R1, r1, block);
        sd_deselect();
        return SD_ERR_READ;
    }

    /* 等 data token：busy 時卡回 0xFF，收到非 0xFF 就停。
     * 正常是 0xFE；其他值代表 error token。 */
    uint8_t token = 0xFF;
    uint32_t start = systick_get_ms();
    uint32_t spins = 0;
    do {
        token = spi1_transfer_byte(0xFF);
        if (token != 0xFF) {
            break;
        }
        if (systick_get_ms() - start > SD_READ_TIMEOUT_MS) {
            sd_io_fail(SD_IO_RD_TOKEN_TMO, token, block);
            sd_deselect();
            return SD_ERR_READ;
        }
        if (++spins > SD_SPIN_BEFORE_YIELD) {
            spi1_poll_yield();          /* 卡遲遲不給 token，別空轉燒 CPU */
        }
    } while (1);

    if (token != SD_TOKEN_START) {             // error token，不是 0xFE
        sd_io_fail(SD_IO_RD_ERR_TOKEN, token, block);
        sd_deselect();
        return SD_ERR_READ;
    }

    /* 讀 512 byte 資料 + 2 byte CRC（丟掉，CRC 沒開） */
    for (int i = 0; i < SD_BLOCK_SIZE; i++) {
        buf[i] = spi1_transfer_byte(0xFF);
    }
    spi1_transfer_byte(0xFF);
    spi1_transfer_byte(0xFF);

    sd_deselect();
    return SD_OK;
}

/* CMD13 (SEND_STATUS)，回應是 R2 = R1 + 1 byte status，在線且健康的卡兩個都是 0x00。
 *
 * 為什麼要先 wait_ready：卡不在時 MISO 可能被上拉成 0xFF（R1 收不到 MSB=0，
 * 自然失敗），也可能浮接讀成 0x00 —— 單看 R1 會把 0x00 當成「命令接受」。
 * 先要求讀到 0xFF（卡放開 DO）再送命令，浮接的線很難同時騙過這兩關。 */
uint8_t sd_check_alive(void)
{
    SD_CS_LOW();

    uint8_t rdy = sd_wait_ready(SD_ALIVE_READY_MS);
    if (rdy != 0xFF) {
        sd_deselect();
        return SD_ERR_STATUS;
    }

    uint8_t r1 = sd_cmd_frame(13, 0x00000000, 0x01);
    uint8_t r2 = spi1_transfer_byte(0xFF);
    sd_deselect();

    return (r1 == 0x00 && r2 == 0x00) ? SD_OK : SD_ERR_STATUS;
}

uint8_t sd_write_block(uint32_t block, const uint8_t *buf)
{
    SD_CS_LOW();

    uint8_t rdy = sd_wait_ready(SD_READY_TIMEOUT_MS);
    if (rdy != 0xFF) {
        sd_io_fail(SD_IO_NOT_READY, rdy, block);
        sd_deselect();
        return SD_ERR_WRITE;
    }

    /* CMD24 (WRITE_SINGLE_BLOCK) */
    uint8_t r1 = sd_cmd_frame(24, sd_block_to_addr(block), 0x01);
    if (r1 != 0x00) {
        sd_io_fail(SD_IO_WR_CMD_R1, r1, block);
        sd_deselect();
        return SD_ERR_WRITE;
    }

    /* token 前先送一個 dummy（規格建議的 Nwr 間隔），再送 start token */
    spi1_transfer_byte(0xFF);
    spi1_transfer_byte(SD_TOKEN_START);

    /* 送 512 byte 資料 + 2 byte 假 CRC
     *
     * data-out 期間卡不會在 MISO 上說話，所以這段是純送 —— 正好符合
     * spi1_send_buffer() 那條 TX-only DMA 的前提（等卡回應的地方就不行，
     * 收不到 MISO）。512 bytes @2.6MHz ≈ 1.6ms，跟 OLED 一次 1024 bytes
     * 同一個量級，按 bus_port.h 的粒度判準就是該睡的：DMA 跑的時候
     * task 進 Blocked，不再逐 byte 忙等。
     *
     * buf 來自 FatFs（FIL 內的 sector 緩衝或呼叫端的陣列），必須在 DMA
     * 讀得到的主 SRAM。FreeRTOS heap（= 所有 task stack）在 CCM，DMA 碰
     * 不到；目前的 FIL/FATFS 都是 static，所以沒問題。 */
    if (spi1_send_buffer(buf, SD_BLOCK_SIZE) != 0) {
        /* spi1_send_buffer 兩種失敗都回 -1：buffer 位址被 dma_mem_ok 擋下，
         * 或 DMA/SPI 傳輸逾時。回頭自己判一次把兩者分開 —— 前者是程式錯誤
         * （buffer 放在 CCM，要改 code），後者是硬體/供電問題，查的方向完全
         * 不同，壓成同一個碼等於把最有用的線索丟掉。 */
        sd_io_fail(dma_mem_ok(buf, SD_BLOCK_SIZE) ? SD_IO_WR_DMA_TMO
                                                  : SD_IO_WR_DMA_MEM,
                   0, block);
        sd_deselect();                  /* block 送到一半，整筆放棄 */
        return SD_ERR_WRITE;
    }
    spi1_transfer_byte(0xFF);
    spi1_transfer_byte(0xFF);

    /* data response token：低 5 bit = xxx0_sss1，sss=010（-> 0x05）代表卡已接受。
     * 其他常見值：0x0B = CRC error(sss=101)、0x0D = write error(sss=110)。 */
    uint8_t resp = spi1_transfer_byte(0xFF);
    if ((resp & 0x1F) != 0x05) {
        sd_io_fail(SD_IO_WR_RESP, resp, block);
        sd_deselect();
        return SD_ERR_WRITE;
    }

    /* 卡寫 flash 期間會把 MISO 拉低(回 0x00) = busy，等到回 0xFF 才算寫完。
     *
     * 這就是把 logger 的 Peak% 推到 90.8% 的那個迴圈（見上面
     * SD_WRITE_TIMEOUT_MS 的註解）。忙等 SD_SPIN_BEFORE_YIELD 次之後改成
     * 讓出 CPU：正常的 program time 落在毫秒級，會走到 yield，但一次只
     * 睡 1ms，寫入吞吐量幾乎不受影響；而遇到 block erase 停幾百毫秒時，
     * 讓出來的就是整整幾百毫秒的 CPU。 */
    uint32_t start = systick_get_ms();
    uint32_t spins = 0;
    while (spi1_transfer_byte(0xFF) == 0x00) {
        if (systick_get_ms() - start > SD_WRITE_TIMEOUT_MS) {
            sd_io_fail(SD_IO_WR_BUSY_TMO, 0x00, block);
            sd_deselect();
            return SD_ERR_WRITE;
        }
        if (++spins > SD_SPIN_BEFORE_YIELD) {
            spi1_poll_yield();
        }
    }

    sd_deselect();
    return SD_OK;
}
