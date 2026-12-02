---
marp: true
paginate: true
title: 改統計就壞 I2C —— 一個 STOP 時序 race
---

# 改統計就壞 I2C

### 一個 STM32F407 I2C 的 STOP 時序 race

STM32F407 / FreeRTOS / I2C1 400kHz

---

## 系統背景

| 項目 | 內容 |
|---|---|
| MCU | STM32F407，168MHz，FreeRTOS |
| I2C1 | 400kHz，掛 MPU6050（0x68）、INA219（0x40） |
| driver | 兩條路徑：**polling**（忙等旗標）、**async**（ISR 狀態機推進） |
| 互斥 | 所有 I2C 交易包在 `i2c1_lock()` 裡，同一時間只有一個 task 用 |

`ina219_init()`：**polling 寫設定 → 馬上 async 讀回比對**

---

## 症狀

改了 CPU 統計的 ISR hook（加上 BASEPRI 遮中斷），燒進去後：

```
[--] INA219    not found (try: i2cscan)
```

但是：

```
> i2cscan
  0x40  INA219
  0x68  MPU6050
```

```
errors    nack 0  bus 0  timeout 23
```

**裝置在、位址對，async 讀取卻一直逾時**

---

## timeout 代表什麼

| 計數 | 意思 |
|---|---|
| nack | slave 沒回應 |
| bus | BERR / ARLO / OVR，線路出錯 |
| **timeout** | **交易開始了，但 ISR 沒把它推完，硬體也沒報錯** |

→ 不是接線，不是雜訊，是「流程停住了」

---

## 第一個懷疑：中斷優先權

同一次改動也把 I2C 中斷從 prio 6 改成 5

→ 改回 6：**還是壞**

---

## A/B 測試，逐步縮小範圍

| 版本 | 優先權 | hook 遮中斷 | 結果 |
|---|---|---|---|
| 改動後 | 5 | 有 | ❌ |
| 改回優先權 | 6 | 有 | ❌ |
| HEAD（改動前） | 6 | 沒有 | ✅ |
| 只拿掉遮中斷 | 6 | **沒有** | ✅ |

看起來兇手是「遮中斷」

---

## 但遮中斷不可能影響 I2C

hook 的組語：

```
mrs  r2, BASEPRI      ; 存原值
mov  r3, #0x50
msr  BASEPRI, r3      ; 拉到 5
...                   ; 更新統計變數
msr  BASEPRI, r2      ; 寫回原值
```

- 進出都成對，原值正確寫回
- I2C 的流程完全不經過這些變數

**相關 ≠ 因果** → 不再猜，去看現場

---

## 除錯方法：記錄現場，事後再印

```c
/* ISR：只計數，不改變時序 */
s_dbg_ev_n++;

/* task：逾時那一刻、收尾之前，存進 static 陣列 */
if (i2c1_xfer_wait() != 0) {
    s_dbg[0] = s_a.state;    s_dbg[2] = I2C1->SR1;
    s_dbg[3] = I2C1->SR2;    s_dbg[4] = I2C1->CR1;
    s_dbg[6] = s_dbg_ev_n;   s_dbg[7] = BASEPRI;  ...
    /* 原本的收尾：送 STOP、關中斷 */
}

/* CLI status：使用者下指令時才用 UART 印 */
```

- ISR 裡不能印：UART 一個字元 87µs，會破壞時序
- 一定要在收尾**之前**記：收尾會送 STOP，現場就沒了

---

## 現場資料

| 欄位 | 值 | 意思 |
|---|---|---|
| `state` | `ADDR_W` | 位址已寫進 DR，在等 slave 回應 |
| `ev_n` | 1 | 中斷只進來一次（處理 SB） |
| `SR1` | 0x0000 | 沒有 ADDR，也沒有 AF（NACK） |
| `SR2` | 0x0000 | **MSL=0、BUSY=0** |
| `CR1` | 0x0401 | PE、ACK；START、STOP 都已清除 |
| `basepri` | 0 | 正常還原 |
| `nvic` | prio 6，已啟用，沒在排隊 | 正常 |

---

## 判讀

1. 中斷進來一次，狀態機推進到 `ADDR_W` → **START 成功，位址已寫出**
2. SR1 沒有 ADDR、也沒有 AF → **slave 沒機會回應，位址沒送完**
3. SR2：MSL=0、BUSY=0 → **master 自己放掉匯流排**
4. 沒有 ARLO / BERR → 放手的原因只剩一個：**執行了 STOP**
5. 這筆交易沒寫過 STOP → 是**之前留下來的請求**
6. BASEPRI、NVIC 都正常 → 排除「遮中斷沒還原」

---

## 找出誰留下 STOP

```c
int ina219_init(void)
{
    i2c1_write_reg16(INA219_ADDR, REG_CONFIG, CONFIG_VALUE);  // ① polling 寫
    ina219_read16(REG_CONFIG, &cfg);                          // ② async 讀
}
```

① 的結尾：

```c
I2C1->CR1 |= I2C_CR1_STOP;
return I2C_OK;               // 設了 STOP 就返回，不等硬體做完
```

② 的開頭：

```c
I2C1->CR1 |= I2C_CR1_ACK;    // 馬上寫 CR1
```

---

## 設 STOP ≠ STOP 已送出

```
CPU：CR1.STOP = 1            ← 一條指令

硬體：放開 SCL → setup time → 放開 SDA
      （400kHz 下約 1～3µs ≈ 170～500 cycles）

硬體：STOP 出現在線上 → 清 CR1.STOP、清 BUSY
```

這段時間 CPU 已經跑進下一筆交易

---

## `|=` 是讀-改-寫

```c
I2C1->CR1 |= I2C_CR1_ACK;
```

```
① 讀 CR1      → STOP 還是 1
                 ← 硬體這時做完 STOP，清成 0
③ 寫回 CR1    → STOP 又被寫成 1 → 第二個 STOP 請求
```

> RM0090 I2C_CR1：STOP / START / PEC 被硬體清除前，
> 軟體不能寫 CR1，否則可能產生第二個請求。

第二個 STOP 在下一個 START 後執行 → 位址送到一半，master 放手

---

## 完整時序

```
① polling 寫入   ... BTF → CR1.STOP=1 → return
                                 │ STOP 還在送
② async 讀取     CR1 |= ACK ─────┤ ← 讀改寫跨過硬體清 STOP 的那一刻
                 等 BUSY
                 CR1 |= START
                 ISR：SB → 寫位址 → state=ADDR_W   (ev_n=1)
                 第二個 STOP 生效 → MSL=0、BUSY=0
                 沒有 ADDR、沒有 AF → 50ms 逾時
```

---

## 那為什麼改統計會觸發？

linker 依序把各檔的程式碼排進 flash：

```
app_cpu_stats.o   ← 程式碼變長
device_ina219.o   ← 位址往後推
driver_i2c1.o     ← 位址往後推
```

168MHz 下 flash 要 5 個 wait state，靠 ART 加速器（16 byte 預取 + 1KB 指令快取）

- 位址一變：跨 16 byte 邊界的位置、快取命中都跟著變
- 「設 STOP → 寫 CR1」這段路徑差幾十個 cycle
- 剛好被推進危險窗口

**本來就存在的 race，改動只是讓它露出來**（這部分是推論，未量測）

---

## 印證這個解釋的現象

| 現象 | 解釋 |
|---|---|
| 改不相干的檔案就時好時壞 | 每次改動程式碼大小不同 |
| 開機**每次**都失敗 | 開機流程固定，時序每次幾乎一樣 |
| 每 5 秒的重探也每次失敗（timeout 23） | 重探跑的是同一個 `ina219_init()` |
| HEAD 正常 | 排列剛好落在安全那一側 |

---

## 影響範圍不只 INA219

| 位置 | STOP 之後馬上寫 CR1 |
|---|---|
| `ina219_init()` | polling 寫 → async 讀 |
| `ina219_read()` | async → async 背靠背 |
| ISR `i2c_async_finish()` | 設 STOP → 清 POS、設 ACK |
| polling 讀取結尾 | 設 STOP → 設 ACK |
| `i2cscan` | 112 筆背靠背 |

→ 不能只改 `ina219_init`，要修在 driver 層

---

## 修法

**規則：STOP 之後不寫 CR1，等到下一筆交易開頭**

```c
static void i2c_begin(void)
{
    uint32_t spin = 20000U;
    while ((I2C1->CR1 & I2C_CR1_STOP) && spin) { spin--; }   // STOP 送完
    spin = 20000U;
    while ((I2C1->SR2 & I2C_SR2_BUSY) && spin) { spin--; }   // 匯流排空了

    I2C1->CR1 = (I2C1->CR1 | I2C_CR1_ACK) & ~I2C_CR1_POS;    // 預設值一次設好
    I2C1->CR1 |= I2C_CR1_START;
}
```

- 所有交易（polling / async / scan）都從 `i2c_begin()` 開始
- 拿掉 STOP 之後恢復 ACK / POS 的寫入（ISR 裡也不用空等）

---

## 驗證

| 項目 | 狀態 |
|---|---|
| 編譯 | ✅ 無 warning |
| 開機 `[ok] INA219`，OLED 顯示 `P:` | ✅ |
| 多次 reset 都正常 | ✅ |
| 長時間執行 `status` timeout 維持 0 | ⬜ |
| 錄製中 MPU 取樣正常 | ⬜ |
| 邏輯分析儀抓到修正前的第二個 STOP | ⬜（直接證據） |
| DWT cycle counter 量「設 STOP → 寫 CR1」間隔 | ⬜（驗證位置推論） |

---

## 學到的

1. **最後改的東西不一定是原因**
   改統計觸發了 bug，但 bug 在 I2C driver
2. **時序 bug 要看現場，不能只看相關性**
   A/B 測試縮小範圍，暫存器資料定位原因
3. **除錯碼不能擾動時序**
   ISR 只計數，現場存起來事後再印
4. **「設定請求」和「硬體完成」是兩件事**
   寫完 STOP 不代表 STOP 送出去了
5. **讀原廠手冊的限制條款**
   RM0090 早就寫了不能這樣寫 CR1
