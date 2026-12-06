# bsp_uart

UART BSP，提供两种独立 DMA 通道：环形 DMA 接收（循环 DMA + 空闲线切分）和软件双缓冲 DMA 发送。HAL 回调只负责切分数据与推进发送状态，协议解析和业务逻辑应放在任务上下文。

## 常用功能

### 环形 DMA 接收（空闲线切分）

RX 使用硬件循环 DMA（`DMA_CIRCULAR`），HAL 空闲线（IDLE）/半满/全满事件到来时按 DMA 写入位置切分新数据并回调；环形缓冲回绕时会拆成尾、头两段分别回调（摘自 `modules/dm_imu/imu_rs485`）：

```c
#include "bsp_uart.h"

/* 推荐用 BSP_UART_DMA_BUFFER：H7 自动 32 字节对齐并放入 .axi_ram，F4 退化为普通数组 */
static BSP_UART_DMA_BUFFER(dma_buffer_, 256U);

static void my_rx_callback(uint8_t* data, size_t size)
{
    /* data 指向 DMA 缓冲内本次新收到的片段，仅本次回调有效 */
}

static STM32UART_t uart_rx;

err_t uart_rx_init(UART_HandleTypeDef* huart)
{
    err_t err = STM32UART_Init(&uart_rx, huart,
                               (BSP_UART_RawData_t){dma_buffer_, sizeof(dma_buffer_)},
                               my_rx_callback);       /* 1. 绑定句柄/缓冲/回调 */
    return STM32UART_SetRxDMA(&uart_rx);              /* 2. 启动环形 DMA 接收 */
}
```

### 软件双缓冲 DMA 发送

软件双缓冲轮转（`DMA_NORMAL`）：DMA 空闲时 `Write` 立即发送；忙时写入另一块缓冲排队一帧，UART TC 完成中断后自动切页续发：

```c
static BSP_UART_DMA_BUFFER(tx_buf0, 64U);
static BSP_UART_DMA_BUFFER(tx_buf1, 64U);
static STM32UARTFrameTx_t uart_tx;

err_t uart_tx_init(UART_HandleTypeDef* huart)
{
    err_t err = STM32UARTFrameTx_Init(&uart_tx, huart,
                                      (BSP_UART_RawData_t){tx_buf0, sizeof(tx_buf0)},
                                      (BSP_UART_RawData_t){tx_buf1, sizeof(tx_buf1)},
                                      NULL);
    return STM32UARTFrameTx_SetTxDMA(&uart_tx);
}

void send_frame(const uint8_t* data, size_t size)
{
    /* 忙时排队；pending 已满返回 BUSY，不覆盖已接受的帧 */
    (void)STM32UARTFrameTx_Write(&uart_tx, data, size);
}
```

## 注意事项

- 缓冲区由调用方持有，BSP 不管理生命周期；RX/TX 缓冲必须在整个使用期间有效。
- RX 回调运行在 HAL 回调（中断）上下文，必须短且非阻塞；延后处理须先拷贝。
- 发生 RX 帧错/溢出等 HAL 错误时，BSP 会在突发限流内于 ISR 自动重启环形 DMA；连续出错时自动延迟到 FreeRTOS 定时器（任务上下文）冷却恢复，上层也可在任务中通过 `STM32UART_GetRxErrorCount()` 检测丢包或调用 `STM32UART_RestartRxDMA()` 兜底重启。
- 两块 TX 缓冲必须等长、非重叠且 ≤ 65535 字节（DMA NDTR 为 16 位）；单次 `Write` 不能超过缓冲容量。
- 软件双缓冲 TX 只保留一块 pending 缓冲，已满返回 `BUSY`；返回失败表示本次写入未被接受，可安全重试。
- STM32H7 等开启 D-Cache 的平台会在 RX 读取前自动执行 `SCB_InvalidateDCache_by_Addr`，在 TX DMA 启动前自动执行 `SCB_CleanDCache_by_Addr`；F4 等无 Cache 平台自动退化为空操作。
- 推荐使用 `BSP_UART_DMA_BUFFER(name, size)`（H7 BDMA 场景如 LPUART1 用 `BSP_UART_BDMA_BUFFER`）声明缓冲区；若旧模块未迁移到 `.axi_ram` / 未按 32 字节对齐，普通 DMA 场景在 H7 上会自动回退到 BSP 内部 `.axi_ram` 缓冲并输出告警日志。
