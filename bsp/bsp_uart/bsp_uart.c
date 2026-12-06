#include "bsp_uart.h"

#include <stdatomic.h>
#include <string.h>

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "task.h"
#include "timers.h"

#define BSP_UART_RX_ERR_WINDOW_MS (10U)
#define BSP_UART_RX_ISR_BURST_LIMIT (3U)
#define BSP_UART_RX_RECOVERY_DELAY_MS (10U)

// ==================== DMA 对象表 ====================
//! RX = 硬件环形 DMA + 软件读指针（IDLE 切分）；TX = 软件双缓冲 DMA。
//! HAL 回调只负责切分数据和推进发送状态，协议解析和复杂业务应放在任务上下文。

//! 环形 DMA RX 控制块映射表。
//! 按 BSP_UART_t 逻辑设备索引，HAL RX 事件通过外设 Instance 反查到对应对象。
static STM32UART_t* stm32_uart_map[BSP_UART_NUMBER] = {0};

//! 软件双缓冲 DMA TX 控制块映射表。
//! HAL TX 完成回调通过该表找到正在发送的 TX 对象，并触发续发。
static STM32UARTFrameTx_t* stm32_uart_frame_tx_map[BSP_UART_NUMBER] = {0};

#if BSP_UART_DMA_FALLBACK_ENABLE
//! H7 兼容旧模块回退缓冲：位于 .axi_ram 且按 D-Cache line 对齐。
//! 当调用方把 RX/FrameTx 缓冲放在 DTCMRAM 或未按 Cache line 对齐时自动回退使用。
static uint8_t stm32_uart_rx_fallback_buf
    [BSP_UART_NUMBER][BSP_UART_DMA_ALIGN_UP(BSP_UART_DMA_FALLBACK_RX_SIZE)]
    BSP_UART_ALIGN_ATTR(BSP_UART_DCACHE_LINE_SIZE) BSP_UART_DMA_SECTION;
static uint8_t stm32_uart_tx_fallback_buf
    [BSP_UART_NUMBER][2U][BSP_UART_DMA_ALIGN_UP(BSP_UART_DMA_FALLBACK_TX_SIZE)]
    BSP_UART_ALIGN_ATTR(BSP_UART_DCACHE_LINE_SIZE) BSP_UART_DMA_SECTION;
#endif

//! RX 突发错误冷却恢复定时器（静态分配，避免 ISR 连续出错时风暴抢占 CPU）。
static StaticTimer_t rx_recovery_timer_buf;
static TimerHandle_t rx_recovery_timer = NULL;
static atomic_uint rx_recovery_timer_state = 0U; /* 0=未创建 1=创建中 2=就绪 */
static atomic_bool rx_recovery_timer_armed = false;

static void STM32_UART_RxRecoveryTimerCallback(TimerHandle_t xTimer);

// ==================== D-Cache 与 F4/H7 硬件适配工具 ====================

static inline bool STM32_UART_IsDCacheEnabled(void) {
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  return (SCB->CCR & SCB_CCR_DC_Msk) != 0U;
#else
  return false;
#endif
}

//! 将指定地址区间覆盖的 D-Cache cache line 刷回内存（TX DMA 启动前调用）。
static inline void STM32_UART_CleanDCacheByAddr(const void* addr, size_t size) {
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if ((addr == NULL) || (size == 0U) || !STM32_UART_IsDCacheEnabled()) {
    return;
  }
  const uintptr_t line_mask = (uintptr_t)(BSP_UART_DCACHE_LINE_SIZE - 1U);
  const uintptr_t start = ((uintptr_t)addr) & ~line_mask;
  const uintptr_t end = (((uintptr_t)addr) + size + line_mask) & ~line_mask;
  if (end > start) {
    SCB_CleanDCache_by_Addr((uint32_t*)start, (int32_t)(end - start));
  }
#else
  RM_UNUSED(addr);
  RM_UNUSED(size);
#endif
}

//! 使指定地址区间覆盖的 D-Cache cache line 失效（RX DMA 读取前调用）。
static inline void STM32_UART_InvalidateDCacheByAddr(void* addr, size_t size) {
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if ((addr == NULL) || (size == 0U) || !STM32_UART_IsDCacheEnabled()) {
    return;
  }
  const uintptr_t line_mask = (uintptr_t)(BSP_UART_DCACHE_LINE_SIZE - 1U);
  const uintptr_t start = ((uintptr_t)addr) & ~line_mask;
  const uintptr_t end = (((uintptr_t)addr) + size + line_mask) & ~line_mask;
  if (end > start) {
    SCB_InvalidateDCache_by_Addr((uint32_t*)start, (int32_t)(end - start));
  }
#else
  RM_UNUSED(addr);
  RM_UNUSED(size);
#endif
}

//! 状态同时被任务和 ISR 访问；保存 PRIMASK，兼容嵌套临界区。
static inline uint32_t STM32_UART_Lock(void) {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static inline void STM32_UART_Unlock(uint32_t primask) {
  __set_PRIMASK(primask);
}

//! 原子清除 UART 控制寄存器指定位（避免与同串口 TX 并发修改 CR1/CR3 时互相覆盖）。
static inline void STM32_UART_AtomicClearBit(volatile uint32_t* reg,
                                             uint32_t mask) {
#if defined(ATOMIC_CLEAR_BIT)
  ATOMIC_CLEAR_BIT(*reg, mask);
#else
  const uint32_t primask = STM32_UART_Lock();
  CLEAR_BIT(*reg, mask);
  STM32_UART_Unlock(primask);
#endif
}

//! 清除 UART 残留的 RX 错误与空闲标志（H7 通过 ICR 清除并仅冲刷 RDR，F4 读 SR+DR）。
static inline void STM32_UART_ClearRxFlags(UART_HandleTypeDef* huart) {
#if defined(UART_CLEAR_OREF)
  __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_PEF | UART_CLEAR_FEF |
                                   UART_CLEAR_NEF | UART_CLEAR_OREF |
                                   UART_CLEAR_IDLEF);
#if defined(UART_RXDATA_FLUSH_REQUEST)
  /* RQR 为只写触发寄存器：仅冲刷 RX 数据寄存器/FIFO，绝不触碰 TX。 */
  huart->Instance->RQR = UART_RXDATA_FLUSH_REQUEST;
#endif
#else
  __HAL_UART_CLEAR_OREFLAG(huart);
#endif
}

//! 关闭 UART RX 侧错误/空闲中断与 DMA 接收请求（不触碰同寄存器内的 TX 位）。
static inline void STM32_UART_ClearRxInterrupts(UART_HandleTypeDef* huart) {
  STM32_UART_AtomicClearBit(
      &huart->Instance->CR1,
      USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE);
#ifdef USART_CR3_RXFTIE
  STM32_UART_AtomicClearBit(
      &huart->Instance->CR3,
      USART_CR3_EIE | USART_CR3_DMAR | USART_CR3_RXFTIE);
#else
  STM32_UART_AtomicClearBit(&huart->Instance->CR3,
                            USART_CR3_EIE | USART_CR3_DMAR);
#endif
}

//! 判断当前 DMA 句柄是否绑定到 H7 BDMA 通道。
static inline bool STM32_UART_DMA_IsBDMA(const DMA_HandleTypeDef* hdma) {
#if defined(IS_BDMA_CHANNEL_INSTANCE)
  return (hdma != NULL) && (hdma->Instance != NULL) &&
         IS_BDMA_CHANNEL_INSTANCE(hdma->Instance);
#else
  RM_UNUSED(hdma);
  return false;
#endif
}

//! 判断 DMA 流/通道硬件使能位是否置位（兼容 F4 DMA_Stream 和 H7 DMA/BDMA）。
static inline bool STM32_UART_DMA_IsEnabled(const DMA_HandleTypeDef* hdma) {
  if ((hdma == NULL) || (hdma->Instance == NULL)) {
    return false;
  }
#if defined(IS_DMA_STREAM_INSTANCE) && defined(BDMA_CCR_EN)
  if (IS_DMA_STREAM_INSTANCE(hdma->Instance)) {
    return (((DMA_Stream_TypeDef*)hdma->Instance)->CR & DMA_SxCR_EN) != 0U;
  }
  return (((BDMA_Channel_TypeDef*)hdma->Instance)->CCR & BDMA_CCR_EN) != 0U;
#else
  return (((DMA_Stream_TypeDef*)hdma->Instance)->CR & DMA_SxCR_EN) != 0U;
#endif
}

//! 判断 DMA 流/通道硬件循环模式位是否置位。
static inline bool STM32_UART_DMA_IsCircular(const DMA_HandleTypeDef* hdma) {
  if ((hdma == NULL) || (hdma->Instance == NULL)) {
    return false;
  }
#if defined(IS_DMA_STREAM_INSTANCE) && defined(BDMA_CCR_CIRC)
  if (IS_DMA_STREAM_INSTANCE(hdma->Instance)) {
    return (((DMA_Stream_TypeDef*)hdma->Instance)->CR & DMA_SxCR_CIRC) != 0U;
  }
  return (((BDMA_Channel_TypeDef*)hdma->Instance)->CCR & BDMA_CCR_CIRC) != 0U;
#else
  return (((DMA_Stream_TypeDef*)hdma->Instance)->CR & DMA_SxCR_CIRC) != 0U;
#endif
}

//! 关闭指定 DMA 流/通道的全部中断。
static inline void STM32_UART_DMA_DisableAllIT(DMA_HandleTypeDef* hdma) {
  __HAL_DMA_DISABLE_IT(hdma, DMA_IT_TC | DMA_IT_HT | DMA_IT_TE | DMA_IT_DME);
  if (!STM32_UART_DMA_IsBDMA(hdma)) {
    __HAL_DMA_DISABLE_IT(hdma, DMA_IT_FE);
  }
}

//! 检查缓冲区是否位于当前 DMA 控制器可访问的内存区域。
static bool STM32_UART_IsDmaAccessible(const DMA_HandleTypeDef* hdma,
                                       const void* addr, size_t size) {
  if ((addr == NULL) || (size == 0U)) {
    return false;
  }

  const uintptr_t start = (uintptr_t)addr;
  const uintptr_t end = start + size;
  if (end < start) {
    return false;
  }

#if defined(FLASH_BASE) && defined(FLASH_END)
  /* UART DMA 缓冲（含 TX 写入与 RX 接收）均必须位于可写 SRAM，不能落在 Flash。 */
  if ((start <= (uintptr_t)FLASH_END) && (end > (uintptr_t)FLASH_BASE)) {
    return false;
  }
#endif

#if defined(D1_DTCMRAM_BASE)
  /* STM32H7: ITCM (0x00000000..0x00010000) 和 DTCM (0x20000000..0x20020000)
   * 仅 CPU / MDMA 可访问，DMA1/DMA2/BDMA 均不可访问。 */
  if (start < 0x00010000UL) {
    return false;
  }
  if ((start < (D1_DTCMRAM_BASE + 0x00020000UL)) && (end > D1_DTCMRAM_BASE)) {
    return false;
  }
  if (STM32_UART_DMA_IsBDMA(hdma)) {
#if defined(D3_SRAM_BASE)
    /* BDMA 仅能访问 D3 域 SRAM4（RAM_D3）：H723/H725/H733/H735 为 16KB，其余 H7 为 64KB。 */
#if defined(STM32H723xx) || defined(STM32H725xx) || defined(STM32H733xx) || \
    defined(STM32H735xx)
    const uintptr_t d3_sram_size = 0x00004000UL;
#else
    const uintptr_t d3_sram_size = 0x00010000UL;
#endif
    return (start >= D3_SRAM_BASE) && (end <= (D3_SRAM_BASE + d3_sram_size));
#else
    return false;
#endif
  }
#elif defined(CCMDATARAM_BASE)
  RM_UNUSED(hdma);
  /* STM32F4: CCMRAM (0x10000000..0x10010000) 仅 CPU 可访问，DMA 不可访问。 */
  if ((start < (CCMDATARAM_BASE + 0x00010000UL)) && (end > CCMDATARAM_BASE)) {
    return false;
  }
#else
  RM_UNUSED(hdma);
#endif
  return true;
}

//! 检查 RX DMA 缓冲区首地址和长度是否均按 D-Cache line（32 字节）对齐。
//! 避免 InvalidateDCache 误清同 cache line 内的相邻变量；D-Cache 未启用时放行。
static bool STM32_UART_IsCacheLineAligned(const void* addr, size_t size) {
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if (!STM32_UART_IsDCacheEnabled()) {
    return true;
  }
  const uintptr_t line_mask = (uintptr_t)(BSP_UART_DCACHE_LINE_SIZE - 1U);
  return ((((uintptr_t)addr) & line_mask) == 0U) && ((size & line_mask) == 0U);
#else
  RM_UNUSED(addr);
  RM_UNUSED(size);
  return true;
#endif
}

//! 检查两块 TX 缓冲在开启 D-Cache 时是否均按 32 字节对齐且不共享 cache line。
static bool STM32_UART_TxBuffersCacheSeparated(BSP_UART_RawData_t buf0,
                                               BSP_UART_RawData_t buf1) {
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
  if (!STM32_UART_IsDCacheEnabled()) {
    return true;
  }
  const uintptr_t line_mask = (uintptr_t)(BSP_UART_DCACHE_LINE_SIZE - 1U);
  const uintptr_t addr0 = (uintptr_t)buf0.addr_;
  const uintptr_t addr1 = (uintptr_t)buf1.addr_;
  const uintptr_t distance =
      (addr0 < addr1) ? (addr1 - addr0) : (addr0 - addr1);
  return ((addr0 & line_mask) == 0U) && ((addr1 & line_mask) == 0U) &&
         (distance >= BSP_UART_DMA_ALIGN_UP(buf0.size_));
#else
  RM_UNUSED(buf0);
  RM_UNUSED(buf1);
  return true;
#endif
}

//! 检查 RX 缓冲是否同时满足 DMA 可访问与 Cache line 对齐要求。
static bool STM32_UART_IsRxBufValid(const DMA_HandleTypeDef* hdma,
                                    BSP_UART_RawData_t buf) {
  return STM32_UART_IsDmaAccessible(hdma, buf.addr_, buf.size_) &&
         STM32_UART_IsCacheLineAligned(buf.addr_, buf.size_);
}

//! 检查软件双缓冲 TX 的两块缓冲是否同时满足 DMA 可访问与 Cache 隔离要求。
static bool STM32_UART_IsTxBufsValid(const DMA_HandleTypeDef* hdma,
                                     BSP_UART_RawData_t buf0,
                                     BSP_UART_RawData_t buf1) {
  return STM32_UART_IsDmaAccessible(hdma, buf0.addr_, buf0.size_) &&
         STM32_UART_IsDmaAccessible(hdma, buf1.addr_, buf1.size_) &&
         STM32_UART_TxBuffersCacheSeparated(buf0, buf1);
}

//! 两块缓冲必须等长且不重叠，长度受 DMA 16 位 NDTR 限制。
static bool STM32_UART_TX_ValidBuffers(BSP_UART_RawData_t buf0,
                                       BSP_UART_RawData_t buf1) {
  const uintptr_t addr0 = (uintptr_t)buf0.addr_;
  const uintptr_t addr1 = (uintptr_t)buf1.addr_;
  const uintptr_t distance =
      (addr0 < addr1) ? (addr1 - addr0) : (addr0 - addr1);
  return (buf0.addr_ != NULL) && (buf1.addr_ != NULL) && (buf0.size_ > 0U) &&
         (buf0.size_ <= UINT16_MAX) && (buf0.size_ == buf1.size_) &&
         (distance >= buf0.size_);
}

//! 将 HAL 外设 Instance 转换为 BSP UART 逻辑 ID。
//! 该函数集中维护 UART 外设和 BSP 枚举的映射关系，新增串口时优先在这里补映射。
BSP_UART_t BSP_UART_get_id(USART_TypeDef* addr) {
  if (addr == NULL) {
    return BSP_UART_ID_ERROR;
  }

#ifdef USART1
  if (addr == USART1) return BSP_USART1;
#endif
#ifdef USART2
  if (addr == USART2) return BSP_USART2;
#endif
#ifdef USART3
  if (addr == USART3) return BSP_USART3;
#endif
#ifdef USART4
  if (addr == USART4) return BSP_USART4;
#endif
#ifdef USART5
  if (addr == USART5) return BSP_USART5;
#endif
#ifdef USART6
  if (addr == USART6) return BSP_USART6;
#endif
#ifdef USART7
  if (addr == USART7) return BSP_USART7;
#endif
#ifdef USART8
  if (addr == USART8) return BSP_USART8;
#endif
#ifdef USART9
  if (addr == USART9) return BSP_USART9;
#endif
#ifdef USART10
  if (addr == USART10) return BSP_USART10;
#endif
#ifdef UART1
  if (addr == UART1) return BSP_UART1;
#endif
#ifdef UART2
  if (addr == UART2) return BSP_UART2;
#endif
#ifdef UART3
  if (addr == UART3) return BSP_UART3;
#endif
#ifdef UART4
  if (addr == UART4) return BSP_UART4;
#endif
#ifdef UART5
  if (addr == UART5) return BSP_UART5;
#endif
#ifdef UART6
  if (addr == UART6) return BSP_UART6;
#endif
#ifdef UART7
  if (addr == UART7) return BSP_UART7;
#endif
#ifdef UART8
  if (addr == UART8) return BSP_UART8;
#endif
#ifdef UART9
  if (addr == UART9) return BSP_UART9;
#endif
#ifdef UART10
  if (addr == UART10) return BSP_UART10;
#endif
#ifdef LPUART1
  if (addr == LPUART1) return BSP_LPUART1;
#endif
#ifdef LPUART2
  if (addr == LPUART2) return BSP_LPUART2;
#endif
#ifdef LPUART3
  if (addr == LPUART3) return BSP_LPUART3;
#endif

  return BSP_UART_ID_ERROR;
}

//! 检查 BSP UART 逻辑 ID 是否可用。
//! BSP_UART_ID_ERROR 和越界值都视为非法，避免访问对象表越界。
static bool BSP_UART_is_valid_id(BSP_UART_t id) {
  return (id != BSP_UART_ID_ERROR) && (id < BSP_UART_NUMBER);
}

// ==================== 环形 DMA RX ====================

//! 初始化环形 DMA RX 控制块。
//! 该函数只做参数绑定和对象注册；DMA 接收由 STM32UART_SetRxDMA() 显式启动。
//! 先完成所有参数与运行状态检查，再写入控制块，避免重复初始化失败破坏在线对象。
err_t STM32UART_Init(STM32UART_t* self, UART_HandleTypeDef* uart_handle,
                     BSP_UART_RawData_t dma_buff_rx,
                     STM32UART_RxCallback_t callback) {
  if (self == NULL) {
    LOG_ERROR("UART", "接收初始化失败：对象为空");
    return PTR_NULL;
  }

  ASSERT(uart_handle != NULL);
  if (uart_handle == NULL) {
    self->last_error_ = PTR_NULL;
    LOG_ERROR("UART", "接收初始化失败：HAL句柄为空");
    return self->last_error_;
  }

  const BSP_UART_t id = BSP_UART_get_id(uart_handle->Instance);
  ASSERT(BSP_UART_is_valid_id(id));
  if (!BSP_UART_is_valid_id(id)) {
    self->last_error_ = NOT_FOUND;
    LOG_ERROR("UART", "接收初始化失败：不支持的UART外设");
    return self->last_error_;
  }

  ASSERT(dma_buff_rx.addr_ != NULL);
  if (dma_buff_rx.addr_ == NULL) {
    self->last_error_ = PTR_NULL;
    LOG_ERROR("UART", "接收初始化失败：DMA缓冲区地址为空");
    return self->last_error_;
  }

  ASSERT((dma_buff_rx.size_ > 0U) && (dma_buff_rx.size_ <= UINT16_MAX));
  if ((dma_buff_rx.size_ == 0U) || (dma_buff_rx.size_ > UINT16_MAX)) {
    self->last_error_ = SIZE_ERR;
    LOG_ERROR("UART", "接收初始化失败：DMA缓冲区长度无效");
    return self->last_error_;
  }

  ASSERT((stm32_uart_map[id] == NULL) || (stm32_uart_map[id] == self));
  if ((stm32_uart_map[id] != NULL) && (stm32_uart_map[id] != self)) {
    self->last_error_ = BUSY;
    LOG_ERROR("UART", "接收初始化失败：串口逻辑编号=%u 已被其他对象注册",
              (unsigned)id);
    return self->last_error_;
  }

  if ((stm32_uart_map[id] == self) &&
      (self->rx_enabled_ || self->rx_restarting_ ||
       (uart_handle->RxState != HAL_UART_STATE_READY) ||
       STM32_UART_DMA_IsEnabled(uart_handle->hdmarx))) {
    self->last_error_ = BUSY;
    LOG_WARN("UART", "拒绝接收初始化：串口逻辑编号=%u 正在接收或重启中",
             (unsigned)id);
    return self->last_error_;
  }

  BSP_UART_RawData_t selected_buf = dma_buff_rx;
  bool used_fallback = false;
  if (!STM32_UART_IsRxBufValid(uart_handle->hdmarx, selected_buf)) {
#if BSP_UART_DMA_FALLBACK_ENABLE
    if (!STM32_UART_DMA_IsBDMA(uart_handle->hdmarx)) {
      const size_t fallback_cap = sizeof(stm32_uart_rx_fallback_buf[0]);
      size_t fallback_size = BSP_UART_DMA_ALIGN_UP(selected_buf.size_);
      if (fallback_size > fallback_cap) {
        fallback_size = fallback_cap;
      }
      const BSP_UART_RawData_t fallback_buf = {stm32_uart_rx_fallback_buf[id],
                                               fallback_size};
      if (!STM32_UART_IsRxBufValid(uart_handle->hdmarx, fallback_buf)) {
        self->last_error_ = ARG_ERR;
        LOG_ERROR("UART",
                  "接收初始化失败：.axi_ram回退缓冲不可被DMA访问，请检查链接脚本");
        return self->last_error_;
      }
      selected_buf = fallback_buf;
      used_fallback = true;
    } else {
      self->last_error_ = ARG_ERR;
      LOG_ERROR("UART",
                "接收初始化失败：BDMA缓冲必须位于.ram_d3且按32字节对齐");
      return self->last_error_;
    }
#else
    self->last_error_ = ARG_ERR;
    LOG_ERROR("UART", "接收初始化失败：DMA缓冲区地址或Cache对齐无效");
    return self->last_error_;
#endif
  }

  const uint32_t primask = STM32_UART_Lock();
  self->id_ = id;
  self->last_rx_pos_ = 0U;
  self->dma_buff_rx_ = selected_buf;
  self->uart_handle_ = uart_handle;
  self->rx_callback_ = callback;
  self->rx_error_count_ = 0U;
  self->rx_err_window_tick_ = 0U;
  self->rx_err_burst_count_ = 0U;
  self->rx_enabled_ = false;
  self->rx_restart_pending_ = false;
  self->rx_restarting_ = false;
  stm32_uart_map[id] = self;
  self->last_error_ = OK;
  STM32_UART_Unlock(primask);

  if (used_fallback) {
    LOG_WARN("UART",
             "串口逻辑编号=%u 的RX缓冲不满足DMA/Cache要求，已切换至.axi_ram"
             "回退缓冲(%u字节)",
             (unsigned)id, (unsigned)selected_buf.size_);
  }
  LOG_DEBUG("UART", "接收初始化完成 串口逻辑编号=%u 缓冲区=%u字节",
            (unsigned)id, (unsigned)selected_buf.size_);
  return OK;
}

//! 确保 RX 错误冷却恢复定时器已在任务上下文中静态创建。
static void STM32_UART_EnsureRxRecoveryTimer(void) {
  if ((__get_IPSR() != 0U) ||
      (atomic_load(&rx_recovery_timer_state) == 2U)) {
    return;
  }

  uint32_t expected = 0U;
  if (atomic_compare_exchange_strong(&rx_recovery_timer_state, &expected, 1U)) {
    rx_recovery_timer = xTimerCreateStatic(
        "uart_rx_rec", pdMS_TO_TICKS(BSP_UART_RX_RECOVERY_DELAY_MS), pdFALSE,
        NULL, STM32_UART_RxRecoveryTimerCallback, &rx_recovery_timer_buf);
    atomic_store(&rx_recovery_timer_state,
                 (rx_recovery_timer != NULL) ? 2U : 0U);
  } else {
    while (atomic_load(&rx_recovery_timer_state) == 1U) {
      if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        taskYIELD();
      }
    }
  }
}

//! 触发一次性延迟 RX 恢复（兼容任务上下文与 ISR 上下文）。
static void STM32_UART_ScheduleRxRecovery(bool from_isr) {
  if ((xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) ||
      (atomic_load(&rx_recovery_timer_state) != 2U) ||
      (rx_recovery_timer == NULL) ||
      atomic_exchange(&rx_recovery_timer_armed, true)) {
    return;
  }

  if (from_isr) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (xTimerStartFromISR(rx_recovery_timer, &xHigherPriorityTaskWoken) ==
        pdPASS) {
      portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    } else {
      atomic_store(&rx_recovery_timer_armed, false);
    }
  } else if (xTimerStart(rx_recovery_timer, 0U) != pdPASS) {
    atomic_store(&rx_recovery_timer_armed, false);
  }
}

//! 定时器回调：在任务上下文中重试所有待恢复串口的 RX DMA。
static void STM32_UART_RxRecoveryTimerCallback(TimerHandle_t xTimer) {
  RM_UNUSED(xTimer);
  atomic_store(&rx_recovery_timer_armed, false);

  for (size_t i = 0U; i < (size_t)BSP_UART_NUMBER; ++i) {
    STM32UART_t* uart = stm32_uart_map[i];
    if ((uart != NULL) && uart->rx_enabled_ && uart->rx_restart_pending_) {
      (void)STM32UART_RestartRxDMA(uart);
    }
  }
}

//! 在中断上下文中尝试非阻塞重配 Receive-To-Idle 循环接收。
//! 要求 DMA 已配置为 DMA_CIRCULAR 且当前流已物理停止（EN == 0），
//! 绝不调用依赖 HAL_GetTick() 的阻塞接口 HAL_DMA_Abort/HAL_DMA_Init。
static bool STM32_UART_TryRestartRxInISR(STM32UART_t* self) {
  if ((self == NULL) || (self->uart_handle_ == NULL) || !self->rx_enabled_) {
    return false;
  }

  UART_HandleTypeDef* huart = self->uart_handle_;
  DMA_HandleTypeDef* hdma = huart->hdmarx;
  if ((hdma == NULL) || (hdma->Instance == NULL) ||
      (self->dma_buff_rx_.addr_ == NULL) || (self->dma_buff_rx_.size_ == 0U) ||
      (self->dma_buff_rx_.size_ > UINT16_MAX) ||
      (hdma->Init.Mode != DMA_CIRCULAR) || !STM32_UART_DMA_IsCircular(hdma) ||
      !STM32_UART_IsRxBufValid(hdma, self->dma_buff_rx_)) {
    return false;
  }

  if (STM32_UART_DMA_IsEnabled(hdma)) {
    STM32_UART_AtomicClearBit(&huart->Instance->CR3, USART_CR3_DMAR);
    STM32_UART_DMA_DisableAllIT(hdma);
    __HAL_DMA_DISABLE(hdma);
    __DSB();
    if (STM32_UART_DMA_IsEnabled(hdma)) {
      return false;
    }
  }

  hdma->XferAbortCallback = NULL;
  hdma->ErrorCode = HAL_DMA_ERROR_NONE;
  hdma->State = HAL_DMA_STATE_READY;
  __HAL_UNLOCK(hdma);

  STM32_UART_ClearRxInterrupts(huart);
  huart->RxState = HAL_UART_STATE_READY;
  huart->ReceptionType = HAL_UART_RECEPTION_STANDARD;
  huart->ErrorCode = HAL_UART_ERROR_NONE;
  STM32_UART_ClearRxFlags(huart);

  self->last_rx_pos_ = 0U;
  self->rx_restart_pending_ = false;
  self->last_error_ = OK;

  STM32_UART_InvalidateDCacheByAddr(self->dma_buff_rx_.addr_,
                                    self->dma_buff_rx_.size_);

  const HAL_StatusTypeDef rx_status = HAL_UARTEx_ReceiveToIdle_DMA(
      huart, (uint8_t*)self->dma_buff_rx_.addr_,
      (uint16_t)self->dma_buff_rx_.size_);
  if ((rx_status != HAL_OK) || (huart->RxState != HAL_UART_STATE_BUSY_RX) ||
      ((huart->Instance->CR3 & USART_CR3_DMAR) == 0U)) {
    STM32_UART_ClearRxInterrupts(huart);
    if ((hdma->State != HAL_DMA_STATE_ABORT) &&
        STM32_UART_DMA_IsEnabled(hdma)) {
      STM32_UART_DMA_DisableAllIT(hdma);
      __HAL_DMA_DISABLE(hdma);
    }
    huart->RxState = HAL_UART_STATE_READY;
    huart->ReceptionType = HAL_UART_RECEPTION_STANDARD;
    return false;
  }

  return true;
}

//! 内部统一启动环形 DMA RX 路径；from_restart=true 时在启动成功/失败的同一临界区内
//! 同步释放 rx_restarting_，避免 DMA 已启动且打印日志期间丢弃到达的 RX 中断事件。
static err_t STM32_UART_StartRxDMA_Internal(STM32UART_t* self,
                                            bool from_restart) {
  if (self == NULL) {
    LOG_ERROR("UART", "接收DMA配置失败：对象为空");
    return PTR_NULL;
  }

  ASSERT(self->uart_handle_ != NULL);
  if (self->uart_handle_ == NULL) {
    self->last_error_ = PTR_NULL;
    LOG_ERROR("UART", "接收DMA配置失败：HAL句柄为空");
    return self->last_error_;
  }

  if ((self->uart_handle_->Init.Mode & UART_MODE_RX) != UART_MODE_RX) {
    self->last_error_ = NOT_SUPPORT;
    LOG_ERROR("UART", "接收DMA配置失败：串口未启用接收模式");
    return self->last_error_;
  }

  ASSERT(self->uart_handle_->hdmarx != NULL);
  if (self->uart_handle_->hdmarx == NULL) {
    self->last_error_ = PTR_NULL;
    return self->last_error_;
  }

  ASSERT(self->dma_buff_rx_.addr_ != NULL);
  if (self->dma_buff_rx_.addr_ == NULL) {
    self->last_error_ = PTR_NULL;
    return self->last_error_;
  }

  ASSERT((self->dma_buff_rx_.size_ > 0U) &&
         (self->dma_buff_rx_.size_ <= UINT16_MAX));
  if ((self->dma_buff_rx_.size_ == 0U) ||
      (self->dma_buff_rx_.size_ > UINT16_MAX)) {
    self->last_error_ = SIZE_ERR;
    return self->last_error_;
  }

  if (!STM32_UART_IsRxBufValid(self->uart_handle_->hdmarx,
                               self->dma_buff_rx_)) {
    self->last_error_ = ARG_ERR;
    LOG_ERROR("UART", "接收DMA配置失败：缓冲区地址或Cache对齐无效");
    return self->last_error_;
  }

  STM32_UART_EnsureRxRecoveryTimer();

  if ((self->uart_handle_->RxState != HAL_UART_STATE_READY) ||
      (self->uart_handle_->hdmarx->State != HAL_DMA_STATE_READY) ||
      STM32_UART_DMA_IsEnabled(self->uart_handle_->hdmarx)) {
    self->last_error_ = BUSY;
    return self->last_error_;
  }

  self->uart_handle_->hdmarx->Init.Mode = DMA_CIRCULAR;
  const HAL_StatusTypeDef dma_status = HAL_DMA_Init(self->uart_handle_->hdmarx);
  if (dma_status != HAL_OK) {
    self->last_error_ = INIT_ERR;
    LOG_ERROR("UART", "接收DMA初始化失败 HAL状态=%d", (int)dma_status);
    return self->last_error_;
  }

  /* 清除残留错误/空闲标志并冲刷 RDR，防止启动瞬间被旧标志或脏字节触发。 */
  STM32_UART_ClearRxFlags(self->uart_handle_);

  /* 启动前使 RX 缓冲对应的 D-Cache 失效，避免旧脏行回写覆盖 DMA 新数据。 */
  STM32_UART_InvalidateDCacheByAddr(self->dma_buff_rx_.addr_,
                                    self->dma_buff_rx_.size_);

  const bool was_enabled = self->rx_enabled_;
  const uint32_t primask = STM32_UART_Lock();
  self->last_rx_pos_ = 0U;
  self->rx_restart_pending_ = false;
  self->rx_enabled_ = true;
  self->last_error_ = OK;

  const HAL_StatusTypeDef rx_status = HAL_UARTEx_ReceiveToIdle_DMA(
      self->uart_handle_, (uint8_t*)self->dma_buff_rx_.addr_,
      (uint16_t)self->dma_buff_rx_.size_);
  err_t err = OK;
  if (rx_status != HAL_OK) {
    self->rx_enabled_ = was_enabled;
    self->rx_restart_pending_ = was_enabled || from_restart;
    err = (rx_status == HAL_BUSY) ? BUSY : INIT_ERR;
    self->last_error_ = err;
  }
  if (from_restart) {
    self->rx_restarting_ = false;
  }
  STM32_UART_Unlock(primask);

  if (err != OK) {
    LOG_WARN("UART", "DMA空闲线接收启动失败 HAL状态=%d", (int)rx_status);
    return err;
  }

  LOG_DEBUG("UART", "接收DMA启动完成 串口逻辑编号=%u 缓冲区=%u字节",
            (unsigned)self->id_, (unsigned)self->dma_buff_rx_.size_);
  return OK;
}

//! 启动环形 DMA RX。
//! RX DMA 使用 DMA_CIRCULAR，HAL_UARTEx_ReceiveToIdle_DMA() 用 IDLE
//! 事件驱动数据切分。调用前必须保证 dma_buff_rx_
//! 指向的缓冲区在整个接收期间有效。
err_t STM32UART_SetRxDMA(STM32UART_t* self) {
  return STM32_UART_StartRxDMA_Internal(self, false);
}

//! 仅停止 RX DMA 后重新配置 Receive-To-Idle 循环接收，不触碰同串口 TX DMA。
//! HAL 错误回调可能把 DMA/UART 留在残余错误或锁状态，先调用 AbortReceive
//! 并兜底清理 hdmarx，再复位软件读指针并调用统一启动路径。
err_t STM32UART_RestartRxDMA(STM32UART_t* self) {
  if (self == NULL) {
    return PTR_NULL;
  }
  if (self->uart_handle_ == NULL) {
    self->last_error_ = PTR_NULL;
    return self->last_error_;
  }
  if (__get_IPSR() != 0U) {
    self->rx_restart_pending_ = true;
    self->last_error_ = NOT_SUPPORT;
    STM32_UART_ScheduleRxRecovery(true);
    return self->last_error_;
  }

  const uint32_t primask = STM32_UART_Lock();
  if (self->rx_restarting_) {
    STM32_UART_Unlock(primask);
    return BUSY;
  }
  self->rx_restarting_ = true;
  STM32_UART_Unlock(primask);

  UART_HandleTypeDef* huart = self->uart_handle_;
  (void)HAL_UART_AbortReceive(huart);

  if (huart->hdmarx != NULL) {
    huart->hdmarx->XferAbortCallback = NULL;
    if (huart->hdmarx->State == HAL_DMA_STATE_BUSY) {
      (void)HAL_DMA_Abort(huart->hdmarx);
    }
    if (!STM32_UART_DMA_IsEnabled(huart->hdmarx)) {
      huart->hdmarx->State = HAL_DMA_STATE_READY;
      __HAL_UNLOCK(huart->hdmarx);
    }
  }

  STM32_UART_ClearRxFlags(huart);
  const err_t err = STM32_UART_StartRxDMA_Internal(self, true);

  const uint32_t lock2 = STM32_UART_Lock();
  self->rx_restarting_ = false;
  if (err != OK) {
    self->rx_restart_pending_ = true;
    self->last_error_ = err;
  }
  const bool need_schedule = (err != OK) || self->rx_restart_pending_;
  STM32_UART_Unlock(lock2);

  if (need_schedule) {
    STM32_UART_ScheduleRxRecovery(false);
  }
  return err;
}

//! 更新环形 RX 用户回调。
//! 不触碰 DMA 状态，只替换后续 RX 数据片段的处理入口。
void STM32UART_SetRxCallback(STM32UART_t* self,
                             STM32UART_RxCallback_t callback) {
  if (self == NULL) {
    return;
  }

  self->rx_callback_ = callback;
  LOG_DEBUG("UART", "接收回调%s", callback == NULL ? "已清除" : "已设置");
}

//! 获取环形 RX 最近一次错误码。
err_t STM32UART_GetLastError(const STM32UART_t* self) {
  if (self == NULL) {
    return PTR_NULL;
  }

  return self->last_error_;
}

//! 获取环形 RX 累计错误次数。
uint32_t STM32UART_GetRxErrorCount(const STM32UART_t* self) {
  if (self == NULL) {
    return 0U;
  }

  return self->rx_error_count_;
}

//! 将一段 RX 数据交给用户回调。
//! ISR 路径已经完成环形缓冲切片；这里仅做防御检查并调用 rx_callback_。
//! 用户回调可能运行在 HAL 回调上下文中，不应执行长时间阻塞操作。
void STM32UART_HandleRxData(STM32UART_t* self, uint8_t* data, size_t size) {
  if (self == NULL) {
    return;
  }

  ASSERT(self->rx_callback_ != NULL);
  if (self->rx_callback_ == NULL) {
    self->last_error_ = PTR_NULL;
    return;
  }

  ASSERT(data != NULL);
  if (data == NULL) {
    self->last_error_ = PTR_NULL;
    return;
  }

  ASSERT(size > 0U);
  if (size == 0U) {
    self->last_error_ = SIZE_ERR;
    return;
  }

  self->last_error_ = OK;
  self->rx_callback_(data, size);
}

//! 失效一段 RX 缓冲的 D-Cache 并递交给用户回调。
static inline void STM32_UART_DeliverRxSegment(STM32UART_t* uart, uint8_t* data,
                                               size_t size) {
  if (size > 0U) {
    STM32_UART_InvalidateDCacheByAddr(data, size);
    STM32UART_HandleRxData(uart, data, size);
  }
}

//! 环形 DMA RX 事件处理入口。
//! 使用 HAL 传入的写入位置（size），在临界区内原子计算并推进 last_rx_pos_，
//! 再于开中断状态下失效 D-Cache 并回调上层；环形缓冲回绕时会拆成尾、头两段。
//! 建议保持同串口 UART IRQ 与 RX DMA IRQ 同抢占优先级，以保证非重入回调按序执行。
static void STM32_UART_RX_ISR_Handler(UART_HandleTypeDef* uart_handle,
                                      uint16_t size) {
  ASSERT(uart_handle != NULL);
  if (uart_handle == NULL) {
    return;
  }

  const BSP_UART_t id = BSP_UART_get_id(uart_handle->Instance);
  ASSERT(BSP_UART_is_valid_id(id));
  if (!BSP_UART_is_valid_id(id)) {
    return;
  }

  uint8_t* seg1_ptr = NULL;
  size_t seg1_len = 0U;
  uint8_t* seg2_ptr = NULL;
  size_t seg2_len = 0U;

  const uint32_t primask = STM32_UART_Lock();
  STM32UART_t* uart = stm32_uart_map[id];
  ASSERT(uart != NULL);
  if ((uart == NULL) || (uart->uart_handle_ != uart_handle) ||
      uart->rx_restarting_) {
    STM32_UART_Unlock(primask);
    return;
  }

  uint8_t* rx_buf = (uint8_t*)uart->dma_buff_rx_.addr_;
  const size_t dma_size = uart->dma_buff_rx_.size_;
  ASSERT((rx_buf != NULL) && (dma_size > 0U));
  if ((rx_buf == NULL) || (dma_size == 0U)) {
    uart->last_error_ = (rx_buf == NULL) ? PTR_NULL : SIZE_ERR;
    STM32_UART_Unlock(primask);
    return;
  }

  const size_t curr_pos = (size_t)size;
  ASSERT(curr_pos <= dma_size);
  if (curr_pos > dma_size) {
    uart->last_error_ = OUT_OF_RANGE;
    STM32_UART_Unlock(primask);
    return;
  }

  size_t last_pos = uart->last_rx_pos_;
  ASSERT(last_pos <= dma_size);
  if (last_pos > dma_size) {
    uart->last_error_ = OUT_OF_RANGE;
    uart->last_rx_pos_ = 0U;
    last_pos = 0U;
  }

  if (curr_pos == dma_size) {
#if defined(HAL_UART_RXEVENT_IDLE)
    /* 启动/重启后 0 字节收到即触发 IDLE 时，HAL 会因 NDTR==RxXferSize 传入
     * dma_size；此时 last_pos==0 并非真收到整块数据，必须丢弃避免吐出脏缓冲。 */
    const bool is_spurious_idle =
        (last_pos == 0U) &&
        (HAL_UARTEx_GetRxEventType(uart_handle) == HAL_UART_RXEVENT_IDLE);
    if (!is_spurious_idle && (last_pos < dma_size)) {
      seg1_ptr = rx_buf + last_pos;
      seg1_len = dma_size - last_pos;
      uart->last_rx_pos_ = dma_size;
    }
#else
    if (last_pos < dma_size) {
      seg1_ptr = rx_buf + last_pos;
      seg1_len = dma_size - last_pos;
      uart->last_rx_pos_ = dma_size;
    }
#endif
  } else {
    /* TC 后的首次事件从 0 偏移重新开始计算。 */
    if (last_pos == dma_size) {
      last_pos = 0U;
    }
    if (curr_pos != last_pos) {
      if (curr_pos > last_pos) {
        seg1_ptr = rx_buf + last_pos;
        seg1_len = curr_pos - last_pos;
      } else {
        seg1_ptr = rx_buf + last_pos;
        seg1_len = dma_size - last_pos;
        seg2_ptr = rx_buf;
        seg2_len = curr_pos;
      }
      uart->last_rx_pos_ = curr_pos;
    }
  }
  STM32_UART_Unlock(primask);

  if (seg1_len > 0U) {
    STM32_UART_DeliverRxSegment(uart, seg1_ptr, seg1_len);
  }
  if (seg2_len > 0U) {
    STM32_UART_DeliverRxSegment(uart, seg2_ptr, seg2_len);
  }
}

// ==================== 软件双缓冲 DMA TX ====================

//! 初始化软件双缓冲 DMA TX 控制块。
//! 两块软件缓冲轮流作为 DMA 源，允许 DMA 忙时提前填充下一块 pending 数据。
//! 先完成全部参数与忙状态校验，再写入控制块，避免失败破坏在线对象。
err_t STM32UARTFrameTx_Init(STM32UARTFrameTx_t* self,
                            UART_HandleTypeDef* uart_handle,
                            BSP_UART_RawData_t dma_buff_0,
                            BSP_UART_RawData_t dma_buff_1,
                            STM32UART_TxCompleteCallback_t callback) {
  if (self == NULL) {
    LOG_ERROR("UART", "软件双缓冲发送初始化失败：对象为空");
    return PTR_NULL;
  }

  ASSERT(uart_handle != NULL);
  if (uart_handle == NULL) {
    self->last_error_ = PTR_NULL;
    LOG_ERROR("UART", "发送初始化失败：HAL句柄为空");
    return self->last_error_;
  }

  const BSP_UART_t id = BSP_UART_get_id(uart_handle->Instance);
  ASSERT(BSP_UART_is_valid_id(id));
  if (!BSP_UART_is_valid_id(id)) {
    self->last_error_ = NOT_FOUND;
    LOG_ERROR("UART", "发送初始化失败：不支持的UART外设");
    return self->last_error_;
  }

  if ((stm32_uart_frame_tx_map[id] == self) &&
      (self->tx_busy_ || self->tx_filling_ || (self->pending_size_ != 0U))) {
    self->last_error_ = BUSY;
    LOG_WARN("UART", "拒绝发送初始化：串口逻辑编号=%u 正忙", (unsigned)id);
    return self->last_error_;
  }

  ASSERT((dma_buff_0.addr_ != NULL) && (dma_buff_1.addr_ != NULL));
  if ((dma_buff_0.addr_ == NULL) || (dma_buff_1.addr_ == NULL)) {
    self->last_error_ = PTR_NULL;
    return self->last_error_;
  }

  ASSERT(STM32_UART_TX_ValidBuffers(dma_buff_0, dma_buff_1));
  if (!STM32_UART_TX_ValidBuffers(dma_buff_0, dma_buff_1)) {
    self->last_error_ = SIZE_ERR;
    LOG_ERROR("UART", "发送初始化失败：DMA缓冲区无效");
    return self->last_error_;
  }

  ASSERT((stm32_uart_frame_tx_map[id] == NULL) ||
         (stm32_uart_frame_tx_map[id] == self));
  if ((stm32_uart_frame_tx_map[id] != NULL) &&
      (stm32_uart_frame_tx_map[id] != self)) {
    self->last_error_ = BUSY;
    LOG_WARN("UART", "拒绝发送初始化：串口逻辑编号=%u 已被其他对象注册",
             (unsigned)id);
    return self->last_error_;
  }

  BSP_UART_RawData_t selected_buf0 = dma_buff_0;
  BSP_UART_RawData_t selected_buf1 = dma_buff_1;
  bool used_fallback = false;
  if (!STM32_UART_IsTxBufsValid(uart_handle->hdmatx, selected_buf0,
                                selected_buf1)) {
#if BSP_UART_DMA_FALLBACK_ENABLE
    if (!STM32_UART_DMA_IsBDMA(uart_handle->hdmatx) &&
        (selected_buf0.size_ <= sizeof(stm32_uart_tx_fallback_buf[0][0]))) {
      const BSP_UART_RawData_t fb0 = {stm32_uart_tx_fallback_buf[id][0],
                                      selected_buf0.size_};
      const BSP_UART_RawData_t fb1 = {stm32_uart_tx_fallback_buf[id][1],
                                      selected_buf1.size_};
      if (!STM32_UART_IsTxBufsValid(uart_handle->hdmatx, fb0, fb1)) {
        self->last_error_ = ARG_ERR;
        LOG_ERROR("UART",
                  "发送初始化失败：.axi_ram回退缓冲不可被DMA访问，请检查链接脚本");
        return self->last_error_;
      }
      selected_buf0 = fb0;
      selected_buf1 = fb1;
      used_fallback = true;
    } else {
      self->last_error_ = ARG_ERR;
      LOG_ERROR("UART", "发送初始化失败：DMA缓冲区地址或Cache对齐无效");
      return self->last_error_;
    }
#else
    self->last_error_ = ARG_ERR;
    LOG_ERROR("UART", "发送初始化失败：DMA缓冲区地址或Cache对齐无效");
    return self->last_error_;
#endif
  }

  const uint32_t primask = STM32_UART_Lock();
  self->id_ = id;
  self->dma_buff_0_ = selected_buf0;
  self->dma_buff_1_ = selected_buf1;
  self->uart_handle_ = uart_handle;
  self->tx_callback_ = callback;
  self->active_buf_ = 0U;
  self->pending_size_ = 0U;
  self->tx_busy_ = false;
  self->tx_filling_ = false;
  self->dma_ready_ = false;
  stm32_uart_frame_tx_map[id] = self;
  self->last_error_ = OK;
  STM32_UART_Unlock(primask);

  if (used_fallback) {
    LOG_WARN("UART",
             "串口逻辑编号=%u 的TX缓冲不满足DMA/Cache要求，已切换至.axi_ram"
             "回退缓冲(%u字节)",
             (unsigned)id, (unsigned)selected_buf0.size_);
  }
  LOG_DEBUG("UART", "软件双缓冲发送初始化完成 串口逻辑编号=%u 缓冲区=%u字节",
            (unsigned)id, (unsigned)selected_buf0.size_);
  return OK;
}

//! 配置软件双缓冲 TX 的 DMA 通道。
//! TX DMA 使用 DMA_NORMAL，每次 Flush 只发送当前 active buffer 的 pending 数据。
err_t STM32UARTFrameTx_SetTxDMA(STM32UARTFrameTx_t* self) {
  if (self == NULL) {
    LOG_ERROR("UART", "发送DMA配置失败：对象为空");
    return PTR_NULL;
  }

  ASSERT(self->uart_handle_ != NULL);
  if (self->uart_handle_ == NULL) {
    self->last_error_ = PTR_NULL;
    return self->last_error_;
  }

  if ((self->uart_handle_->Init.Mode & UART_MODE_TX) != UART_MODE_TX) {
    self->last_error_ = NOT_SUPPORT;
    return self->last_error_;
  }

  ASSERT(self->uart_handle_->hdmatx != NULL);
  if (self->uart_handle_->hdmatx == NULL) {
    self->last_error_ = PTR_NULL;
    return self->last_error_;
  }

  if (!STM32_UART_IsTxBufsValid(self->uart_handle_->hdmatx, self->dma_buff_0_,
                                self->dma_buff_1_)) {
    self->last_error_ = ARG_ERR;
    LOG_ERROR("UART", "发送DMA配置失败：缓冲区地址或Cache对齐无效");
    return self->last_error_;
  }

  if (self->tx_busy_ || self->tx_filling_ || (self->pending_size_ != 0U) ||
      (self->uart_handle_->gState != HAL_UART_STATE_READY) ||
      (self->uart_handle_->hdmatx->State != HAL_DMA_STATE_READY)) {
    self->last_error_ = BUSY;
    return self->last_error_;
  }

  self->dma_ready_ = false;
  self->uart_handle_->hdmatx->Init.Mode = DMA_NORMAL;
  const HAL_StatusTypeDef dma_status = HAL_DMA_Init(self->uart_handle_->hdmatx);
  VERIFY(dma_status == HAL_OK);
  if (dma_status != HAL_OK) {
    self->last_error_ = INIT_ERR;
    LOG_ERROR("UART", "发送DMA初始化失败 HAL状态=%d", (int)dma_status);
    return self->last_error_;
  }

  const uint32_t primask = STM32_UART_Lock();
  self->active_buf_ = 0U;
  self->pending_size_ = 0U;
  self->tx_busy_ = false;
  self->tx_filling_ = false;
  self->dma_ready_ = true;
  self->last_error_ = OK;
  STM32_UART_Unlock(primask);

  LOG_DEBUG("UART", "发送DMA就绪 串口逻辑编号=%u", (unsigned)self->id_);
  return OK;
}

//! 写入一帧 TX 数据。
//! DMA 空闲时写入 active buffer 并立即启动发送；DMA
//! 忙时写入另一块缓冲等待完成回调续发。通过 tx_filling_ 将 memcpy 与
//! CleanDCache 移出全局关中断区间，降低高优先级中断延迟。
err_t STM32UARTFrameTx_Write(STM32UARTFrameTx_t* self, const uint8_t* data,
                             size_t size) {
  if (self == NULL) {
    LOG_ERROR("UART", "发送写入失败：对象为空");
    return PTR_NULL;
  }

  ASSERT(data != NULL);
  if (data == NULL) {
    self->last_error_ = PTR_NULL;
    return self->last_error_;
  }

  ASSERT(size > 0U);
  if (size == 0U) {
    self->last_error_ = SIZE_ERR;
    return self->last_error_;
  }

  ASSERT(size <= self->dma_buff_0_.size_);
  if (size > self->dma_buff_0_.size_) {
    self->last_error_ = OUT_OF_RANGE;
    return self->last_error_;
  }

  const uint32_t primask = STM32_UART_Lock();
  if (!self->dma_ready_ || self->tx_filling_ || (self->pending_size_ != 0U)) {
    const err_t err = self->dma_ready_ ? BUSY : STATE_ERR;
    if (self->dma_ready_ && !self->tx_busy_ && !self->tx_filling_ &&
        (self->pending_size_ != 0U)) {
      // 上次 ISR 续发失败时先重试旧帧，本次新帧仍返回 BUSY，避免重复入队。
      (void)STM32UARTFrameTx_Flush(self);
    }
    self->last_error_ = err;
    STM32_UART_Unlock(primask);
    LOG_DEBUG("UART", "发送写入暂缓 串口逻辑编号=%u 长度=%u字节 错误码=%d",
              (unsigned)self->id_, (unsigned)size, (int)err);
    return err;
  }

  const uint8_t fill_buf =
      self->tx_busy_ ? (uint8_t)(1U - self->active_buf_) : self->active_buf_;
  void* buf_addr =
      (fill_buf == 0U) ? self->dma_buff_0_.addr_ : self->dma_buff_1_.addr_;
  self->tx_filling_ = true;
  STM32_UART_Unlock(primask);

  /* 在开中断状态下完成内存拷贝与 D-Cache 刷回，缩短关中断窗口。 */
  memcpy(buf_addr, data, size);
  STM32_UART_CleanDCacheByAddr(buf_addr, size);

  const uint32_t commit_lock = STM32_UART_Lock();
  self->tx_filling_ = false;
  err_t err = OK;
  if (!self->dma_ready_) {
    err = STATE_ERR;
  } else {
    self->pending_size_ = size;
    err = self->tx_busy_ ? OK : STM32UARTFrameTx_Flush(self);
    if (err != OK) {
      // 返回失败表示本次写入未被接受，调用方可以安全重试。
      self->pending_size_ = 0U;
    }
  }
  self->last_error_ = err;
  STM32_UART_Unlock(commit_lock);

  if (err == OK) {
    LOG_TRACE("UART", "发送已提交 串口逻辑编号=%u 长度=%u字节",
              (unsigned)self->id_, (unsigned)size);
  } else {
    LOG_WARN("UART", "发送失败 串口逻辑编号=%u 长度=%u字节 错误码=%d",
             (unsigned)self->id_, (unsigned)size, (int)err);
  }
  return err;
}

//! 提交 pending 数据到 HAL DMA 发送。
//! Flush 成功后 pending_size_ 清零，发送完成后由 HAL_UART_TxCpltCallback() 切换
//! active buffer。
err_t STM32UARTFrameTx_Flush(STM32UARTFrameTx_t* self) {
  if (self == NULL) {
    return PTR_NULL;
  }

  const uint32_t primask = STM32_UART_Lock();
  err_t err = OK;
  if (!self->dma_ready_) {
    err = STATE_ERR;
  } else if (self->tx_busy_) {
    err = BUSY;
  } else if (self->pending_size_ == 0U) {
    err = EMPTY;
  } else {
    void* buf_addr = (self->active_buf_ == 0U) ? self->dma_buff_0_.addr_
                                               : self->dma_buff_1_.addr_;
    STM32_UART_CleanDCacheByAddr(buf_addr, self->pending_size_);
    self->tx_busy_ = true;
    const HAL_StatusTypeDef tx_status = HAL_UART_Transmit_DMA(
        self->uart_handle_, (uint8_t*)buf_addr, (uint16_t)self->pending_size_);
    if (tx_status == HAL_OK) {
      self->pending_size_ = 0U;
    } else {
      self->tx_busy_ = false;
      err = (tx_status == HAL_BUSY) ? BUSY : FAILED;
    }
  }

  self->last_error_ = err;
  STM32_UART_Unlock(primask);
  return err;
}

//! 更新软件双缓冲 TX 完成回调。
//! 不影响正在进行的 DMA 发送，只改变后续完成事件通知对象。
void STM32UARTFrameTx_SetTxCompleteCallback(
    STM32UARTFrameTx_t* self, STM32UART_TxCompleteCallback_t callback) {
  if (self == NULL) {
    return;
  }

  self->tx_callback_ = callback;
}

//! 获取软件双缓冲 TX 最近一次错误码。
err_t STM32UARTFrameTx_GetLastError(const STM32UARTFrameTx_t* self) {
  if (self == NULL) {
    return PTR_NULL;
  }

  return self->last_error_;
}

//! 处理 TX DMA 完成事件。
//! 释放 busy 状态、切换 active buffer；如果另一块缓冲有 pending
//! 数据则立即续发。
void STM32UARTFrameTx_HandleTxComplete(STM32UARTFrameTx_t* self) {
  if (self == NULL) {
    return;
  }

  const uint32_t primask = STM32_UART_Lock();
  if (!self->tx_busy_) {
    STM32_UART_Unlock(primask);
    return;
  }

  self->tx_busy_ = false;
  self->active_buf_ = (uint8_t)(1U - self->active_buf_);

  if (self->pending_size_ > 0U) {
    (void)STM32UARTFrameTx_Flush(self);
  }
  STM32UART_TxCompleteCallback_t callback = self->tx_callback_;
  STM32_UART_Unlock(primask);

  if (callback != NULL) {
    callback();
  }
}

// ==================== HAL 回调分发 ====================

//! HAL Receive-To-Idle 事件回调。
//! size 是 HAL 在 IDLE/半传输/全传输事件采样到的 DMA 写入位置；
//! 直接使用它，避免回调执行期间 DMA 已继续写入导致位置漂移。
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t size) {
  if (huart == NULL) {
    return;
  }

  const BSP_UART_t id = BSP_UART_get_id(huart->Instance);
  if (!BSP_UART_is_valid_id(id)) {
    return;
  }

  if (stm32_uart_map[id] != NULL) {
    STM32_UART_RX_ISR_Handler(huart, size);
  }
}

//! HAL UART TC 完成回调，分发软件双缓冲 TX 完成事件。
//! 反查 TX 控制块并推进发送状态；未注册对象时静默返回。
void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart) {
  if (huart == NULL) {
    return;
  }

  const BSP_UART_t id = BSP_UART_get_id(huart->Instance);
  if (!BSP_UART_is_valid_id(id)) {
    return;
  }

  STM32UARTFrameTx_t* tx = stm32_uart_frame_tx_map[id];
  if (tx != NULL) {
    STM32UARTFrameTx_HandleTxComplete(tx);
  }
}

//! HAL UART 错误回调。
//! RX 错误会使 HAL 停止接收：突发限流内直接在 ISR 中非阻塞恢复环形接收，
//! 连续故障或 DMA 尚未停稳时记录错误并启动定时器在任务上下文中冷却重试，
//! 避免高频误码引发中断风暴，同时也不影响同串口 TX 传输。
//! TX 侧错误时仅在 TX DMA 已物理停止且 TCIE 未挂起时回收 tx_busy_。
void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
  if (huart == NULL) {
    return;
  }

  const BSP_UART_t id = BSP_UART_get_id(huart->Instance);
  if (!BSP_UART_is_valid_id(id)) {
    return;
  }

  STM32UART_t* rx = stm32_uart_map[id];
  bool need_schedule_rx = false;
  if ((rx != NULL) && (rx->uart_handle_ == huart)) {
    const uint32_t rx_lock = STM32_UART_Lock();
    if (rx->rx_enabled_) {
      if (rx->rx_restarting_) {
        rx->last_error_ = FAILED;
        rx->rx_restart_pending_ = true;
      } else {
        const bool rx_stopped =
            (huart->RxState == HAL_UART_STATE_READY) ||
            ((huart->Instance->CR3 & USART_CR3_DMAR) == 0U);
        if (rx_stopped) {
          rx->rx_error_count_++;
          const uint32_t now = HAL_GetTick();
          if ((now - rx->rx_err_window_tick_) >= BSP_UART_RX_ERR_WINDOW_MS) {
            rx->rx_err_window_tick_ = now;
            rx->rx_err_burst_count_ = 0U;
          }
          if (rx->rx_err_burst_count_ < UINT8_MAX) {
            rx->rx_err_burst_count_++;
          }

          const bool recovered =
              (rx->rx_err_burst_count_ <= BSP_UART_RX_ISR_BURST_LIMIT) &&
              STM32_UART_TryRestartRxInISR(rx);
          if (!recovered) {
            STM32_UART_ClearRxInterrupts(huart);
            rx->last_error_ = FAILED;
            rx->rx_restart_pending_ = true;
            need_schedule_rx = true;
          }
        }
      }
    }
    STM32_UART_Unlock(rx_lock);
  }
  if (need_schedule_rx) {
    STM32_UART_ScheduleRxRecovery(true);
  }

  STM32UARTFrameTx_t* tx = stm32_uart_frame_tx_map[id];
  if ((tx == NULL) || (huart->hdmatx == NULL)) {
    return;
  }

  // 仅当 HAL 已将 TX 状态回收为 READY 且 DMA 已停、TCIE 未挂起时才回收 tx_busy_：
  // DMA TC 刚完成但 DMA_TX_IRQ 尚未使能 TCIE 的窗口内 gState 仍为 BUSY_TX，
  // 不能因同串口 RX 误码误清正在正常完成的 TX 状态。
  const uint32_t tx_lock = STM32_UART_Lock();
  if (tx->tx_busy_ && (huart->gState == HAL_UART_STATE_READY) &&
      !STM32_UART_DMA_IsEnabled(huart->hdmatx) &&
      ((huart->Instance->CR1 & USART_CR1_TCIE) == 0U)) {
    tx->tx_busy_ = false;
    tx->active_buf_ = (uint8_t)(1U - tx->active_buf_);
    tx->last_error_ = FAILED;
    if (tx->pending_size_ > 0U) {
      (void)STM32UARTFrameTx_Flush(tx);
    }
  }
  STM32_UART_Unlock(tx_lock);
}
