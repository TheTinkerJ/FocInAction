/**
 * serial2_reg.h — 寄存器版 USART2 输出 + RXNE 中断接收
 *
 * 背景:
 *   stm32duino 2.9.0 的 HardwareSerial 配 USART2 后无输出(原因不明)。
 *   改用直接操作 USART2 寄存器。TX 用轮询(等 TXE),RX 用中断(环形缓冲)。
 *
 *   PA2=TX, PA3=RX,接 CH340。APB1=36MHz,BRR=0x138 对应 115200 8N1。
 *
 * 为什么用 RXNE 中断而不是轮询:
 *   SimpleFOC 的 loopFOC() 一次耗时几十到上百 μs,而 115200 波特下字节间隔
 *   只有 87μs。如果用轮询,多字节命令(如 "m V\n")会在 loopFOC 期间丢字节。
 *   RXNE 中断保证每个字节都能被及时收进环形缓冲。
 */
#pragma once
#include <Arduino.h>
#include "stm32f1xx.h"

// 环形缓冲大小(命令最长 ~32 字节,128 够用)
constexpr int UART2_RX_BUF = 128;

// 前向声明(供 isrStatic 引用)
class Usart2RegClass;
extern Usart2RegClass Serial2Reg;

class Usart2RegClass : public Stream {
 public:
  void begin(unsigned long baud = 115200) {
    (void)baud;  // 波特率写死 115200(BRR=0x138 @ 36MHz APB1)
    // 开 GPIOA + AFIO + USART2 时钟
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    // PA2 (TX) = AF 推挽输出 50MHz (CRL bit[11:8]=0xB)
    GPIOA->CRL = (GPIOA->CRL & ~(0xFU << 8))  | (0xBU << 8);
    // PA3 (RX) = 浮空输入 (CRL bit[15:12]=0x4)
    GPIOA->CRL = (GPIOA->CRL & ~(0xFU << 12)) | (0x4U << 12);

    // 把中断向量表复制到 RAM 开头,然后 VTOR 指向 RAM
    // (STM32F1 默认向量表在 Flash,无法改;复制到 RAM 后 NVIC_SetVector 能工作)
    extern uint32_t g_pfnVectors[];     // 启动文件里的向量表起始
    constexpr uint32_t VEC_SIZE = 256;  // F1 medium-density 有 ~60 个向量,256*4=1KB 够
    static uint32_t ram_vectors[VEC_SIZE] __attribute__((aligned(512)));
    for (int i = 0; i < VEC_SIZE; i++) {
      ram_vectors[i] = g_pfnVectors[i];
    }
    SCB->VTOR = (uint32_t)ram_vectors;
    __DSB();

    // USART2: 115200 8N1, 开 RXNE 中断
    USART2->BRR = 0x138;
    USART2->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    // 重定向 USART2 中断向量(IRQ 38 → 向量表偏移 38*4+16 = 0x9C)
    NVIC_SetVector(USART2_IRQn, (uint32_t)&Usart2RegClass::isrStatic);
    NVIC_SetPriority(USART2_IRQn, 0);
    NVIC_EnableIRQ(USART2_IRQn);
  }

  // 静态 IRQ 入口
  static void isrStatic() {
    Serial2Reg.isr();
  }

  // Print 接口 — 发送一个字节(轮询 TXE)
  virtual size_t write(uint8_t c) override {
    while (!(USART2->SR & USART_SR_TXE)) ;
    USART2->DR = c;
    return 1;
  }
  // 批量发送(减少 per-byte 开销)
  virtual size_t write(const uint8_t *buffer, size_t size) override {
    for (size_t i = 0; i < size; i++) {
      while (!(USART2->SR & USART_SR_TXE)) ;
      USART2->DR = buffer[i];
    }
    return size;
  }

  // Stream 接口 — 从环形缓冲读(中断填充)
  int available() override {
    return rx_head != rx_tail;
  }
  int read() override {
    if (rx_head == rx_tail) return -1;
    uint8_t c = rx_buf[rx_tail];
    rx_tail = (rx_tail + 1) % UART2_RX_BUF;
    return c;
  }
  int peek() override {
    if (rx_head == rx_tail) return -1;
    return rx_buf[rx_tail];
  }

  void end() {
    USART2->CR1 = 0;
    NVIC_DisableIRQ(USART2_IRQn);
    RCC->APB1ENR &= ~RCC_APB1ENR_USART2EN;
  }

  int availableForWrite() { return 1; }
  void flush() override {
    while (!(USART2->SR & USART_SR_TC)) ;
  }

  // ISR 调用:把 DR 字节塞进环形缓冲
  void isr() {
    if (USART2->SR & USART_SR_RXNE) {
      uint8_t c = USART2->DR;  // 读 DR 自动清 RXNE
      int next = (rx_head + 1) % UART2_RX_BUF;
      if (next != rx_tail) {  // 缓冲没满才存(满了丢弃,防溢出覆盖)
        rx_buf[rx_head] = c;
        rx_head = next;
      }
    }
    // ORE (overrun) 清理:读 SR 再读 DR
    if (USART2->SR & USART_SR_ORE) {
      (void)USART2->DR;
    }
  }

 private:
  volatile uint8_t  rx_buf[UART2_RX_BUF];
  volatile uint16_t rx_head = 0;
  volatile uint16_t rx_tail = 0;
};

// 全局单例
extern Usart2RegClass Serial2Reg;
