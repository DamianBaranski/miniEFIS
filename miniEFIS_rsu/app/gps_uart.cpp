#include "gps_uart.h"

#include "sysclk.h"
#include "stm32f1xx.h"

namespace gps_uart {
namespace {

constexpr uint16_t RX_SIZE = 512;
constexpr uint16_t TX_SIZE = 256;

volatile uint8_t s_rx[RX_SIZE];
uint8_t s_tx[TX_SIZE];

} // namespace

void Uart::init()
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;

    // PA2 TX: AF push-pull 2 MHz (CNF 10, MODE 10). PA3 RX: input with
    // pull-up (CNF 10, MODE 00), so an unplugged receiver reads idle.
    GPIOA->CRL = (GPIOA->CRL & ~0x0000FF00u) | 0x00008A00u;
    GPIOA->BSRR = GPIO_BSRR_BS3;

    USART2->CR1 = 0;
    USART2->CR2 = 0;
    USART2->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;

    // RX: circular, lowest priority (the ADC's channel 1 is high).
    DMA1_Channel6->CCR = 0;
    DMA1_Channel6->CPAR = (uint32_t)&USART2->DR;
    DMA1_Channel6->CMAR = (uint32_t)s_rx;
    DMA1_Channel6->CNDTR = RX_SIZE;
    DMA1_Channel6->CCR = DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;
    m_tail = 0;

    DMA1_Channel7->CCR = 0;
    DMA1_Channel7->CPAR = (uint32_t)&USART2->DR;
}

void Uart::set_baud(uint32_t baud)
{
    // 16x oversampling: BRR is the clock / baud in 1/16ths, rounded.
    const uint32_t clock = sysclk::info().apb1_hz;
    USART2->CR1 = 0;
    USART2->BRR = (clock + baud / 2) / baud;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void Uart::write(const uint8_t *data, size_t length)
{
    if(length > TX_SIZE)
        length = TX_SIZE;
    DMA1_Channel7->CCR = 0;
    DMA1->IFCR = DMA_IFCR_CGIF7;
    for(size_t i = 0; i < length; i++)
        s_tx[i] = data[i];
    DMA1_Channel7->CMAR = (uint32_t)s_tx;
    DMA1_Channel7->CNDTR = (uint32_t)length;
    USART2->SR = ~USART_SR_TC;  // cleared by writing 0
    DMA1_Channel7->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;
}

bool Uart::tx_done()
{
    // Everything handed over and the last stop bit out.
    return DMA1_Channel7->CNDTR == 0 && (USART2->SR & USART_SR_TC);
}

bool Uart::read(uint8_t &byte)
{
    uint32_t head = RX_SIZE - DMA1_Channel6->CNDTR;
    if(head >= RX_SIZE)
        head = 0;
    if(m_tail == head)
        return false;
    byte = s_rx[m_tail];
    m_tail = (uint16_t)((m_tail + 1) % RX_SIZE);
    return true;
}

} // namespace gps_uart
