#include "adc.h"

#include "board.h"
#include "sysclk.h"
#include "stm32f1xx.h"

namespace adc {
namespace {

constexpr uint32_t CHANNELS = 3;  // order: sensor, supply, vrefint
constexpr uint32_t SETS = 64;     // half the ring is 32 sets, about 2 ms

volatile uint16_t s_ring[SETS * CHANNELS];
volatile Sums s_sums;

void add_half(uint32_t first_set)
{
    uint32_t sensor = 0, supply = 0, vrefint = 0;
    for(uint32_t i = first_set; i < first_set + SETS / 2; i++)
    {
        sensor += s_ring[i * CHANNELS + 0];
        supply += s_ring[i * CHANNELS + 1];
        vrefint += s_ring[i * CHANNELS + 2];
    }
    s_sums.sensor += sensor;
    s_sums.supply += supply;
    s_sums.vrefint += vrefint;
    s_sums.count += SETS / 2;
}

void set_sample_time(uint8_t channel, uint32_t code)
{
    if(channel < 10)
        ADC1->SMPR2 |= code << (3 * channel);
    else
        ADC1->SMPR1 |= code << (3 * (channel - 10));
}

} // namespace

void init()
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_ADC1EN;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;

    // PA0, PA1 analog (CNF 00, MODE 00).
    GPIOA->CRL &= ~0x000000FFu;

    // 239.5 cycles per sample on every channel: VREFINT needs 17.1 us,
    // and the long sample keeps the divider's impedance out of the result.
    // At 12 MHz a set of three takes 63 us.
    ADC1->SMPR1 = 0;
    ADC1->SMPR2 = 0;
    set_sample_time(board::ADC_CH_SENSOR, 7);
    set_sample_time(board::ADC_CH_SUPPLY, 7);
    set_sample_time(board::ADC_CH_VREFINT, 7);
    ADC1->SQR1 = (CHANNELS - 1) << ADC_SQR1_L_Pos;
    ADC1->SQR3 = board::ADC_CH_SENSOR | (board::ADC_CH_SUPPLY << 5) | (board::ADC_CH_VREFINT << 10);
    ADC1->CR1 = ADC_CR1_SCAN;

    DMA1_Channel1->CCR = 0;
    DMA1_Channel1->CPAR = (uint32_t)&ADC1->DR;
    DMA1_Channel1->CMAR = (uint32_t)s_ring;
    DMA1_Channel1->CNDTR = SETS * CHANNELS;
    DMA1_Channel1->CCR = DMA_CCR_PL_1 | DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_0 | DMA_CCR_MINC |
                         DMA_CCR_CIRC | DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_EN;
    NVIC_SetPriority(DMA1_Channel1_IRQn, 2);
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    // Power up, let it settle, calibrate.
    ADC1->CR2 = ADC_CR2_ADON | ADC_CR2_TSVREFE;
    sysclk::delay_ms(1);
    ADC1->CR2 |= ADC_CR2_RSTCAL;
    while(ADC1->CR2 & ADC_CR2_RSTCAL)
    {
    }
    ADC1->CR2 |= ADC_CR2_CAL;
    while(ADC1->CR2 & ADC_CR2_CAL)
    {
    }

    // Continuous, DMA, software trigger.
    ADC1->CR2 |= ADC_CR2_CONT | ADC_CR2_DMA | ADC_CR2_EXTSEL | ADC_CR2_EXTTRIG;
    ADC1->CR2 |= ADC_CR2_SWSTART;
}

Sums take()
{
    __disable_irq();
    Sums s{s_sums.sensor, s_sums.supply, s_sums.vrefint, s_sums.count};
    s_sums.sensor = 0;
    s_sums.supply = 0;
    s_sums.vrefint = 0;
    s_sums.count = 0;
    __enable_irq();
    return s;
}

} // namespace adc

extern "C" void DMA1_Channel1_IRQHandler()
{
    const uint32_t isr = DMA1->ISR;
    if(isr & DMA_ISR_HTIF1)
    {
        DMA1->IFCR = DMA_IFCR_CHTIF1;
        adc::add_half(0);
    }
    if(isr & DMA_ISR_TCIF1)
    {
        DMA1->IFCR = DMA_IFCR_CTCIF1;
        adc::add_half(adc::SETS / 2);
    }
    DMA1->IFCR = DMA_IFCR_CGIF1;
}
