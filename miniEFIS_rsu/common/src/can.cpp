#include "can.h"

#include "board.h"
#include "sysclk.h"
#include "stm32f1xx.h"

namespace can {
namespace {

uint32_t s_rx_overruns = 0;
uint32_t s_tx_dropped = 0;

bool wait_for(volatile uint32_t &reg, uint32_t mask, uint32_t value, uint32_t timeout_ms)
{
    const uint32_t start = sysclk::cycles();
    const uint32_t limit = timeout_ms * sysclk::cycles_per_ms();
    while((reg & mask) != value)
        if(sysclk::cycles() - start > limit)
            return false;
    return true;
}

// Bit timing from the APB1 clock: the first time-quanta count that divides
// evenly, with the sample point at 87.5 % (16 tq) or 88.9 % (18 tq).
// 36 MHz: 4 x 18 tq. 32 MHz: 4 x 16 tq. 8 MHz: 1 x 16 tq.
uint32_t bit_timing(uint32_t apb1_hz)
{
    struct Option { uint8_t tq, bs1, bs2; };
    static const Option options[] = {{16, 13, 2}, {18, 15, 2}, {10, 7, 2}, {8, 6, 1}};
    for(const Option &o : options)
    {
        const uint32_t per_bit = board::CAN_BITRATE * o.tq;
        if(apb1_hz % per_bit == 0 && apb1_hz / per_bit <= 1024)
        {
            const uint32_t brp = apb1_hz / per_bit;
            const uint32_t sjw = o.bs2;
            return ((sjw - 1) << CAN_BTR_SJW_Pos) | ((uint32_t)(o.bs2 - 1) << CAN_BTR_TS2_Pos) |
                   ((uint32_t)(o.bs1 - 1) << CAN_BTR_TS1_Pos) | (brp - 1);
        }
    }
    return 0;  // no exact setting: init() fails
}

void configure_pins()
{
    RCC->APB2ENR |= RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN;
    if(board::CAN_REMAP_PB8_PB9)
    {
        AFIO->MAPR = (AFIO->MAPR & ~AFIO_MAPR_CAN_REMAP) | AFIO_MAPR_CAN_REMAP_REMAP2;
        // PB8 RX: input with pull-up (CNF 10, MODE 00). PB9 TX: AF push-pull 50 MHz (CNF 10, MODE 11).
        GPIOB->CRH = (GPIOB->CRH & ~0x000000FFu) | 0x000000B8u;
        GPIOB->ODR |= 1u << 8;
    }
    else
    {
        // PA11 RX: input with pull-up. PA12 TX: AF push-pull 50 MHz.
        GPIOA->CRH = (GPIOA->CRH & ~0x000FF000u) | 0x000B8000u;
        GPIOA->ODR |= 1u << 11;
    }
}

} // namespace

bool init(const uint16_t *accept_ids, uint8_t count)
{
    const uint32_t btr = bit_timing(sysclk::info().apb1_hz);
    if(btr == 0 || count > 28)
        return false;

    configure_pins();
    RCC->APB1ENR |= RCC_APB1ENR_CAN1EN;
    RCC->APB1RSTR |= RCC_APB1RSTR_CAN1RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_CAN1RST;

    CAN1->MCR &= ~CAN_MCR_SLEEP;
    CAN1->MCR |= CAN_MCR_INRQ;
    if(!wait_for(CAN1->MSR, CAN_MSR_INAK, CAN_MSR_INAK, 10))
        return false;

    // Automatic bus-off recovery, transmit in request order, retransmit
    // until acknowledged (NART clear).
    CAN1->MCR |= CAN_MCR_ABOM | CAN_MCR_TXFP;
    CAN1->MCR &= ~(CAN_MCR_NART | CAN_MCR_TTCM | CAN_MCR_AWUM | CAN_MCR_RFLM);
    CAN1->BTR = btr;

    // Filters: 16-bit list mode, four IDs per bank, all to FIFO 0. Each
    // entry is STDID[15:5] RTR[4] IDE[3]: standard data frames only.
    CAN1->FMR |= CAN_FMR_FINIT;
    CAN1->FA1R = 0;
    CAN1->FM1R = 0;
    CAN1->FS1R = 0;
    CAN1->FFA1R = 0;
    const uint8_t banks = count == 0 ? 0 : (uint8_t)((count + 3) / 4);
    for(uint8_t bank = 0; bank < banks; bank++)
    {
        uint16_t entries[4];
        for(uint8_t i = 0; i < 4; i++)
        {
            const uint8_t n = (uint8_t)(bank * 4 + i);
            // Pad a partly used bank by repeating its first ID.
            entries[i] = (uint16_t)((accept_ids[n < count ? n : bank * 4] & 0x7FF) << 5);
        }
        CAN1->sFilterRegister[bank].FR1 = entries[0] | ((uint32_t)entries[1] << 16);
        CAN1->sFilterRegister[bank].FR2 = entries[2] | ((uint32_t)entries[3] << 16);
        CAN1->FM1R |= 1u << bank;
        CAN1->FA1R |= 1u << bank;
    }
    CAN1->FMR &= ~CAN_FMR_FINIT;

    CAN1->MCR &= ~CAN_MCR_INRQ;
    // Leaving init mode needs 11 recessive bits on RX. If the bus is not
    // there the hardware keeps waiting, and the node joins when it appears.
    return wait_for(CAN1->MSR, CAN_MSR_INAK, 0, 10);
}

void deinit()
{
    RCC->APB1RSTR |= RCC_APB1RSTR_CAN1RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_CAN1RST;
    RCC->APB1ENR &= ~RCC_APB1ENR_CAN1EN;
    if(board::CAN_REMAP_PB8_PB9)
    {
        GPIOB->CRH = (GPIOB->CRH & ~0x000000FFu) | 0x00000044u;  // floating inputs, reset state
        AFIO->MAPR &= ~AFIO_MAPR_CAN_REMAP;
    }
    else
    {
        GPIOA->CRH = (GPIOA->CRH & ~0x000FF000u) | 0x00044000u;
    }
}

bool send(uint32_t id, const uint8_t *data, uint8_t len)
{
    if(len > 8)
        return false;
    const uint32_t tsr = CAN1->TSR;
    uint32_t box;
    if(tsr & CAN_TSR_TME0)
        box = 0;
    else if(tsr & CAN_TSR_TME1)
        box = 1;
    else if(tsr & CAN_TSR_TME2)
        box = 2;
    else
    {
        s_tx_dropped++;
        return false;
    }

    uint8_t bytes[8] = {0};
    for(uint8_t i = 0; i < len; i++)
        bytes[i] = data[i];

    CAN_TxMailBox_TypeDef &mb = CAN1->sTxMailBox[box];
    mb.TIR = (id & 0x7FF) << CAN_TI0R_STID_Pos;
    mb.TDTR = len;
    mb.TDLR = bytes[0] | (bytes[1] << 8) | (bytes[2] << 16) | ((uint32_t)bytes[3] << 24);
    mb.TDHR = bytes[4] | (bytes[5] << 8) | (bytes[6] << 16) | ((uint32_t)bytes[7] << 24);
    mb.TIR |= CAN_TI0R_TXRQ;
    return true;
}

bool receive(Frame &frame)
{
    if(CAN1->RF0R & CAN_RF0R_FOVR0)
    {
        s_rx_overruns++;
        CAN1->RF0R = CAN_RF0R_FOVR0;
    }
    if((CAN1->RF0R & CAN_RF0R_FMP0) == 0)
        return false;

    const CAN_FIFOMailBox_TypeDef &mb = CAN1->sFIFOMailBox[0];
    frame.id = (mb.RIR >> CAN_RI0R_STID_Pos) & 0x7FF;
    frame.len = (uint8_t)(mb.RDTR & CAN_RDT0R_DLC);
    if(frame.len > 8)
        frame.len = 8;
    const uint32_t lo = mb.RDLR, hi = mb.RDHR;
    for(uint8_t i = 0; i < 4; i++)
    {
        frame.data[i] = (uint8_t)(lo >> (8 * i));
        frame.data[4 + i] = (uint8_t)(hi >> (8 * i));
    }
    CAN1->RF0R = CAN_RF0R_RFOM0;
    return true;
}

bool tx_idle()
{
    const uint32_t all = CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2;
    return (CAN1->TSR & all) == all;
}

bool tx_mailbox_free()
{
    return CAN1->TSR & (CAN_TSR_TME0 | CAN_TSR_TME1 | CAN_TSR_TME2);
}

Status status()
{
    const uint32_t esr = CAN1->ESR;
    Status s;
    s.bus_off = esr & CAN_ESR_BOFF;
    s.error_passive = esr & CAN_ESR_EPVF;
    s.tx_errors = (uint8_t)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos);
    s.rx_errors = (uint8_t)((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos);
    s.rx_overruns = s_rx_overruns;
    s.tx_dropped = s_tx_dropped;
    return s;
}

} // namespace can
