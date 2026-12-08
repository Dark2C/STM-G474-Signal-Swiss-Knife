/* STM-G474 Signal Swiss Knife 1.0: independent capture and DAC output. */
#include "stm32g4xx_hal.h"
#include "stm32g4xx_ll_adc.h"
#include "logic_usb.h"
#include "pack.h"
#include "rle.h"
#include "adc_for.h"
#include "output.h"
#include <stdint.h>
#include <stddef.h>
#define TIMER_HZ 170000000u
#define MIN_DIVIDER 10u /* 17 MS/s, signal-dependent streaming */
#define MAX_DIVIDER 17000u
#define TIM2_UP_REQUEST 60u /* RM0440 / STM32CubeG4 request mapping */
#if defined(DMA_REQUEST_TIM2_UP) && DMA_REQUEST_TIM2_UP != TIM2_UP_REQUEST
#error Unexpected TIM2_UP mapping
#endif
#define ANALOG_MIN_DIVIDER 85u /* 2 MS/s experimental */
#define RAW_HALF 16384u
#define RAW_BYTES (2u*RAW_HALF)
#define PAYLOAD (RAW_HALF/8u)
#define HEADER 20u
#define SLOTS 16u
/* Batch at most this many frames; never wait for a batch to fill. */
#ifndef USB_TX_BATCH_MAX
#define USB_TX_BATCH_MAX 4u
#endif
#define FRAME_START 1u
#define FRAME_DATA 2u
#define FRAME_END 3u
#define FRAME_REJECT 4u
#define FRAME_INFO 5u
#define FRAME_DATA_RLE 6u
#define FRAME_DATA_FOR 7u
/* Require at least 25% payload savings before using compressed slots. */
#define RLE_CAP (PAYLOAD * 3u / 4u)
#define ANALOG_FLAG 0x80000000u
#define DIGITAL 0u
#define ANALOG 1u
#ifndef USER_ACTIVE_HIGH
#define USER_ACTIVE_HIGH 1
#endif
enum { END_OK=0, END_DMA=1, END_RAW_OVERRUN=2, END_USB_QUEUE=3,
       END_DMA_TIMEOUT=4, END_COMMAND=5, END_USB_ERROR=6, END_RESERVED=7, END_ADC_OVERRUN=8, END_ADC_START=9, END_ADC_FORMAT=10 };
enum { IDLE, RUNNING, DRAINING };
_Static_assert(RAW_BYTES <= 65535u && RAW_HALF % 8u == 0, "DMA size");
_Static_assert((SLOTS & (SLOTS-1u)) == 0, "queue power of two");
/* Acquisition and streamed DAC are interlocked, so reuse the DMA SRAM. */
static union { volatile uint32_t adc_gpio[RAW_BYTES/4u]; volatile uint16_t dac[OUT_STREAM_CAP]; } raw_storage __attribute__((aligned(4)));
#define raw (raw_storage.adc_gpio)
_Static_assert(OUT_STREAM_CAP*2u==RAW_BYTES,"shared DMA buffer size");
struct frame { uint8_t b[HEADER+PAYLOAD]; };
_Static_assert((HEADER+PAYLOAD)%4u == 0u && HEADER%4u == 0u, "aligned queue");
_Static_assert(sizeof(struct frame) == HEADER+PAYLOAD, "packed queue stride");
_Static_assert(USB_TX_BATCH_MAX >= 1u && USB_TX_BATCH_MAX <= SLOTS &&
               USB_TX_BATCH_MAX * sizeof(struct frame) <= UINT16_MAX, "CDC batch size");
static struct frame queue[SLOTS] __attribute__((aligned(4)));
_Static_assert(FOR_SAMPLES * 2u == PAYLOAD && FOR_CAP <= PAYLOAD, "FOR size");
static uint8_t rle_scratch[RLE_CAP > FOR_CAP ? RLE_CAP : FOR_CAP] __attribute__((aligned(4)));
/* A separate staging buffer for variable-size frames. Its lifetime is the
 * same as tx_slots: do not write it while CDC owns the transfer. */
#define COMPRESSED_FRAME_MAX (HEADER + (RLE_CAP > FOR_CAP ? RLE_CAP : FOR_CAP))
_Static_assert(USB_TX_BATCH_MAX * COMPRESSED_FRAME_MAX <= UINT16_MAX, "compressed CDC batch size");
static uint8_t tx_compact[USB_TX_BATCH_MAX * COMPRESSED_FRAME_MAX] __attribute__((aligned(4)));
static uint32_t head, tail, consumed, sequence, divider, last_block_tick, tx_tick;
static uint32_t session_generation;
static volatile uint32_t produced, fault;
static volatile uint8_t dma_running;
/* Number of queue slots owned by the one in-flight CDC transfer. */
static uint8_t tx_slots, mode, end_queued;
static uint32_t end_reason;
static uint8_t selected;
static volatile uint8_t acquisition;
static uint32_t raw_half = RAW_HALF;
static ADC_HandleTypeDef adc;
static uint8_t button_last, button_stable;
static uint32_t button_tick;
static uint32_t stream_arg(void) { return divider | (acquisition ? ANALOG_FLAG : 0u); }
static uint32_t cmd_n, cmd_size, last_command;
static uint8_t cmd_buf[HEADER+12u+FOR_CAP];
static uint8_t led_error;
void Error_Handler(void);
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) != HAL_OK)
        Error_Handler();
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.OscillatorType |= RCC_OSCILLATORTYPE_HSI48;
    osc.HSI48State = RCC_HSI48_ON;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSI;
    osc.PLL.PLLM = RCC_PLLM_DIV4;
    osc.PLL.PLLN = 85;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = RCC_PLLQ_DIV2;
    osc.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
    clk.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) Error_Handler();
}

/* HAL config/calibration, then direct register start/stop with our DMA IRQ. */
static void adc_init(void)
{
    GPIOC->MODER |= 3u; GPIOC->PUPDR &= ~3u;
    __HAL_RCC_ADC12_CLK_ENABLE();
    adc.Instance = ADC1;
    adc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    adc.Init.Resolution = ADC_RESOLUTION_12B;
    adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc.Init.ScanConvMode = ADC_SCAN_DISABLE;
    adc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    adc.Init.NbrOfConversion = 1;
    adc.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T2_TRGO;
    adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    adc.Init.DMAContinuousRequests = ENABLE;
    adc.Init.Overrun = ADC_OVR_DATA_PRESERVED;
    adc.Init.OversamplingMode = DISABLE;
    if (HAL_ADC_Init(&adc) != HAL_OK) Error_Handler();
    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel = ADC_CHANNEL_6;
    ch.Rank = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_24CYCLES_5;
    ch.SingleDiff = ADC_SINGLE_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    if (HAL_ADC_ConfigChannel(&adc,&ch) != HAL_OK) Error_Handler();
    if (HAL_ADCEx_Calibration_Start(&adc,ADC_SINGLE_ENDED) != HAL_OK) Error_Handler();
    /* Allow the post-calibration delay before enabling the ADC. */
    HAL_Delay(1);
}
static void select_input(void)
{
    GPIOC->PUPDR &= ~3u;
    GPIOC->MODER = (GPIOC->MODER & ~3u) | (selected ? 3u : 0u);

}
static uint8_t button_read(void)
{
    return ((GPIOC->IDR >> 13) & 1u) == USER_ACTIVE_HIGH;
}
static void hardware_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE(); __HAL_RCC_DMA1_CLK_ENABLE();
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    /* B1 PC13, LD2 PA5; board has external button bias. */
    GPIOC->MODER &= ~(3u<<26); GPIOC->PUPDR &= ~(3u<<26);
    GPIOA->MODER = (GPIOA->MODER & ~(3u<<10)) | (1u<<10);
    GPIOA->OTYPER &= ~(1u<<5); GPIOA->PUPDR &= ~(3u<<10);
    adc_init(); select_input(); output_init(raw_storage.dac);
    button_last = button_stable = button_read(); button_tick = HAL_GetTick();
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn,0,0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);

}
static void stop_dma(void)
{
    TIM2->CR1 &= ~TIM_CR1_CEN; TIM2->DIER = 0;
    DMA1_Channel1->CCR &= ~DMA_CCR_EN;
    DMA1->IFCR = DMA_IFCR_CGIF1;
    dma_running = 0; __DSB();
}
/* Never wait on ADC in an IRQ or with interrupts disabled. */
static int adc_wait_clear(uint32_t bits)
{
    uint32_t t = HAL_GetTick();
    while (ADC1->CR & bits) if ((uint32_t)(HAL_GetTick()-t) > 10u) return 0;
    return 1;
}
static void adc_stop(void)
{
    if (ADC1->CR & ADC_CR_ADSTART) {
        LL_ADC_REG_StopConversion(ADC1);
        if (!adc_wait_clear(ADC_CR_ADSTART | ADC_CR_ADSTP)) Error_Handler();
    }
    if (ADC1->CR & ADC_CR_ADEN) {
        LL_ADC_Disable(ADC1);
        if (!adc_wait_clear(ADC_CR_ADEN | ADC_CR_ADDIS)) Error_Handler();
    }
    ADC1->ISR = ADC_ISR_OVR | ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_ADRDY;
}
static int adc_enable(void)
{
    ADC1->ISR = ADC_ISR_ADRDY | ADC_ISR_OVR | ADC_ISR_EOC | ADC_ISR_EOS;
    LL_ADC_Enable(ADC1);
    uint32_t t = HAL_GetTick();
    while (!(ADC1->ISR & ADC_ISR_ADRDY)) {
        if ((uint32_t)(HAL_GetTick()-t) > 10u) return 0;
    }
    HAL_Delay(1); /* conservative analog stabilization, only at START */
    return 1;
}
static void irq_fail(uint32_t why)
{
    fault = why; stop_dma();
}
void DMA1_Channel1_IRQHandler(void)
{
    uint32_t f = DMA1->ISR;
    DMA1->IFCR = DMA_IFCR_CGIF1;
    if (!dma_running) return;
    if (acquisition == ANALOG && (ADC1->ISR & ADC_ISR_OVR)) { irq_fail(END_ADC_OVERRUN); return; }
    if (f & DMA_ISR_TEIF1) { irq_fail(END_DMA); return; }
    uint32_t edges = f & (DMA_ISR_HTIF1 | DMA_ISR_TCIF1);
    if (!edges) return;
    uint32_t expected = (produced & 1u) ? DMA_ISR_TCIF1 : DMA_ISR_HTIF1;
    if (edges != expected) { irq_fail(END_RAW_OVERRUN); return; }
    __DMB(); ++produced;
}
static int start_dma(uint32_t d)
{
    fault = 0;
    raw_half = acquisition == ANALOG ? FOR_SAMPLES : RAW_HALF;
    if (acquisition == ANALOG) {
        /* ADC disabled between sessions. Short acquisition window requires
         * a low-impedance source; retain 24.5 cycles up to 1 MS/s. */
        LL_ADC_SetChannelSamplingTime(ADC1, LL_ADC_CHANNEL_6,
            d >= 170u ? LL_ADC_SAMPLINGTIME_24CYCLES_5 : LL_ADC_SAMPLINGTIME_6CYCLES_5);
        if (!adc_enable()) return 0;
    }
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    stop_dma(); NVIC_ClearPendingIRQ(DMA1_Channel1_IRQn);
    produced = consumed = fault = 0;
    TIM2->CR1 = TIM_CR1_URS; TIM2->CR2 = 0; TIM2->SMCR = 0;
    TIM2->PSC = 0; TIM2->ARR = d-1u; TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0; TIM2->CNT = 0;
    DMAMUX1_Channel0->CCR = acquisition == ANALOG ? DMA_REQUEST_ADC1 : TIM2_UP_REQUEST;
    DMA1_Channel1->CPAR = acquisition == ANALOG ?
        (uint32_t)(uintptr_t)&ADC1->DR : (uint32_t)(uintptr_t)&GPIOC->IDR;
    DMA1_Channel1->CMAR = (uint32_t)(uintptr_t)raw;
    DMA1_Channel1->CNDTR = 2u*raw_half;
    /* GPIO: low byte; ADC: full 16-bit halfword. */
    DMA1_Channel1->CCR = DMA_CCR_MINC | DMA_CCR_PSIZE_0 | DMA_CCR_PL |
        DMA_CCR_CIRC | DMA_CCR_HTIE | DMA_CCR_TCIE | DMA_CCR_TEIE;
    if (acquisition == ANALOG) DMA1_Channel1->CCR |= DMA_CCR_MSIZE_0;
    dma_running = 1; __DMB(); DMA1_Channel1->CCR |= DMA_CCR_EN;
    if (acquisition == ANALOG) {
        ADC1->CFGR |= ADC_CFGR_DMAEN | ADC_CFGR_DMACFG;
        TIM2->CR2 = TIM_CR2_MMS_1; /* update -> TRGO, after UG */
        LL_ADC_REG_StartConversion(ADC1);
    } else TIM2->DIER = TIM_DIER_UDE;
    TIM2->CR1 |= TIM_CR1_CEN;
    __set_PRIMASK(mask);
    return 1;
}
static void put32(uint8_t *p, uint32_t v)
{
    p[0]=(uint8_t)v; p[1]=(uint8_t)(v>>8); p[2]=(uint8_t)(v>>16); p[3]=(uint8_t)(v>>24);
}
static uint8_t *slot(void) { return queue[head & (SLOTS-1u)].b; }
static int full(void) { return head-tail == SLOTS; }
static void header(uint8_t *p, uint32_t type, uint32_t seq, uint32_t arg, uint32_t n)
{
    p[0]='G'; p[1]='4'; p[2]='S'; p[3]='1';
    put32(p+4,type); put32(p+8,seq); put32(p+12,arg); put32(p+16,n);
}
static void control(uint32_t type, uint32_t seq, uint32_t arg)
{
    header(slot(),type,seq,arg,0); ++head;
}
static void finish(uint32_t why)
{
    if (mode != RUNNING) return;
    uint32_t mask = __get_PRIMASK(); __disable_irq();
    if (fault) why = fault;
    else if (acquisition == ANALOG && (ADC1->ISR & ADC_ISR_OVR)) why = END_ADC_OVERRUN;
    stop_dma(); __set_PRIMASK(mask);
    if (acquisition == ANALOG) adc_stop();
    if (why) led_error=1;
    end_reason = why; mode = DRAINING; end_queued = 0;
}
/* DMA owns the half it is currently writing. Both IRQ epoch and live CNDTR
 * are checked before/after packing; a suspect block is NEVER published. */
static int half_safe(uint32_t expected)
{
    uint32_t n = DMA1_Channel1->CNDTR;
    uint32_t writing = (n > raw_half || n == 0u) ? 0u : 1u;
    return dma_running && !fault && produced == expected &&
           !(acquisition == ANALOG && (ADC1->ISR & ADC_ISR_OVR)) &&
           writing != ((expected-1u)&1u);
}
static void pump_capture(void)
{
    if (mode != RUNNING) return;
    if (fault) { finish(fault); return; }
    if (acquisition == ANALOG && (ADC1->ISR & ADC_ISR_OVR)) { finish(END_ADC_OVERRUN); return; }
    uint32_t p = produced;
    uint32_t pending = p-consumed;
    if (!pending) {
        if ((uint32_t)(HAL_GetTick()-last_block_tick) > 4000u) finish(END_DMA_TIMEOUT);
        return;
    }
    if (pending != 1u || !half_safe(p)) { finish(END_RAW_OVERRUN); return; }
    if (head-tail >= SLOTS-1u) { finish(END_USB_QUEUE); return; }
    uint8_t *dst = slot();
    const volatile uint32_t *src = raw + ((consumed & 1u) *
        (raw_half/4u) * (acquisition == ANALOG ? 2u : 1u));
    __DMB();
    if (acquisition == ANALOG) {
        /* Copy whole words from DMA-owned SRAM; no per-sample processing. */
        for (uint32_t i=0; i<PAYLOAD/4u; ++i) {
            uint32_t w=src[i];
            __builtin_memcpy(dst+HEADER+4u*i,&w,4);
        }
    } else pack_samples(dst+HEADER,src,PAYLOAD);
    __DMB();
    if (!half_safe(p)) { finish(END_RAW_OVERRUN); return; }
    /* DMA half is no longer read after the safety check above. Compress only
     * our private, unpublished queue slot. Never touch an in-flight slot. */
    uint32_t kind = FRAME_DATA, size = PAYLOAD;
    if (acquisition == DIGITAL) {
        size_t n = rle_encode(rle_scratch, RLE_CAP,
                              dst+HEADER, PAYLOAD);
        if (n != 0u) {
            __builtin_memcpy(dst+HEADER, rle_scratch, n);
            kind = FRAME_DATA_RLE; size = (uint32_t)n;
        }
    } else {
        size_t n = adc_for_encode(rle_scratch, FOR_CAP, dst+HEADER);
        if (!n) { finish(END_ADC_FORMAT); return; }
        __builtin_memcpy(dst+HEADER, rle_scratch, n);
        kind = FRAME_DATA_FOR; size = (uint32_t)n;
    }
    header(dst,kind,sequence,stream_arg(),size);
    ++head; ++consumed; ++sequence; last_block_tick = HAL_GetTick();
}
static void reset_session(void)
{
    uint32_t mask = __get_PRIMASK(); __disable_irq(); stop_dma(); __set_PRIMASK(mask);
    if (acquisition == ANALOG) adc_stop();
    head = tail = 0; tx_slots = 0; mode = IDLE; end_queued = 0;
    cmd_size = cmd_n = 0; output_reset(); led_error=0; last_command=HAL_GetTick();
}
static void pump_tx(int state)
{
    if (state < 0) return;
    if (tx_slots && state == 0) { tail += tx_slots; tx_slots = 0; }
    if (mode == DRAINING && !end_queued && !full()) {
        control(FRAME_END,sequence,end_reason); end_queued = 1;
    }
    if (mode == DRAINING && end_queued && head == tail) { mode = IDLE; return; }
    if (tx_slots) {
        if ((uint32_t)(HAL_GetTick()-tx_tick) > 2000u) finish(END_USB_ERROR);
        /* Never recycle an in-flight buffer, even after timeout. */
        return;
    }
    if (head == tail || state != 0) return;
    uint32_t index = tail & (SLOTS-1u);
    uint32_t n = 1u;
    uint16_t len = HEADER;
    uint8_t *p = (uint8_t *)&queue + index * sizeof(struct frame);
    if (queue[index].b[4] == FRAME_DATA) {
        /* Only published DATA slots are contiguous on the wire. Control
         * slots are shorter than the queue stride: send them separately.
         * Never cross the physical end of the ring or wait for more data. */
        uint32_t available = head-tail;
        while (n < USB_TX_BATCH_MAX && n < available &&
               index+n < SLOTS && queue[index+n].b[4] == FRAME_DATA) ++n;
        len = (uint16_t)(n * sizeof(struct frame));
    } else if (queue[index].b[4] == FRAME_DATA_RLE || queue[index].b[4] == FRAME_DATA_FOR) {
        /* Gather only published, consecutive compressed DATA frames. The
         * staging buffer permits wrap-around without copying slot padding.
         * Never wait for another frame; never combine controls or RAW here. */
        uint32_t available = head-tail;
        n = 0u; len = 0u;
        while (n < USB_TX_BATCH_MAX && n < available) {
            const uint8_t *h = queue[(tail+n) & (SLOTS-1u)].b;
            uint32_t k = h[4];
            if (k != FRAME_DATA_RLE && k != FRAME_DATA_FOR) break;
            uint32_t size = (uint32_t)h[16] | ((uint32_t)h[17]<<8) |
                            ((uint32_t)h[18]<<16) | ((uint32_t)h[19]<<24);
            if (!size || size > (k == FRAME_DATA_RLE ? RLE_CAP : FOR_CAP)) {
                finish(END_USB_ERROR); return;
            }
            uint32_t bytes = HEADER + size;
            if (n != 0u) {
                /* Keep the single-frame zero-copy fast path. Copy the first
                 * frame only after we know there is a second one. */
                if (n == 1u) __builtin_memcpy(tx_compact,p,len);
                __builtin_memcpy(tx_compact+len,h,bytes);
            }
            len = (uint16_t)(len + bytes);
            ++n;
        }
        if (n > 1u) p = tx_compact;
    }
    int r = logic_usb_try_tx(p,len,session_generation);
    if (r == 1) { tx_slots = (uint8_t)n; tx_tick = HAL_GetTick(); }
    else if (r < 0) finish(END_USB_ERROR);
}
enum { CMD_INFO=0x100, CMD_RUN, CMD_STOP, CMD_CONFIG=0x110, CMD_DATA, CMD_START,
       CMD_OUT_STOP, CMD_RATE, CMD_STOP_ALL, CMD_STATUS, CMD_ABORT, CMD_CREDIT,
       ACK=0x200, NACK, OUT_EVENT, STATUS_REPLY };
static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24);
}
static void reply(uint32_t seq,uint32_t error,uint32_t value) {
    control(error?NACK:ACK,seq,error?error:value);
}
static void command(uint32_t k,uint32_t seq,uint32_t arg,const uint8_t *p,uint32_t n) {
    uint32_t error=0,value=0;
    last_command=HAL_GetTick();
    if(k==CMD_CONFIG ? n!=12u : k==CMD_DATA ? n<12u+48u : n!=0u) {
        reply(seq,OUT_LENGTH,0); return;
    }
    switch(k) {
    case CMD_INFO: control(FRAME_INFO,seq,OUT_CAP|(OUT_STREAM_CAP<<16)); return;
    case CMD_STATUS: control(STATUS_REPLY,seq,output_state()|(mode<<8)|(selected<<16)|(output_stream_reserved()<<17)|(output_fault()<<24)); return;
    case CMD_RUN: {
        uint32_t d=arg&~ANALOG_FLAG; uint8_t sel=!!(arg&ANALOG_FLAG);
        if(mode!=IDLE || output_stream_reserved()) { reply(seq,OUT_BUSY,0); return; }
        if(d>MAX_DIVIDER || d<(sel?ANALOG_MIN_DIVIDER:MIN_DIVIDER)) { reply(seq,OUT_RANGE,0); return; }
        selected=acquisition=sel; select_input(); divider=d; sequence=0; last_block_tick=HAL_GetTick(); led_error=0;
        control(FRAME_START,0,stream_arg()); mode=RUNNING;
        if(!start_dma(divider)) finish(END_ADC_START); return;
    }
    case CMD_STOP: finish(END_OK); break;
    case CMD_CONFIG: if((get32(p+8)&OUT_STREAM) && mode!=IDLE) error=OUT_BUSY; else error=output_config(seq,get32(p),get32(p+4),get32(p+8),&value); break;
    case CMD_DATA: error=output_data(get32(p),get32(p+4),get32(p+8),p+12,n-12,&value); break;
    case CMD_START: error=output_start(arg); if(!error) led_error=0; break;
    case CMD_OUT_STOP: if(output_state()==1u) output_reset(); else output_stop(); break;
    case CMD_RATE: error=output_rate(arg,&value); break;
    case CMD_STOP_ALL: finish(END_OK); output_reset(); break;
    case CMD_ABORT: error=output_abort(arg); break;
    case CMD_CREDIT: value=output_stream_credit()|(output_state()<<16)|(output_fault()<<24); break;
    default: error=OUT_FLAGS; break;
    }
    reply(seq,error,value);
}
static void protocol_fault(void) {
    cmd_n=cmd_size=0; finish(END_COMMAND); output_reset(); led_error=1;
}
static void pump_commands(void) {
    if(full()) return;
    for(unsigned budget=0;budget<1616u;++budget) {
        int c=logic_usb_get();
        if(c==-2) { protocol_fault(); return; }
        if(c<0) return;
        cmd_buf[cmd_n++]=(uint8_t)c;
        if(cmd_n==4u && __builtin_memcmp(cmd_buf,"G4S1",4)) {
            protocol_fault(); return;
        }
        if(cmd_n==HEADER) {
            cmd_size=get32(cmd_buf+16);
            if(cmd_size>sizeof(cmd_buf)-HEADER) { protocol_fault(); return; }
        }
        if(cmd_n>=HEADER && cmd_n==HEADER+cmd_size) {
            command(get32(cmd_buf+4),get32(cmd_buf+8),get32(cmd_buf+12),cmd_buf+HEADER,cmd_size);
            cmd_n=cmd_size=0; return;
        }
    }
}
static void pump_button(void) {
    uint8_t b=button_read(); uint32_t t=HAL_GetTick();
    if(b!=button_last) { button_last=b; button_tick=t; }
    if(b!=button_stable && (uint32_t)(t-button_tick)>=30u) {
        button_stable=b; if(b) { finish(END_OK); output_reset(); }
    }
}
static void pump_led(void) {
    static uint32_t old=UINT32_MAX, start;
    uint32_t t=HAL_GetTick(), tx=output_state()==3u, rx=mode==RUNNING;
    uint32_t pattern=(led_error || output_state()==5u)?7u:(rx?(selected?2u:1u):0u)+(tx?3u:0u);
    if(pattern!=old) { old=pattern; start=t; }
    uint32_t ms=(t-start)%1000u; int on=0;
    switch(pattern) {
    case 1: on=ms<100u; break; case 2: on=1; break;
    case 3: on=ms<500u; break; case 4: on=ms<300u && ms%200u<100u; break;
    case 5: on=ms<500u && ms%200u<100u; break; case 7: on=ms%200u<100u; break;
    }
    GPIOA->BSRR=on?(1u<<5):(1u<<21);
}
int main(void)
{
    HAL_Init(); SystemClock_Config(); hardware_init(); logic_usb_init();
    for (;;) {
        uint32_t generation = logic_usb_generation();
        int s = logic_usb_state();
        if (generation != session_generation) {
            reset_session(); session_generation = generation;
        }
        pump_button(); output_poll(); pump_led();
        if ((output_state()==3u || output_stream_reserved()) && (uint32_t)(HAL_GetTick()-last_command)>5000u) { output_reset(); led_error=1; }
        if (s < 0) {
            /* Suspend may preserve endpoint ownership. Never recycle queue
             * buffers until CDC init/deinit or completion on resume. */
            finish(END_USB_ERROR); output_reset(); __WFI(); continue;
        }
        pump_tx(s); pump_capture(); pump_commands(); logic_usb_rearm();
        if (mode == IDLE && head == tail && !output_stream_reserved()) __WFI();
    }
}
void Error_Handler(void) { __disable_irq(); if (RCC->APB1ENR1 & RCC_APB1ENR1_TIM6EN) TIM6->CR1=0; if (RCC->AHB2ENR & RCC_AHB2ENR_DAC1EN) { DAC1->CR=DAC_CR_EN1; DAC1->DHR12R1=0; } for (;;) {} }
