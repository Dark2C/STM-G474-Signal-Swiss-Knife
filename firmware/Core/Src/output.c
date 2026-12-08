/* Register-level DAC1 CH1, TIM6 TRGO and DMA1 CH2. No HAL DAC dependency. */
#include "stm32g4xx_hal.h"
#include "output.h"
#include "adc_for.h"
static uint16_t samples[OUT_CAP+2u] __attribute__((aligned(4)));
static uint16_t decoded[FOR_SAMPLES];
static uint32_t count, loaded, transfer, flags, psc, arr;
static volatile uint32_t state, fault_reason;
static volatile uint16_t *stream_samples;
static uint8_t rotated;
/* Physical DMA positions (modulo 2^32 for indefinite streaming). Producer
   publishes only after copying. Consumer advances at half/full interrupts. */
static volatile uint32_t written, consumed;
static uint32_t stream_end;
_Static_assert((OUT_STREAM_CAP & (OUT_STREAM_CAP-1u))==0 && OUT_HALF%FOR_SAMPLES==0, "stream ring");
uint32_t output_stream_reserved(void) { return (flags&OUT_STREAM) && state>=1u && state<=3u; }
uint32_t output_stream_credit(void) {
    if(!output_stream_reserved() || (!(flags&OUT_LOOP) && loaded==count)) return 0;
    return OUT_STREAM_CAP-(written-consumed);
}
static void stream_pad(void) {
    if(!(flags&OUT_STREAM) || (flags&OUT_LOOP) || loaded!=count || state>3u || !state) return;
    uint32_t n=stream_end-written, free=OUT_STREAM_CAP-(written-consumed);
    if(n>free) n=free;
    uint32_t w=written;
    for(uint32_t i=0;i<n;++i) stream_samples[(w+i)&(OUT_STREAM_CAP-1u)]=0;
    __DMB(); written=w+n;
}

static void idle_hw(void) {
    TIM6->CR1=0; DMA1_Channel2->CCR=0; DMA1->IFCR=DMA_IFCR_CGIF2;
    DAC1->CR= DAC_CR_EN1; DAC1->DHR12R1=0; DAC1->SR=DAC_SR_DMAUDR1;
}
void output_init(volatile uint16_t *stream_buffer) {
    stream_samples=stream_buffer;
    __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_DAC1_CLK_ENABLE(); __HAL_RCC_TIM6_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE(); __HAL_RCC_DMAMUX1_CLK_ENABLE();
    GPIOA->MODER|=3u<<8; GPIOA->PUPDR&=~(3u<<8);
    DAC1->CR=0; DAC1->MCR=DAC_MCR_HFSEL_1; /* >160 MHz AHB */
    idle_hw(); HAL_Delay(1);
    HAL_NVIC_SetPriority(DMA1_Channel2_IRQn,0,0); HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
}
static void restore(void) {
    if (!rotated) return;
    uint16_t first=samples[count-1u];
    for(uint32_t i=count-1u;i;i--) samples[i]=samples[i-1u];
    samples[0]=first; rotated=0;
}
void output_stop(void) {
    uint32_t mask=__get_PRIMASK(); __disable_irq(); idle_hw();
    if(flags&OUT_STREAM) { state=0; count=loaded=transfer=flags=written=consumed=stream_end=0; }
    else if(state==3u || state==4u || state==5u) state=2u;
    __set_PRIMASK(mask);
    restore();
}
void output_reset(void) { output_stop(); state=0; fault_reason=0; count=loaded=transfer=flags=written=consumed=stream_end=0; }
uint32_t output_state(void) { return state; }
uint32_t output_fault(void) { return fault_reason; }
static void fail(uint32_t reason) { fault_reason=reason; idle_hw(); state=5; }
static uint32_t timing(uint32_t rate,uint32_t *actual_div) {
    if(rate<OUT_MIN_RATE || rate>OUT_MAX_RATE) return OUT_RANGE;
    uint32_t div=(170000000u+rate/2u)/rate;
    uint32_t p=(div+65535u)/65536u;
    uint32_t a=(div+p/2u)/p;
    psc=p-1u; arr=a-1u; *actual_div=p*a; return 0;
}
uint32_t output_config(uint32_t id,uint32_t rate,uint32_t n,uint32_t f,uint32_t *actual_div) {
    if(state==3u) return OUT_BUSY;
    if(f&~(OUT_LOOP|OUT_STREAM)) return OUT_FLAGS;
    if(f&OUT_STREAM) {
        if(rate>OUT_STREAM_MAX_RATE || ((f&OUT_LOOP)? n!=0u : (!n || n>UINT32_MAX-OUT_STREAM_CAP))) return OUT_RANGE;
    } else if(!n || n>OUT_CAP) return OUT_RANGE;
    uint32_t e=timing(rate,actual_div); if(e) return e;
    output_reset(); count=n; flags=f; transfer=id; state=1;
    if((f&OUT_STREAM) && !(f&OUT_LOOP)) stream_end=((n+1u)/OUT_HALF+1u)*OUT_HALF; /* >=2 zeros for DAC pipeline */
    return 0;
}
uint32_t output_data(uint32_t id,uint32_t offset,uint32_t n,const uint8_t *data,size_t len,uint32_t *next) {
    if(flags&OUT_STREAM) {
        if(!output_stream_reserved() || id!=transfer || offset!=loaded) return OUT_SEQUENCE;
        if(!n || n>FOR_SAMPLES || ((flags&OUT_LOOP)? n!=FOR_SAMPLES :
            (n>count-loaded || (n!=FOR_SAMPLES && n!=count-loaded)))) return OUT_LENGTH;
        if(n>output_stream_credit()) return OUT_NO_CREDIT;
        if(!adc_for_decode(decoded,data,len)) return OUT_CODEC;
        uint32_t w=written;
        for(uint32_t i=0;i<n;++i) stream_samples[(w+i)&(OUT_STREAM_CAP-1u)]=decoded[i];
        uint32_t mask=__get_PRIMASK(); __disable_irq();
        if(!output_stream_reserved()) { __set_PRIMASK(mask); return OUT_NOT_READY; }
        __DMB(); written=w+n; loaded+=n; *next=loaded;
        __set_PRIMASK(mask);
        stream_pad();
        if(state==1u && (written==OUT_STREAM_CAP || (!(flags&OUT_LOOP) && written==stream_end))) state=2;
        return 0;
    }
    if(state!=1u || id!=transfer || offset!=loaded) return OUT_SEQUENCE;
    if(!n || n>FOR_SAMPLES || n>count-loaded || (n!=FOR_SAMPLES && n!=count-loaded)) return OUT_LENGTH;
    if(!adc_for_decode(decoded,data,len)) return OUT_CODEC;
    for(uint32_t i=0;i<n;++i) samples[loaded+i]=decoded[i];
    loaded+=n; *next=loaded; if(loaded==count) state=2; return 0;
}
uint32_t output_rate(uint32_t rate,uint32_t *actual_div) {
    if(flags&OUT_STREAM) return OUT_FLAGS;
    if(state==3u) return OUT_BUSY;
    if(state!=2u && state!=4u) return OUT_NOT_READY;
    return timing(rate,actual_div);
}
uint32_t output_abort(uint32_t id) { if(id!=transfer) return OUT_SEQUENCE; output_reset(); return 0; }
uint32_t output_start(uint32_t id) {
    if(id!=transfer || (state!=2u && state!=4u)) return OUT_NOT_READY;
    if((flags&OUT_STREAM) && state!=2u) return OUT_NOT_READY;
    if(!(flags&OUT_STREAM)) output_stop();
    /* On each trigger DHR -> DOR, then DAC DMA refills DHR. Preload first;
       rotate in place for circular mode, or append two zeros for one-shot.
       One-shot TC occurs on the trigger converting the first trailing zero. */
    uint16_t first=(flags&OUT_STREAM)?0:samples[0];
    if(flags&OUT_STREAM) { /* one initial zero trigger, then ring in order */ }
    else if(flags&OUT_LOOP) {
        for(uint32_t i=0;i+1u<count;i++) samples[i]=samples[i+1u];
        samples[count-1u]=first; rotated=1;
    } else samples[count]=samples[count+1u]=0;
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    idle_hw(); NVIC_ClearPendingIRQ(DMA1_Channel2_IRQn);
    TIM6->CR2=0; TIM6->PSC=psc; TIM6->ARR=arr; TIM6->EGR=TIM_EGR_UG; TIM6->SR=0; TIM6->CNT=0;
    TIM6->CR2=TIM_CR2_MMS_1;
    /* TIM6 TRGO = TSEL 7 on STM32G4. */
    DAC1->CR=DAC_CR_EN1|DAC_CR_TEN1|DAC_CR_TSEL1_0|DAC_CR_TSEL1_1|DAC_CR_TSEL1_2;
    DAC1->DHR12R1=first;
    DMAMUX1_Channel1->CCR=DMA_REQUEST_DAC1_CHANNEL1;
    DMA1_Channel2->CPAR=(uint32_t)(uintptr_t)&DAC1->DHR12R1;
    DMA1_Channel2->CMAR=(uint32_t)(uintptr_t)((flags&OUT_STREAM)?stream_samples:samples+((flags&OUT_LOOP)?0:1));
    DMA1_Channel2->CNDTR=(flags&OUT_STREAM)?OUT_STREAM_CAP:(flags&OUT_LOOP)?count:count+1u;
    /* RM0440: DAC registers require 32-bit accesses; SRAM samples stay 16-bit. */
    DMA1_Channel2->CCR=DMA_CCR_DIR|DMA_CCR_MINC|DMA_CCR_PSIZE_1|DMA_CCR_MSIZE_0|DMA_CCR_PL_1|DMA_CCR_TEIE|
        ((flags&OUT_STREAM)?(DMA_CCR_CIRC|DMA_CCR_HTIE|DMA_CCR_TCIE):((flags&OUT_LOOP)?DMA_CCR_CIRC:DMA_CCR_TCIE));
    fault_reason=0; state=3; __DMB(); DMA1_Channel2->CCR|=DMA_CCR_EN; DAC1->CR|=DAC_CR_DMAEN1; TIM6->CR1=TIM_CR1_CEN;
    __set_PRIMASK(mask); return 0;
}
void DMA1_Channel2_IRQHandler(void) {
    uint32_t f=DMA1->ISR; DMA1->IFCR=DMA_IFCR_CGIF2;
    if(state!=3u) return;
    if(f&DMA_ISR_TEIF2) { fail(OUT_FAULT_DMA_TRANSFER); }
    else if(flags&OUT_STREAM) {
        uint32_t expected=(consumed&OUT_HALF)?DMA_ISR_TCIF2:DMA_ISR_HTIF2;
        uint32_t events=f&(DMA_ISR_HTIF2|DMA_ISR_TCIF2);
        if(!events) return;
        if(events!=expected) { fail(OUT_FAULT_DMA_BOUNDARY); return; }
        consumed+=OUT_HALF;
        if(!(flags&OUT_LOOP) && consumed==stream_end) { idle_hw(); state=4; }
        else if(written-consumed<OUT_HALF) { fail(OUT_FAULT_STREAM_UNDERRUN); }
    }
    else if(!(flags&OUT_LOOP) && (f&DMA_ISR_TCIF2)) { idle_hw(); state=4; }
}
void output_poll(void) {
    stream_pad();
    uint32_t mask=__get_PRIMASK(); __disable_irq();
    if(state==3u && (DAC1->SR&DAC_SR_DMAUDR1)) { fail(OUT_FAULT_DAC_UNDERRUN); }
    __set_PRIMASK(mask);
}
