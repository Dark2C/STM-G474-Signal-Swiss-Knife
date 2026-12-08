/* Exercise actual output.c with a software model of trigger/DHR/DMA ordering.
 * Register values/IRQ timing on silicon are NOT validated by this model. */
#include <assert.h>
#include <stdio.h>
#include "output.c"
static uint16_t ring[OUT_STREAM_CAP];
static uint8_t packed[FOR_CAP];
static uint16_t src[FOR_SAMPLES];
static uint16_t value(uint32_t pos) { return (uint16_t)(1u+(pos*13u+7u)%4094u); }
static uint32_t send(uint32_t id,uint32_t offset,uint32_t n,uint32_t *next) {
    for(uint32_t i=0;i<FOR_SAMPLES;++i) src[i]=value(offset+(i<n?i:n-1u));
    size_t len=adc_for_encode(packed,sizeof packed,(const uint8_t *)src); assert(len);
    return output_data(id,offset,n,packed,len,next);
}
static void boundary(uint32_t tick) {
    dma.ISR=(tick&OUT_HALF)?DMA_ISR_HTIF2:DMA_ISR_TCIF2;
    DMA1_Channel2_IRQHandler(); dma.ISR=0;
}
static void finite(uint32_t n) {
    uint32_t div,next=0,id=11u,off=0;
    output_reset(); assert(output_config(id,25600,n,OUT_STREAM,&div)==OUT_OK);
    assert(output_stream_reserved()); assert(output_start(id)==OUT_NOT_READY);
    while(off<n && off<OUT_STREAM_CAP) {
        uint32_t k=n-off<FOR_SAMPLES?n-off:FOR_SAMPLES;
        assert(send(id,off,k,&next)==OUT_OK); off=next;
    }
    assert(output_state()==2u); assert(output_start(id)==OUT_OK);
    assert(DMA1_Channel2->CNDTR==OUT_STREAM_CAP && (DMA1_Channel2->CCR&DMA_CCR_CIRC));
    assert((DMA1_Channel2->CCR&(DMA_CCR_PSIZE_0|DMA_CCR_PSIZE_1))==DMA_CCR_PSIZE_1);
    assert(DMA1_Channel2->CCR&DMA_CCR_MSIZE_0);
    uint32_t ticks=0;uint16_t dhr=0;
    while(output_state()==3u) {
        ++ticks;
        assert(dhr==(ticks>1u && ticks<=n+1u?value(ticks-2u):0u));
        dhr=ring[(ticks-1u)&(OUT_STREAM_CAP-1u)];
        if(ticks%OUT_HALF==0) {
            boundary(ticks); DAC1->SR=0; output_poll(); /* modeled W1C: fake SR needs explicit clear */
            while(output_state()==3u && off<n) {
                uint32_t k=n-off<FOR_SAMPLES?n-off:FOR_SAMPLES;
                if(output_stream_credit()<k) break;
                assert(send(id,off,k,&next)==OUT_OK);off=next;
            }
        }
        assert(ticks<=n+OUT_HALF+2u);
    }
    assert(off==n && ticks>=n+2u && output_state()==4u && !output_stream_reserved());
    assert(DAC1->DHR12R1==0 && TIM6->CR1==0 && DMA1_Channel2->CCR==0);
    assert(output_start(id)==OUT_NOT_READY); output_stop(); assert(output_state()==0);
}
static void forever(void) {
    uint32_t div,next=0,id=12,off=0;
    assert(output_config(id,100000,0,OUT_STREAM|OUT_LOOP,&div)==OUT_OK);
    for(;off<OUT_STREAM_CAP;off=next) assert(send(id,off,FOR_SAMPLES,&next)==OUT_OK);
    assert(send(id,off,FOR_SAMPLES,&next)==OUT_NO_CREDIT);
    assert(output_start(id)==OUT_OK);
    for(uint32_t tick=1;tick<=OUT_STREAM_CAP*5u;++tick) {
        assert(ring[(tick-1u)&(OUT_STREAM_CAP-1u)]==value(tick-1u));
        if(tick%OUT_HALF==0) {
            boundary(tick); assert(output_state()==3u && output_stream_reserved());
            for(unsigned k=0;k<OUT_HALF/FOR_SAMPLES;++k) { assert(send(id,off,FOR_SAMPLES,&next)==OUT_OK);off=next; }
        }
    }
    output_stop();assert(output_state()==0 && !output_stream_reserved());
    assert(send(id,off,FOR_SAMPLES,&next)==OUT_SEQUENCE);
    /* Simulate a 32-bit stream sequence wrap with a ring-aligned position. */
    assert(output_config(id,100000,0,OUT_STREAM|OUT_LOOP,&div)==OUT_OK);
    written=consumed=loaded=UINT32_MAX-OUT_STREAM_CAP+1u;
    for(unsigned k=0;k<OUT_STREAM_CAP/FOR_SAMPLES;++k) assert(send(id,loaded,FOR_SAMPLES,&next)==OUT_OK);
    assert(loaded==0u && written-consumed==OUT_STREAM_CAP && output_stream_credit()==0u);
    output_reset();
}
static void faults(void) {
    uint32_t div,next=0,id=13,off=0;
    assert(output_config(id,100000,0,OUT_STREAM,&div)==OUT_RANGE);
    assert(output_config(id,100000,5000,OUT_STREAM|OUT_LOOP,&div)==OUT_RANGE);
    assert(output_config(id,1000001,0,OUT_STREAM|OUT_LOOP,&div)==OUT_RANGE);
    assert(output_config(id,100000,0,OUT_STREAM|OUT_LOOP,&div)==OUT_OK);
    assert(send(id,1,FOR_SAMPLES,&next)==OUT_SEQUENCE);
    for(;off<OUT_STREAM_CAP;off=next) assert(send(id,off,FOR_SAMPLES,&next)==OUT_OK);
    assert(output_start(id)==OUT_OK); boundary(OUT_HALF); assert(output_state()==3u);
    boundary(OUT_STREAM_CAP); assert(output_state()==5u && !output_stream_reserved() && output_fault()==OUT_FAULT_STREAM_UNDERRUN);
    assert(DAC1->DHR12R1==0 && TIM6->CR1==0); output_reset();
    assert(output_config(id,100000,0,OUT_STREAM|OUT_LOOP,&div)==OUT_OK);
    for(off=0;off<OUT_STREAM_CAP;off=next) assert(send(id,off,FOR_SAMPLES,&next)==OUT_OK);
    assert(output_start(id)==OUT_OK); dma.ISR=DMA_ISR_HTIF2|DMA_ISR_TCIF2; DMA1_Channel2_IRQHandler();
    assert(output_state()==5u && output_fault()==OUT_FAULT_DMA_BOUNDARY); output_reset();
}
static void resident_faults(void) {
    uint32_t div,next;
    for (unsigned i=1;i<=2;++i) {
        assert(output_config(50,1000000,1024,OUT_LOOP,&div)==OUT_OK);
        assert(send(50,0,1024,&next)==OUT_OK); assert(output_start(50)==OUT_OK);
        if(i==1) { dma.ISR=DMA_ISR_TEIF2; DMA1_Channel2_IRQHandler(); dma.ISR=0; }
        else { DAC1->SR=DAC_SR_DMAUDR1; output_poll(); }
        assert(output_state()==5 && output_fault()==i);
        output_reset(); assert(output_fault()==0);
    }
}
int main(void) {
    output_init(ring);
    uint32_t div;
    assert(output_config(1,1000000,4096,OUT_LOOP,&div)==OUT_OK && div==170u);
    assert(output_config(1,1000000,0,OUT_STREAM|OUT_LOOP,&div)==OUT_OK && div==170u);
    assert(output_config(1,1000001,4096,OUT_LOOP,&div)==OUT_RANGE);
    output_reset();
    uint32_t lengths[]={1,1024,2047,2048,2049,4095,4096,4097,6143,6144,8192,12345,16383,16384,16385,39977};
    for(unsigned i=0;i<sizeof lengths/sizeof lengths[0];++i) finite(lengths[i]);
    forever(); faults(); resident_faults(); puts("output.c model: finite boundaries, ring, loop, wrap, credit, stop, underrun PASS");return 0;
}
