#ifndef G474_OUTPUT_H
#define G474_OUTPUT_H
#include <stdint.h>
#include <stddef.h>
#define OUT_CAP 4096u
#define OUT_MAX_RATE 1000000u
#define OUT_MIN_RATE 1u
#define OUT_LOOP 1u
#define OUT_STREAM 2u
#define OUT_STREAM_CAP 16384u
#define OUT_HALF (OUT_STREAM_CAP/2u)
#define OUT_STREAM_MAX_RATE OUT_MAX_RATE
/* Error codes returned by output commands; zero means success. */
enum { OUT_OK, OUT_LENGTH, OUT_FLAGS, OUT_BUSY, OUT_RANGE, OUT_SEQUENCE, OUT_CODEC, OUT_NOT_READY, OUT_NO_CREDIT };
enum { OUT_FAULT_NONE, OUT_FAULT_DMA_TRANSFER, OUT_FAULT_DAC_UNDERRUN,
       OUT_FAULT_DMA_BOUNDARY, OUT_FAULT_STREAM_UNDERRUN };
void output_init(volatile uint16_t *stream_buffer);
uint32_t output_fault(void);
void output_stop(void);
void output_reset(void);
void output_poll(void);
uint32_t output_stream_reserved(void);
uint32_t output_stream_credit(void);
uint32_t output_state(void); /* 0 empty, 1 loading, 2 ready, 3 playing, 4 done, 5 fault */
uint32_t output_config(uint32_t id,uint32_t rate,uint32_t count,uint32_t flags,uint32_t *actual_div);
uint32_t output_data(uint32_t id,uint32_t offset,uint32_t count,const uint8_t *data,size_t len,uint32_t *next);
uint32_t output_start(uint32_t id);
uint32_t output_rate(uint32_t rate,uint32_t *actual_div);
uint32_t output_abort(uint32_t id);
#endif
