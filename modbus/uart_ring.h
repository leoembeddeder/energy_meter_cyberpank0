#ifndef __UART_RING_H__
#define __UART_RING_H__


#include <stddef.h>
#include <stdint.h>

#define CIRCULAR_BUFFER_SIZE 512

// To avoid having to deal with strange cases like CIRCULAR_BUFFER_SIZE <= 2
// where there is capacity for at most one element, a minimum size of 8
// is required by design.
#define CIRCULAR_BUFFER_MIN_SIZE 8
#if CIRCULAR_BUFFER_SIZE < CIRCULAR_BUFFER_MIN_SIZE
#error CIRCULAR_BUFFER_SIZE must be at least CIRCULAR_BUFFER_MIN_SIZE
#endif

/// head/tail indices are stored as uint16_t so size cannot exceed 64k
#define CIRCULAR_BUFFER_MAX_SIZE 65536
#if CIRCULAR_BUFFER_SIZE > CIRCULAR_BUFFER_MAX_SIZE
#error CIRCULAR_BUFFER_SIZE cannot exceed CIRCULAR_BUFFER_MAX_SIZE
#endif


/// Core data structure to track the state of the circular buffer
/// When head and tail are equal the buffer is considered empty.
/// Thus the capacity is actually one less than the array size,
/// and the buffer is full when incrementing tail would make
/// it equal to head (after accounting for wrap-around).
typedef struct
{
    /// index of next array element to be read/consumed
    uint16_t head;
    /// index of next array element to be written/produced
    uint16_t tail;
    /// storage for elements in circular buffer
    uint8_t array[CIRCULAR_BUFFER_SIZE];
}circular_buffer;




void cb_init(volatile circular_buffer * const cb);

int8_t cb_is_empty(const volatile circular_buffer * const cb);

int8_t cb_is_full(const volatile circular_buffer * const cb);

int32_t cb_available(const volatile circular_buffer * const cb);

uint8_t cb_peek(const volatile circular_buffer * const cb);

uint8_t cb_consume(volatile circular_buffer * const cb);

int8_t cb_produce(volatile circular_buffer * const cb, const uint8_t x);

int8_t cb_unproduce(volatile circular_buffer * const cb);


#endif


