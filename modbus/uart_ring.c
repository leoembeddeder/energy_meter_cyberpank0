#ifndef BUFFER_H
#define BUFFER_H

#include "uart_ring.h"

/// Simple implementation of a circular buffer data structure.
/// Note that this implementation is not designed to be thread-safe.
/// e.g., when an item is being added/produced the head index will change,
/// and similarly the tail index will change when an item is removed/consumed.
/// So any operations that depend on either of those values
/// (e.g. cb_is_empty compares head & tail)
/// needs to ensure that they do not change during that operation.






/// Sets head, tail, and all storage elements to zero so that
/// the data structure is ready to be used
/// (i.e., initializes to predetermined unambiguous empty state).
/// Caller must ensure exclusive access (place within critical section).
void cb_init(volatile circular_buffer * const cb)
{
    cb->head = 0;
    cb->tail = 0;
    for (uint16_t i=0; i < CIRCULAR_BUFFER_SIZE; i++)
        cb->array[i] = 0;
}


/// Returns whether or not the circular buffer is empty
/// (has no unconsumed values available to ready).
int8_t cb_is_empty(const volatile circular_buffer * const cb)
{
    return cb->head == cb->tail ? 1 : 0;
}


/// Returns whether or not the circular buffer is full
/// (has no available capacity).
int8_t cb_is_full(const volatile circular_buffer * const cb)
{
    size_t temp_tail = cb->tail + 1;
    if (temp_tail >= CIRCULAR_BUFFER_SIZE)
        temp_tail = 0;
    // Would this hypothetical new tail index reach the head index (overflow case)?
    return cb->head == temp_tail ? 1 : 0;
}

/// Returns the number of elements ready to be consumed.
/// @param cb pointer to circular buffer structure to examine.
/// @retval Number of elements currently enqueued in the circular buffer.
int32_t cb_available(const volatile circular_buffer * const cb)
{
    // 3 cases to consider:
    //   * head < tail  (normal: n = tail - head)
    //   * head == tail (empty: n = 0, special case of "normal")
    //   * head > tail (head wrapped: n = tail + (CIRCULAR_BUFFER_SIZE - head))
    int32_t n = cb->tail;
    n -= cb->head;
    if (n < 0)
    {
        n += CIRCULAR_BUFFER_SIZE;
    }
    return n;
}



/// Returns the oldest unconsumed value without consuming it.
/// It is the caller's responsibility to properly handle the case of an empty buffer.
/// @retval oldest unconsumed value or, if the buffer is empty, the most-recently consumed value.
uint8_t cb_peek(const volatile circular_buffer * const cb)
{
    return cb->array[cb->head];
}


/// Returns the oldest unconsumed value and consumes it (makes its storage space available).
/// It is the caller's responsibility to properly handle the case of an empty buffer.
/// @retval oldest unconsumed value or, if the buffer is empty, the most-recently consumed value.
uint8_t cb_consume(volatile circular_buffer * const cb)
{
    uint8_t retval = cb_peek(cb);
    if (!cb_is_empty(cb))
    {
        uint16_t new_head = cb->head + 1;
        if (new_head >= CIRCULAR_BUFFER_SIZE)
        {
            cb->head = 0;
        }
        else
        {
            cb->head = new_head;
        }
    }
    return retval;
}


/// Appends new value to the end of the circular buffer.
/// @param cb pointer to circular buffer structure to which a new element should be added
/// @param x new element to insert into the circular buffer
/// @retval 0 if new element was added successfully, otherwise 1
int8_t cb_produce(volatile circular_buffer * const cb, const uint8_t x)
{
    int8_t retval;
    if (!cb_is_full(cb))
    {
        retval = 0;
        uint16_t local_tail = cb->tail;
        cb->array[local_tail] = x;
        local_tail++;
        if (local_tail >= CIRCULAR_BUFFER_SIZE)
        {
            cb->tail = 0;
        }
        else
        {
            cb->tail = local_tail;
        }
    }
    else
    {
        retval = 1;
    }

    return retval;
}


/// Reverses the cb_produce operation.
/// @param cb pointer to circular buffer structure to which a new element should be added
/// @retval 0 if most recently added element was removed successfully, otherwise 1 (e.g., if buffer was empty)
int8_t cb_unproduce(volatile circular_buffer * const cb)
{
    int8_t retval;
    if (!cb_is_empty(cb))
    {
        retval = 0;
        int32_t local_tail = cb->tail;
        local_tail--;
        // Account for "wrap-around"
        if (local_tail < 0)
        {
            cb->tail = CIRCULAR_BUFFER_SIZE - 1;
        }
        else
        {
            cb->tail = (uint16_t)local_tail;
        }
    }
    else
    {
        retval = 1;
    }

    return retval;
}

#endif //BUFFER_H