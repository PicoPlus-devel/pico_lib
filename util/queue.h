/*
 * author : Shuichi TAKANO
 * since  : Fri Jun 25 2021 04:00:28
 */
#ifndef _25D39DD1_F134_63AD_3D0E_530B55A72531
#define _25D39DD1_F134_63AD_3D0E_530B55A72531

#include "spinlock.h"
#include <hardware/sync.h>
#include <memory>
#include <utility>
#include <stddef.h>
#include <pico.h>

namespace util
{
    // Fixed-capacity FIFO shared by the two cores, used by the DVI driver for its
    // line and TMDS buffer queues. One implementation for RP2040 and RP2350.
    //
    // The elements live in a ring (head/tail/count), so no operation moves the
    // queue. The RP2040 used to keep a std::vector and pop with erase(begin()):
    // a memmove of the whole queue, called in flash, while the spin lock held
    // the interrupts off. With a deep line pool (48 buffers in pico-peanutGB) an
    // XIP cache miss there delayed core1's DMA interrupt past the per-scanline
    // control-block reload, the three TMDS lanes ran into each other's lists and
    // the picture froze for good. Whether it happened depended on where the code
    // landed in flash.
    //
    // Everything that runs under the lock is inlined and calls nothing: the ring
    // wraps with a compare instead of %, which on the RP2040 would be a call to
    // the divider routines.
    template <class T>
    class Queue
    {
        // Protects head_, tail_, count_ and the slots.
        SpinLock spinlock_;
        std::unique_ptr<T[]> storage_;
        size_t capacity_;
        size_t head_ = 0;  // next element to pop
        size_t tail_ = 0;  // next slot to push
        size_t count_ = 0; // valid elements

        __attribute__((always_inline)) size_t next(size_t i) const
        {
            return i + 1 == capacity_ ? 0 : i + 1;
        }

    public:
        Queue(size_t n = 0) : storage_(new T[n]()), capacity_(n) {}

        size_t capacity() const { return capacity_; }

        __attribute__((always_inline)) size_t size()
        {
            SpinLockGuard lock(spinlock_);
            return count_;
        }

        __attribute__((always_inline)) bool empty()
        {
            SpinLockGuard lock(spinlock_);
            return count_ == 0;
        }

        // The element deque() would return; the queue must not be empty.
        __attribute__((always_inline)) const T &peek()
        {
            SpinLockGuard lock(spinlock_);
            return storage_[head_];
        }

        // Returns false, and drops v, when the queue is full.
        __attribute__((always_inline)) bool enque(T &&v)
        {
            bool ok = false;
            {
                SpinLockGuard lock(spinlock_);
                if (count_ < capacity_)
                {
                    storage_[tail_] = std::move(v);
                    tail_ = next(tail_);
                    ++count_;
                    ok = true;
                }
            }
            if (ok)
            {
                __sev();
            }
            return ok;
        }

        // Non-blocking: returns true and moves the element to out when there is one.
        __attribute__((always_inline)) bool tryDeque(T &out)
        {
            SpinLockGuard lock(spinlock_);
            if (!count_)
            {
                return false;
            }
            out = std::move(storage_[head_]);
            head_ = next(head_);
            --count_;
            return true;
        }

        // Blocking. A non-zero spinLimit panics after that many empty polls,
        // to find a stall while debugging; 0 waits forever.
        __attribute__((always_inline)) T deque(uint32_t spinLimit = 0)
        {
            uint32_t spins = 0;
            while (true)
            {
                {
                    SpinLockGuard lock(spinlock_);
                    if (count_)
                    {
                        T r = std::move(storage_[head_]);
                        head_ = next(head_);
                        --count_;
                        return r;
                    }
                }
                if (spinLimit && ++spins > spinLimit)
                {
                    panic("Queue::deque timeout (capacity=%u)\n", (unsigned)capacity_);
                }
                __wfe();
            }
        }

        void waitUntilContentAvailable(uint32_t spinLimit = 0)
        {
            uint32_t spins = 0;
            while (true)
            {
                {
                    SpinLockGuard lock(spinlock_);
                    if (count_)
                    {
                        return;
                    }
                }
                if (spinLimit && ++spins > spinLimit)
                {
                    panic("Queue::wait timeout (capacity=%u)\n", (unsigned)capacity_);
                }
                __wfe();
            }
        }
    };
}

#endif /* _25D39DD1_F134_63AD_3D0E_530B55A72531 */
