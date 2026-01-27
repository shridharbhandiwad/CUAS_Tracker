/**
 * @file memory_pool.hpp
 * @brief Pre-allocated memory pools for real-time safe operation
 * 
 * Provides lock-free, fixed-size memory pools to avoid heap allocations
 * in the hot path of the tracker pipeline.
 * 
 * @copyright Defense-grade CUAS Radar Tracker System
 */

#ifndef CUAS_TRACKER_CORE_MEMORY_POOL_HPP
#define CUAS_TRACKER_CORE_MEMORY_POOL_HPP

#include <array>
#include <atomic>
#include <cstddef>
#include <memory>
#include <new>
#include <type_traits>
#include <vector>

namespace cuas {
namespace tracker {

//=============================================================================
// LOCK-FREE FIXED-SIZE MEMORY POOL
//=============================================================================

/**
 * @brief Lock-free memory pool with pre-allocated fixed-size blocks
 * 
 * Thread-safe for concurrent allocate/deallocate operations.
 * Uses a lock-free stack for the free list.
 * 
 * @tparam T Type of objects to pool
 * @tparam CAPACITY Maximum number of objects
 */
template<typename T, size_t CAPACITY>
class MemoryPool {
public:
    MemoryPool() {
        // Initialize storage
        storage_.resize(CAPACITY);
        
        // Build free list (stack, LIFO)
        for (size_t i = 0; i < CAPACITY; ++i) {
            free_list_[i].store(static_cast<int>(i + 1), std::memory_order_relaxed);
        }
        free_list_[CAPACITY - 1].store(-1, std::memory_order_relaxed);  // End marker
        head_.store(0, std::memory_order_release);
        allocated_count_.store(0, std::memory_order_relaxed);
    }
    
    ~MemoryPool() = default;
    
    // Non-copyable, non-movable
    MemoryPool(const MemoryPool&) = delete;
    MemoryPool& operator=(const MemoryPool&) = delete;
    MemoryPool(MemoryPool&&) = delete;
    MemoryPool& operator=(MemoryPool&&) = delete;
    
    /**
     * @brief Allocate an object from the pool
     * 
     * @tparam Args Constructor argument types
     * @param args Arguments to forward to T's constructor
     * @return Pointer to constructed object, or nullptr if pool exhausted
     */
    template<typename... Args>
    T* allocate(Args&&... args) {
        int idx = head_.load(std::memory_order_acquire);
        
        while (idx >= 0) {
            int next = free_list_[idx].load(std::memory_order_relaxed);
            
            if (head_.compare_exchange_weak(idx, next,
                                           std::memory_order_release,
                                           std::memory_order_acquire)) {
                // Successfully got a slot
                allocated_count_.fetch_add(1, std::memory_order_relaxed);
                
                // Construct object in-place
                T* ptr = &storage_[idx];
                new (ptr) T(std::forward<Args>(args)...);
                return ptr;
            }
            // CAS failed, idx now has updated head, retry
        }
        
        return nullptr;  // Pool exhausted
    }
    
    /**
     * @brief Return an object to the pool
     * 
     * @param ptr Pointer previously returned by allocate()
     */
    void deallocate(T* ptr) {
        if (!ptr) return;
        
        // Call destructor
        ptr->~T();
        
        // Calculate index
        size_t idx = static_cast<size_t>(ptr - storage_.data());
        if (idx >= CAPACITY) {
            return;  // Invalid pointer, ignore
        }
        
        // Push back onto free list
        int old_head = head_.load(std::memory_order_relaxed);
        do {
            free_list_[idx].store(old_head, std::memory_order_relaxed);
        } while (!head_.compare_exchange_weak(old_head, static_cast<int>(idx),
                                              std::memory_order_release,
                                              std::memory_order_relaxed));
        
        allocated_count_.fetch_sub(1, std::memory_order_relaxed);
    }
    
    /**
     * @brief Get number of currently allocated objects
     */
    size_t allocatedCount() const {
        return allocated_count_.load(std::memory_order_relaxed);
    }
    
    /**
     * @brief Get number of available slots
     */
    size_t availableCount() const {
        return CAPACITY - allocated_count_.load(std::memory_order_relaxed);
    }
    
    /**
     * @brief Check if pool is exhausted
     */
    bool empty() const {
        return head_.load(std::memory_order_acquire) < 0;
    }
    
    /**
     * @brief Get pool capacity
     */
    static constexpr size_t capacity() { return CAPACITY; }

private:
    std::vector<T> storage_;
    std::array<std::atomic<int>, CAPACITY> free_list_{};
    std::atomic<int> head_{-1};
    std::atomic<size_t> allocated_count_{0};
};

//=============================================================================
// OBJECT POOL WITH SMART POINTER INTEGRATION
//=============================================================================

/**
 * @brief RAII wrapper for pooled objects
 * 
 * Automatically returns object to pool when wrapper is destroyed.
 */
template<typename T, size_t CAPACITY>
class PooledPtr {
public:
    using Pool = MemoryPool<T, CAPACITY>;
    
    PooledPtr() : ptr_(nullptr), pool_(nullptr) {}
    
    PooledPtr(T* ptr, Pool* pool) : ptr_(ptr), pool_(pool) {}
    
    ~PooledPtr() {
        reset();
    }
    
    // Move-only semantics
    PooledPtr(const PooledPtr&) = delete;
    PooledPtr& operator=(const PooledPtr&) = delete;
    
    PooledPtr(PooledPtr&& other) noexcept
        : ptr_(other.ptr_), pool_(other.pool_) {
        other.ptr_ = nullptr;
        other.pool_ = nullptr;
    }
    
    PooledPtr& operator=(PooledPtr&& other) noexcept {
        if (this != &other) {
            reset();
            ptr_ = other.ptr_;
            pool_ = other.pool_;
            other.ptr_ = nullptr;
            other.pool_ = nullptr;
        }
        return *this;
    }
    
    T* get() const { return ptr_; }
    T& operator*() const { return *ptr_; }
    T* operator->() const { return ptr_; }
    explicit operator bool() const { return ptr_ != nullptr; }
    
    void reset() {
        if (ptr_ && pool_) {
            pool_->deallocate(ptr_);
        }
        ptr_ = nullptr;
        pool_ = nullptr;
    }
    
    T* release() {
        T* tmp = ptr_;
        ptr_ = nullptr;
        pool_ = nullptr;
        return tmp;
    }

private:
    T* ptr_;
    Pool* pool_;
};

//=============================================================================
// PRE-ALLOCATED VECTOR (FIXED CAPACITY)
//=============================================================================

/**
 * @brief Vector with pre-allocated storage and no reallocation
 * 
 * Useful for collections that need bounded, predictable memory.
 */
template<typename T, size_t CAPACITY>
class FixedVector {
public:
    using value_type = T;
    using iterator = T*;
    using const_iterator = const T*;
    
    FixedVector() : size_(0) {
        data_ = reinterpret_cast<T*>(storage_.data());
    }
    
    ~FixedVector() {
        clear();
    }
    
    // Allow copy and move
    FixedVector(const FixedVector& other) : size_(0) {
        data_ = reinterpret_cast<T*>(storage_.data());
        for (size_t i = 0; i < other.size_; ++i) {
            push_back(other[i]);
        }
    }
    
    FixedVector& operator=(const FixedVector& other) {
        if (this != &other) {
            clear();
            for (size_t i = 0; i < other.size_; ++i) {
                push_back(other[i]);
            }
        }
        return *this;
    }
    
    FixedVector(FixedVector&& other) noexcept : size_(0) {
        data_ = reinterpret_cast<T*>(storage_.data());
        for (size_t i = 0; i < other.size_; ++i) {
            push_back(std::move(other[i]));
        }
        other.clear();
    }
    
    FixedVector& operator=(FixedVector&& other) noexcept {
        if (this != &other) {
            clear();
            for (size_t i = 0; i < other.size_; ++i) {
                push_back(std::move(other[i]));
            }
            other.clear();
        }
        return *this;
    }
    
    template<typename... Args>
    bool emplace_back(Args&&... args) {
        if (size_ >= CAPACITY) return false;
        new (&data_[size_]) T(std::forward<Args>(args)...);
        ++size_;
        return true;
    }
    
    bool push_back(const T& value) {
        return emplace_back(value);
    }
    
    bool push_back(T&& value) {
        return emplace_back(std::move(value));
    }
    
    void pop_back() {
        if (size_ > 0) {
            --size_;
            data_[size_].~T();
        }
    }
    
    void clear() {
        for (size_t i = 0; i < size_; ++i) {
            data_[i].~T();
        }
        size_ = 0;
    }
    
    T& operator[](size_t idx) { return data_[idx]; }
    const T& operator[](size_t idx) const { return data_[idx]; }
    
    T& front() { return data_[0]; }
    const T& front() const { return data_[0]; }
    T& back() { return data_[size_ - 1]; }
    const T& back() const { return data_[size_ - 1]; }
    
    size_t size() const { return size_; }
    bool empty() const { return size_ == 0; }
    bool full() const { return size_ >= CAPACITY; }
    static constexpr size_t capacity() { return CAPACITY; }
    
    iterator begin() { return data_; }
    iterator end() { return data_ + size_; }
    const_iterator begin() const { return data_; }
    const_iterator end() const { return data_ + size_; }
    const_iterator cbegin() const { return data_; }
    const_iterator cend() const { return data_ + size_; }
    
    // Remove element at index (swap with last for O(1))
    void eraseSwap(size_t idx) {
        if (idx < size_) {
            if (idx != size_ - 1) {
                data_[idx] = std::move(data_[size_ - 1]);
            }
            pop_back();
        }
    }

private:
    alignas(T) std::array<std::byte, sizeof(T) * CAPACITY> storage_;
    T* data_;
    size_t size_;
};

//=============================================================================
// THREAD-SAFE QUEUE (SPSC - Single Producer Single Consumer)
//=============================================================================

/**
 * @brief Lock-free SPSC queue for pipeline stages
 * 
 * Optimized for single-producer, single-consumer scenarios common
 * in pipeline architectures.
 */
template<typename T, size_t CAPACITY>
class SPSCQueue {
    static_assert((CAPACITY & (CAPACITY - 1)) == 0, "Capacity must be power of 2");
    
public:
    SPSCQueue() : head_(0), tail_(0) {}
    
    /**
     * @brief Push item to queue
     * @return true if successful, false if queue full
     */
    bool push(const T& item) {
        size_t tail = tail_.load(std::memory_order_relaxed);
        size_t next_tail = (tail + 1) & MASK;
        
        if (next_tail == head_.load(std::memory_order_acquire)) {
            return false;  // Queue full
        }
        
        buffer_[tail] = item;
        tail_.store(next_tail, std::memory_order_release);
        return true;
    }
    
    bool push(T&& item) {
        size_t tail = tail_.load(std::memory_order_relaxed);
        size_t next_tail = (tail + 1) & MASK;
        
        if (next_tail == head_.load(std::memory_order_acquire)) {
            return false;  // Queue full
        }
        
        buffer_[tail] = std::move(item);
        tail_.store(next_tail, std::memory_order_release);
        return true;
    }
    
    /**
     * @brief Pop item from queue
     * @return true if successful, false if queue empty
     */
    bool pop(T& item) {
        size_t head = head_.load(std::memory_order_relaxed);
        
        if (head == tail_.load(std::memory_order_acquire)) {
            return false;  // Queue empty
        }
        
        item = std::move(buffer_[head]);
        head_.store((head + 1) & MASK, std::memory_order_release);
        return true;
    }
    
    /**
     * @brief Check if queue is empty
     */
    bool empty() const {
        return head_.load(std::memory_order_acquire) == 
               tail_.load(std::memory_order_acquire);
    }
    
    /**
     * @brief Get approximate size
     */
    size_t size() const {
        size_t head = head_.load(std::memory_order_acquire);
        size_t tail = tail_.load(std::memory_order_acquire);
        return (tail - head) & MASK;
    }

private:
    static constexpr size_t MASK = CAPACITY - 1;
    
    alignas(64) std::atomic<size_t> head_;  // Cache line aligned
    alignas(64) std::atomic<size_t> tail_;  // Cache line aligned
    std::array<T, CAPACITY> buffer_;
};

//=============================================================================
// THREAD-SAFE QUEUE (MPMC - Multi Producer Multi Consumer)
//=============================================================================

/**
 * @brief Lock-free MPMC queue using array-based bounded queue
 */
template<typename T, size_t CAPACITY>
class MPMCQueue {
    static_assert((CAPACITY & (CAPACITY - 1)) == 0, "Capacity must be power of 2");
    
    struct Cell {
        std::atomic<size_t> sequence;
        T data;
    };
    
public:
    MPMCQueue() : enqueue_pos_(0), dequeue_pos_(0) {
        for (size_t i = 0; i < CAPACITY; ++i) {
            buffer_[i].sequence.store(i, std::memory_order_relaxed);
        }
    }
    
    bool push(const T& item) {
        Cell* cell;
        size_t pos = enqueue_pos_.load(std::memory_order_relaxed);
        
        for (;;) {
            cell = &buffer_[pos & MASK];
            size_t seq = cell->sequence.load(std::memory_order_acquire);
            intptr_t diff = static_cast<intptr_t>(seq) - static_cast<intptr_t>(pos);
            
            if (diff == 0) {
                if (enqueue_pos_.compare_exchange_weak(pos, pos + 1,
                                                       std::memory_order_relaxed)) {
                    break;
                }
            } else if (diff < 0) {
                return false;  // Queue full
            } else {
                pos = enqueue_pos_.load(std::memory_order_relaxed);
            }
        }
        
        cell->data = item;
        cell->sequence.store(pos + 1, std::memory_order_release);
        return true;
    }
    
    bool pop(T& item) {
        Cell* cell;
        size_t pos = dequeue_pos_.load(std::memory_order_relaxed);
        
        for (;;) {
            cell = &buffer_[pos & MASK];
            size_t seq = cell->sequence.load(std::memory_order_acquire);
            intptr_t diff = static_cast<intptr_t>(seq) - static_cast<intptr_t>(pos + 1);
            
            if (diff == 0) {
                if (dequeue_pos_.compare_exchange_weak(pos, pos + 1,
                                                       std::memory_order_relaxed)) {
                    break;
                }
            } else if (diff < 0) {
                return false;  // Queue empty
            } else {
                pos = dequeue_pos_.load(std::memory_order_relaxed);
            }
        }
        
        item = std::move(cell->data);
        cell->sequence.store(pos + CAPACITY, std::memory_order_release);
        return true;
    }
    
    bool empty() const {
        size_t pos = dequeue_pos_.load(std::memory_order_relaxed);
        Cell* cell = const_cast<Cell*>(&buffer_[pos & MASK]);
        size_t seq = cell->sequence.load(std::memory_order_acquire);
        return static_cast<intptr_t>(seq) - static_cast<intptr_t>(pos + 1) < 0;
    }

private:
    static constexpr size_t MASK = CAPACITY - 1;
    
    alignas(64) std::atomic<size_t> enqueue_pos_;
    alignas(64) std::atomic<size_t> dequeue_pos_;
    std::array<Cell, CAPACITY> buffer_;
};

} // namespace tracker
} // namespace cuas

#endif // CUAS_TRACKER_CORE_MEMORY_POOL_HPP
