#include "sil/alloc_guard.hpp"

#include <unistd.h>

#include <atomic>
#include <cstdlib>
#include <cstring>
#include <new>

// Built with SIL_ALLOC_GUARD_HOOKS=0 in sanitizer builds, whose runtime owns operator new/delete; the API
// below still links, but nothing is counted.
#ifndef SIL_ALLOC_GUARD_HOOKS
#define SIL_ALLOC_GUARD_HOOKS 1
#endif

namespace sil::alloc_guard {

namespace {

std::atomic<bool> g_init_complete{false};
std::atomic<bool> g_abort_on_violation{true};
std::atomic<std::uint64_t> g_violations{0};
std::atomic<std::uint64_t> g_init_allocations{0};
thread_local int t_flight_depth = 0;

#if SIL_ALLOC_GUARD_HOOKS
void on_allocation() {
    if (t_flight_depth == 0) {
        return;
    }
    if (!g_init_complete.load(std::memory_order_relaxed)) {
        g_init_allocations.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    g_violations.fetch_add(1, std::memory_order_relaxed);
    if (g_abort_on_violation.load(std::memory_order_relaxed)) {
        static const char kMessage[] = "alloc_guard: heap allocation in flight code after init_complete\n";
        const auto ignored = write(STDERR_FILENO, kMessage, std::strlen(kMessage));
        static_cast<void>(ignored);
        std::abort();
    }
}

void* allocate(std::size_t size) {
    on_allocation();
    void* memory = std::malloc(size == 0 ? 1 : size);
    if (memory == nullptr) {
        throw std::bad_alloc();
    }
    return memory;
}

void* allocate_aligned(std::size_t size, std::align_val_t alignment) {
    on_allocation();
    void* memory = nullptr;
    const auto align = static_cast<std::size_t>(alignment);
    if (posix_memalign(&memory, align < sizeof(void*) ? sizeof(void*) : align, size == 0 ? 1 : size) != 0) {
        throw std::bad_alloc();
    }
    return memory;
}
#endif

}

void set_init_complete() {
    g_init_complete.store(true);
}
bool init_complete() {
    return g_init_complete.load();
}
std::uint64_t violations() {
    return g_violations.load();
}
std::uint64_t init_allocations() {
    return g_init_allocations.load();
}
void set_abort_on_violation(bool abort_on_violation) {
    g_abort_on_violation.store(abort_on_violation);
}

FlightScope::FlightScope() {
    ++t_flight_depth;
}
FlightScope::~FlightScope() {
    --t_flight_depth;
}

}

#if SIL_ALLOC_GUARD_HOOKS
void* operator new(std::size_t size) {
    return sil::alloc_guard::allocate(size);
}
void* operator new[](std::size_t size) {
    return sil::alloc_guard::allocate(size);
}
void* operator new(std::size_t size, std::align_val_t alignment) {
    return sil::alloc_guard::allocate_aligned(size, alignment);
}
void* operator new[](std::size_t size, std::align_val_t alignment) {
    return sil::alloc_guard::allocate_aligned(size, alignment);
}
void operator delete(void* memory) noexcept {
    std::free(memory);
}
void operator delete[](void* memory) noexcept {
    std::free(memory);
}
void operator delete(void* memory, std::size_t) noexcept {
    std::free(memory);
}
void operator delete[](void* memory, std::size_t) noexcept {
    std::free(memory);
}
void operator delete(void* memory, std::align_val_t) noexcept {
    std::free(memory);
}
void operator delete[](void* memory, std::align_val_t) noexcept {
    std::free(memory);
}
void operator delete(void* memory, std::size_t, std::align_val_t) noexcept {
    std::free(memory);
}
void operator delete[](void* memory, std::size_t, std::align_val_t) noexcept {
    std::free(memory);
}
#endif
