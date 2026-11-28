#pragma once

#include <cstdint>

namespace sil::alloc_guard {

void set_init_complete();
[[nodiscard]] bool init_complete();

[[nodiscard]] std::uint64_t violations();

[[nodiscard]] std::uint64_t init_allocations();

void set_abort_on_violation(bool abort_on_violation);

class FlightScope {
public:
    FlightScope();
    ~FlightScope();
    FlightScope(const FlightScope&) = delete;
    FlightScope& operator=(const FlightScope&) = delete;
};

}
