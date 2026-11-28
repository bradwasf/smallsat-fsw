#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include "sil/alloc_guard.hpp"

namespace guard = sil::alloc_guard;

namespace {

void allocate_something() {
    volatile std::size_t size = 64;
    std::vector<int> values(size);
    values[0] = 1;
    volatile int sink = values[0];
    static_cast<void>(sink);
}

}

TEST(AllocGuard, CountsBeforeLatchAndAbortsAfter) {
    ASSERT_FALSE(guard::init_complete());

    const std::uint64_t before = guard::init_allocations();
    {
        const guard::FlightScope scope;
        allocate_something();
    }
    EXPECT_GT(guard::init_allocations(), before);
    EXPECT_EQ(guard::violations(), 0U);

    guard::set_init_complete();
    ASSERT_TRUE(guard::init_complete());

    allocate_something();
    EXPECT_EQ(guard::violations(), 0U);

    EXPECT_DEATH(
        {
            const guard::FlightScope scope;
            allocate_something();
        },
        "heap allocation in flight code after init_complete");

    guard::set_abort_on_violation(false);
    {
        const guard::FlightScope scope;
        allocate_something();
    }
    EXPECT_GT(guard::violations(), 0U);
    guard::set_abort_on_violation(true);
}
