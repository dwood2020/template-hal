/**
 * This example separates the HAL clock interface from its host implementation:
 * HostClock provides the types and operations required by hal::Clock's clock
 * source concept, while delegating timekeeping and sleeping to the C++ standard
 * library's steady clock. Its time_point is bound to HostClock; now() adapts the
 * steady clock's elapsed duration, and waitUntil() converts back to a steady
 * clock time point for sleep_until(). hal::Clock<HostClock> then exposes the
 * source through the HAL API, including waitFor(). main() uses that API to wait
 * and report the elapsed time.
 */
#include "hal/Clock.hpp"

#include <chrono>
#include <iostream>
#include <thread>

/**
 * Adapts std::chrono::steady_clock and satisfies the C++ clock concept required by hal::Clock. 
 */
class HostClock final {
public:
    using rep = std::chrono::steady_clock::rep;
    using period = std::chrono::steady_clock::period;
    using duration = std::chrono::steady_clock::duration;
    using time_point = std::chrono::time_point<HostClock, duration>;

    static constexpr bool is_steady = std::chrono::steady_clock::is_steady;

    static time_point now(void) noexcept {
        return time_point{std::chrono::steady_clock::now().time_since_epoch()};
    }

    static void waitUntil(time_point t) noexcept {
        std::this_thread::sleep_until(std::chrono::steady_clock::time_point{t.time_since_epoch()});
    }
};


int main(void) {
    using Clock = hal::Clock<HostClock>;

    const auto start = Clock::now();
    Clock::waitFor(std::chrono::milliseconds{100});

    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start);
    std::cout << "Waited for " << elapsed.count() << " ms\n";
    return 0;
}
