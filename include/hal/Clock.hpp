#pragma once
#include <concepts>
#include <chrono>


namespace hal {

    /**
     * Requirements definition for a clock source class implementation.
     */
    template <typename T>
    concept ClockSourceLike = requires(T::time_point t) {
        // Required nested member types, see https://cplusplus.com/reference/chrono/time_point/
        typename T::rep;
        typename T::period;
        typename T::duration;
        typename T::time_point;

        { T::is_steady } -> std::convertible_to<bool>;

        { T::now() } -> std::same_as<std::chrono::time_point<T>>;

        // Low-level wait until method, waits until given time point. 
        // Possibly performs a low-power sleep.
        { T::waitUntil(t) } -> std::same_as<void>;

        // TODO: Require `busyWaitUntil()`
    };


    /**
     * Represents a generic clock.
     */
    template <ClockSourceLike CS>
    class Clock {
    public:
        // Alias types to expose the clock source's types.
        using time_point = typename CS::time_point;
        using duration = typename CS::duration;
        static constexpr bool is_steady = CS::is_steady;

        static typename CS::time_point now(void) noexcept {
            return CS::now();
        }

        static void waitUntil(typename CS::time_point t) {
            CS::waitUntil(t);
        }

        static void waitFor(typename CS::duration dt) {
            waitUntil(now() + dt);
        }
    };


    /**
     * Requirements definition directly satisfied by `Clock`.
     * Used to pass instances of `Clock` as template parameter to other templates.
     */
    template <typename T>
    concept ClockLike = requires(typename T::time_point tp, typename T::duration d) {
        typename T::time_point;
        typename T::duration;

        { T::now() } -> std::same_as<typename T::time_point>;
        // { T::now() } -> std::same_as<std::chrono::time_point<T>>;
        { T::waitUntil(tp) } -> std::same_as<void>;
        { T::waitFor(d) } -> std::same_as<void>;
    };
}
