#pragma once
#include <cstddef>
#include <concepts>


namespace hal {

    /**
     * Represents possible GPIO pin configurations.
     */
    enum class PinMode {
        Input,
        Output,
    };


    /**
     * Generic requirements definition for a static GPIO driver.
     * The concept approach eliminates vtable lookups in concrete driver class implementations.
     * Requires static implementation as the interface shall be stateless, i.e. the state living in the hardware.
     */
    template <typename T>
    concept GpioDriverLike = requires(size_t p, PinMode m, bool v) {
        // Must have an init method which takes pin and mode.
        { T::init(p, m) } -> std::same_as<void>;

        { T::setMode(p, m) } -> std::same_as<void>;

        // Must have read and write methods.
        { T::read(p) } -> std::same_as<bool>;
        { T::write(p, v) } -> std::same_as<void>;
    };


    /**
     * Represents a generic GPIO pin.
     */
    template <GpioDriverLike Driver, size_t Pin, PinMode Mode>
    class GpioPin {
    public:
        static void init(void) {
            Driver::init(Pin, Mode);
        }

        bool read(void) {
            return Driver::read(Pin);
        }

        void setHigh(void) {
            Driver::write(Pin, true);
        }

        void setLow(void) {
            Driver::write(Pin, false);
        }

        void setMode(PinMode mode) {
            Driver::setMode(Pin, mode);
        }
    };


    /**
     * Requirements definition directly satisfied by the `GpioPin` class above.
     * Used to pass instances of `GpioPin` as template parameter to other templates.
     */
    template <typename T>
    concept GpioPinLike = requires(T t, PinMode m) {
        { T::init() } -> std::same_as<void>;
        { t.read() } -> std::same_as<bool>;
        { t.setHigh() } -> std::same_as<void>;
        { t.setLow() } -> std::same_as<void>;
        { t.setMode(m) } -> std::same_as<void>;
    };

}
