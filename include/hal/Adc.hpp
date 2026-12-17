#pragma once
#include <concepts>
#include <cstdint>

namespace hal {

template <typename D>
concept AdcDriverLike = requires {
    // Must define an unsigned raw sample type.
    typename D::RawType;
    requires std::unsigned_integral<typename D::RawType>;

    // Must provide initialization and raw sample reading.
    { D::init() } -> std::same_as<void>;
    { D::readRaw() } -> std::same_as<typename D::RawType>;
};

/**
 * Represents a generic ADC with raw and scaled readings.
 * `ScaleNum` and `ScaleDen` define a rational scale factor applied to each raw
 * sample: `readCalibrated()` returns `raw * ScaleNum / ScaleDen` as a `double`.
 * The denominator must be greater than zero. Choose the ratio to convert the
 * driver's unsigned `RawType` sample into the desired calibrated units.
 */
template <AdcDriverLike Driver, std::uint32_t ScaleNum, std::uint32_t ScaleDen = 1> requires (ScaleDen > 0)
class Adc {
public:
    /** The type of the raw ADC sample. Defined through the type definition in the `Driver`. */
    using Raw = typename Driver::RawType;

    static void init(void) {
        Driver::init();
    }

    static Raw readRaw(void) {
        return Driver::readRaw();
    }

    static double readCalibrated(void) {
        // TODO: Consider offset calibration when a use case requires it.
        return static_cast<double>(readRaw()) * ScaleNum / ScaleDen;
    }
};

} // namespace hal
