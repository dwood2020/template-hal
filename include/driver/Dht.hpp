#pragma once
#include <array>
#include <chrono>
#include "hal/Gpio.hpp"
#include "hal/Clock.hpp"

#include <cstdio>


/**
 * DHT sensor data reading.
 */
struct DhtReading {
    float relativeHumidity;
    float temperature;
};


/**
 * Result codes for the sensor polling operation.
 */
enum class DhtResult {
    Ok = 0,
    NotConnected,
    Timeout,
    ChecksumMismatch
};


/**
 * DHT sensor type options.
 */
enum class DhtType {
    Dht11,
    Dht22
};


/**
 * Represents a generic DHT driver.
 * \tparam P `GpioPin` instance.
 * \tparam C `Clock` instance.
 * \tparam T DHT sensor type specification (DHT-11 or DHT-22).
 */
template <hal::GpioPinLike P, hal::ClockLike C, DhtType T>
class Dht {
private:
    P pin;

public:
    /**
     * Poll sensor.
     * \param [out] values Read values from sensor.
     * \return Result code, see enum `DhtResult`.
     */
    DhtResult poll(DhtReading& values);

private:
    template <typename Rep, typename Period>
    bool waitForPinState(bool state, std::chrono::duration<Rep, Period> timeout, C::time_point* tp = nullptr);

    void requestData(void);
    size_t measureHighDeltaUs(void);
    uint8_t calculateChecksum(const std::array<uint8_t, 5>& bytes);
    void decodeValues(const std::array<uint8_t, 5>& bytes, DhtReading& values);
};


template <hal::GpioPinLike P, hal::ClockLike C, DhtType T>
inline DhtResult Dht<P, C, T>::poll(DhtReading& values) {
    C clock;

    // Data line must be pulled high if properly connected.
    if (pin.read() != true) {
        printf("DHT not connected\n");
        return DhtResult::NotConnected;
    }

    // Request data
    requestData();

    // Wait until sensor pulls line low.
    if (!waitForPinState(false, std::chrono::seconds(1))) {
        printf("tout 1\n");
        return DhtResult::Timeout;
    }

    // Wait for start signal
    if (!waitForPinState(true, std::chrono::seconds(1))) {
        printf("tout 2\n");
        return DhtResult::Timeout;
    }
    if (!waitForPinState(false, std::chrono::seconds(1))) {
        printf("tout 3\n");
        return DhtResult::Timeout;
    }

    // Get 40 high pulse deltas.
    std::array<size_t, 40> deltas = { 0 };
    for (size_t i = 0; i < 40; i++) {
        const size_t dtUs = measureHighDeltaUs();
        deltas[i] = dtUs;
    }

    // Decode deltas to bytes.
    constexpr size_t tThresholdUs = (26 + ((70 - 28)  / 2));    // Threshold based on protocol: 70us high = 1, 26-28us high = 0.

    std::array<uint8_t, 5> dataBytes = { 0 };
    for (size_t i = 0; i < deltas.size(); i++) {
        const size_t& d = deltas[i];
        const size_t iByte = i / static_cast<size_t>(8);
        uint8_t& byte = dataBytes[iByte];

        if (d > tThresholdUs) {
            // 1
            byte |= static_cast<uint8_t>(1u << (7 - (i % 8)));
        }
        else {
            // 0 - redundant operation
        }
    }

    // Verify against checksum.
    const uint8_t checksum = calculateChecksum(dataBytes);
    if (checksum != dataBytes[4]) {
        return DhtResult::ChecksumMismatch;
    }

    // Decode values.
    decodeValues(dataBytes, values);

    return DhtResult::Ok;
}


template <hal::GpioPinLike P, hal::ClockLike C, DhtType T>
template <typename Rep, typename Period>
inline bool Dht<P, C, T>::waitForPinState(bool state, std::chrono::duration<Rep, Period> timeout, typename C::time_point* tp) {
    const auto start = C::now();
    const auto deadline = start + timeout;

    while (true) {
        const auto now = C::now();

        if (pin.read() == state) {
            if (tp) {
                *tp = now;
            }
            return true;
        }

        if (now >= deadline) {
            break;
        }
    }
    return false;
}


template <hal::GpioPinLike P, hal::ClockLike C, DhtType T>
inline void Dht<P, C, T>::requestData(void) {
    C clock;

    pin.setMode(hal::PinMode::Output);
    pin.setLow();
    clock.waitFor(std::chrono::milliseconds(20));
    pin.setMode(hal::PinMode::Input);
}


template <hal::GpioPinLike P, hal::ClockLike C, DhtType T>
inline size_t Dht<P, C, T>::measureHighDeltaUs(void) {

    typename C::time_point start;
    typename C::time_point stop;
    if (!waitForPinState(true, std::chrono::milliseconds(200), &start)) {
        printf("measure tout0\n");
        return 0;
    }
    if (!waitForPinState(false, std::chrono::microseconds(200), &stop)) {
        printf("measure tout1\n");
        return 0;
    }

    const auto delta = stop - start;
    const size_t deltaUs = std::chrono::duration_cast<std::chrono::microseconds>(delta).count();
    return deltaUs;
}


template <hal::GpioPinLike P, hal::ClockLike C, DhtType T>
inline uint8_t Dht<P, C, T>::calculateChecksum(const std::array<uint8_t, 5>& bytes) {
    size_t checksum = 0;
    for (size_t i = 0; i < 4; i++) {
        checksum += bytes[i];
    }
    checksum &= 0xFFu;
    return static_cast<uint8_t>(checksum);
}


template <hal::GpioPinLike P, hal::ClockLike C, DhtType T>
inline void Dht<P, C, T>::decodeValues(const std::array<uint8_t, 5>& bytes, DhtReading& values) {

    if (T == DhtType::Dht22) {
        // DHT-22
        const uint16_t humidityRaw = (static_cast<uint16_t>(bytes[0]) << 8) + bytes[1];
        values.relativeHumidity = static_cast<float>(humidityRaw) / 10.0f;

        const uint8_t tempUpperRaw = bytes[2] & 0x7Fu;
        const uint8_t tempLowerRaw = bytes[3];
        const uint16_t tempRaw = (static_cast<uint16_t>(tempUpperRaw) << 8) + tempLowerRaw;
        const bool signBitSet = (bytes[2] & 0x80u) != 0;
        const float sign = (signBitSet) ? -1.0f : 1.0f;
        values.temperature = sign * static_cast<float>(tempRaw) / 10.0f;
    }
    else {
        // DHT-11
        const float humidityInt = static_cast<float>(bytes[0]);
        const float humidityDec = static_cast<float>(bytes[1]) / 10.0f;
        values.relativeHumidity = humidityInt + humidityDec;

        const float tempInt = static_cast<float>(bytes[2]);
        const float tempDec = static_cast<float>(bytes[3]) / 10.0f;
        values.temperature = tempInt + tempDec;
    }
}
