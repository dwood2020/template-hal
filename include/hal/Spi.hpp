#pragma once
#include <concepts>
#include <cstddef>
#include <cstdint>


namespace hal {

    /**
     * Requirements for a static SPI driver implementation.
     */
    template <typename T>
    concept SpiDriverLike = requires(size_t datarate, const uint8_t* tx, uint8_t* rx, size_t n) {
        // Must have an init method which takes the datarate (baudrate).
        { T::init(datarate) } -> std::same_as<void>;

        // Must support re-setting the bus baudrate, ideally on-the-fly.
        { T::setDatarate(datarate) } -> std::same_as<void>;

        // Must support full-duplex, n-byte data transfer.
        // Must also support implicit dummy bytes, i.e. that either tx or rx are nullptr. Dummy bytes shall be 0xFF.
        { T::transfer(tx, rx, n) } -> std::same_as<void>;
    };


    /**
     * Generic SPI interface.
     */
    template <SpiDriverLike D>
    class Spi {
    public:
        /**
         * Initialize SPI interface.
         * \param datarate (Initial) transfer datarate [Hz].
         */
        static void init(size_t datarate) {
            D::init(datarate);
        }

        /**
         * Reset datarate after initialization.
         * \param datarate Transfer datarate [Hz].
         */
        static void setDatarate(size_t datarate) {
            D::setDatarate(datarate);
        }

        /**
         * Full-duplex data transfer.
         * \param tx TX buffer (outgoing/MOSI).
         * \param rx RX buffer (incoming/MISO).
         * \param len Length of buffers (`tx` and `rx` must have same length).
         */
        static void transfer(const uint8_t* tx, uint8_t* rx, size_t len) {
            D::transfer(tx, rx, len);
        }

        /**
         * Single byte transfer.
         * \param byte TX byte (outgoing/MOSI).
         * \return RX byte (incoming/MISO).
         */
        static uint8_t transferByte(uint8_t byte) {
            uint8_t rx = 0;
            D::transfer(&byte, &rx, 1);
            return rx;
        }
    };


    /**
     * Requirements definition directly satisfied by `Spi` class above.
     * Used to pass instances of `Spi` as template parameter to other templates.
     */
    template <typename T>
    concept SpiLike = requires(size_t datarate, const uint8_t* tx, uint8_t* rx, size_t n, uint8_t byte) {
        { T::init(datarate) } -> std::same_as<void>;
        { T::setDatarate(datarate)} -> std::same_as<void>;
        { T::transfer(tx, rx, n) } -> std::same_as<void>;
        { T::transferByte(byte) } -> std::same_as<uint8_t>;
    };

}



