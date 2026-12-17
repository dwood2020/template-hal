#pragma once
#include <concepts>
#include <type_traits>

namespace util {

    // Overload for regular integral types
    template <typename T>
    requires std::integral<T>
    constexpr bool testBit(T value, std::size_t bit) noexcept {
        using U = std::make_unsigned_t<T>;
        return (static_cast<U>(value) & (U{1} << bit)) != 0;
    }

    // Overload for enum types
    template <typename T>
    requires std::is_enum_v<T>
    constexpr bool testBit(T value, std::size_t bit) noexcept {
        using U = std::make_unsigned_t<std::underlying_type_t<T>>;
        return (static_cast<U>(value) & (U{1} << bit)) != 0;
    }


    /**
    * Extracts a single byte from an integral value at a specified position.
    * \param value Integral value to extract the byte from.
    * \param pos Zero-based byte index to retrieve.
    * \param bigEndian True for Big-Endian ordering (0 = MSB), false for Little-Endian (0 = LSB).
    * \return The extracted byte as uint8_t, or 0 if pos is out of bounds.
    */
    template <typename T>
    requires std::integral<T>
    constexpr uint8_t getByte(T value, std::size_t pos, bool bigEndian = false) noexcept {
        constexpr std::size_t byteCount = sizeof(T);
        uint8_t byte;

        if (byteCount < (pos + 1)) {
            byte = 0u;
        }
        else if (bigEndian) {
            byte = static_cast<uint8_t>((value >> (byteCount - 1 - pos) * 8) & 0xFF);
        }
        else {
            byte = static_cast<uint8_t>((value >> (pos * 8)) & 0xFF);
        }
        return byte;
    }
}
