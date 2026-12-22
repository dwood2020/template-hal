# Template HAL

Header-only C++20 hardware abstractions and reusable embedded drivers. Consumers
provide hardware-specific backends; this library contains platform-independent
interfaces and driver logic. 

Will be extended.

## util

- Bit tests for integral and enum values.
- Endian-aware byte extraction from integral values.

## hal

- GPIO pin and mode abstraction with a concept for GPIO backends.
- Clock source and wait abstraction constrained by a clock concept.
- SPI bus operations with a concept for SPI backends.
- ADC raw and scaled readings with a concept for ADC backends.

## driver

- DHT11/DHT22 temperature and humidity sensor driver.
- SD card initialization, properties, and sector read/write driver.

## Example

The host clock example demonstrates `hal::Clock` without a platform SDK or BSP:

Run these commands from the repository root:

```sh
cmake -S example -B build
cmake --build build
```

Then run the generated `clock` executable to see a timed wait using the standard
library's steady clock.

## Using as a submodule

Add this repository as a submodule and include it from the parent project's
top-level `CMakeLists.txt`:

```cmake
add_subdirectory(external/template-hal)

target_link_libraries(my_application PRIVATE templateHal::templateHal)
```
