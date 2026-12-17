#pragma once
#include <algorithm>
#include <cstdint>
#include <span>
#include "hal/Clock.hpp"
#include "hal/Gpio.hpp"
#include "hal/Spi.hpp"
#include "util/bitmanip.hpp"


using ms = std::chrono::milliseconds;


/**
 * SD capacity standards.
 */
enum class SdCcs {
    SDSC,   /* Standard capacity */
    SDHC,   /* High capacity */
    SDXC,   /* Extended capacity */
    SDUC    /* Ultra capacity */
};


/**
 * Represents SD properties. Retrieved on initialization.
 */
struct SdProperties {
    bool powerOk;   // TODO: This + error code are redundant => Check if power nok is a fatal error!
    SdCcs ccs;
    bool supportsUhsII;
    float minVcc;
    float maxVcc;

    uint64_t capacityBytes;
    size_t maxReadBlockLenBytes;
    size_t maxDatarateHz;
};


/**
 * SD initialization result codes, see `SdLowLevelBase::initialize()`.
 */
enum class SdInitRes {
    Success = 0,
    CmdTransferFailed,
    Cmd0_Failed,
    Cmd8_Failed,
    Cmd8_VoltageNotOk,
    Cmd55_Failed,
    Acmd41_Failed,
    Acmd41_WeirdRes,
    Acmd41_Timeout,
    Cmd58_Failed,
    Cmd58_NotReady,
    Cmd58_PowerNotOk,    // TODO: Failure result?
    Cmd9_Failed,
    Cmd9_Timeout
};


/**
 * SD sector read result codes, see `SdLowLevel::read()`.
 */
enum class SdReadRes {
    Ok = 0,
    NotInitialized, /* SD driver is not initialized. */
    SectorArgsInvalid,
    BufferTooSmall, /* Buffer size insufficient for block content. */
    CmdFailed,      /* Command CMD17/CMD18 was not transferred successfully or responded with error. */
    EndCmdFailed,   /* Command CMD12 was not transferred successfully or responded with error. */
    Timeout         /* Timeout when waiting for data. */
};


/**
 * SD sector write result codes.
 */
enum class SdWriteRes {
    Ok = 0,
    NotInitialized, /* SD driver is not initialized. */
    DataMisaligned,
    InsufficientCapacity,
    CmdFailed,
    TransferFailed
    // TBD
};


/**
 * TBD
 */
template <typename T>
concept SdLowLevelLike = requires(T t, uint32_t startSectorNum, std::size_t sectorCount, std::span<uint8_t> buffer) {
    { t.isInitialized() } -> std::same_as<bool>;
    { t.initialize() } -> std::same_as<SdInitRes>;
    { t.deInitialize() } -> std::same_as<void>;
    { t.read(startSectorNum, sectorCount, buffer) } -> std::same_as<SdReadRes>;
};


/**
 * Protected base class to prevent template bloat.
 * NOTE: `constexpr` default ctor enables construction at compile time.
 */
class SdLowLevelBase {
protected:
    static constexpr std::array<uint8_t, 6> cmd0 = { 0x40, 0x00, 0x00, 0x00, 0x00, 0x95 };
    static constexpr std::array<uint8_t, 6> cmd8 = { 0x48, 0x00, 0x00, 0x01, 0xAA, 0x87 }; // arg 0x01 = supply 2.7 - 3.8V. 0xAA = echo pattern
    static constexpr std::array<uint8_t, 6> cmd55 = { 0x77, 0x00, 0x00, 0x00, 0x00, 0x65 };
    static constexpr std::array<uint8_t, 6> acmd41_sdv2 = { 0x69, 0x40, 0x00, 0x00, 0x00, 0x77 };
    static constexpr std::array<uint8_t, 6> acmd41_sdv1 = { 0x69, 0x00, 0x00, 0x00, 0x00, 0xE3 };
    static constexpr std::array<uint8_t, 6> cmd58 = { 0x7A, 0x00, 0x00, 0x00, 0x00, 0xFF };
    static constexpr std::array<uint8_t, 6> cmd9 = { 0x49, 0x00, 0x00, 0x00, 0x00, 0x65 };  // SEND_CSD
    static constexpr std::array<uint8_t, 6> cmd17 = { 0x51, 0x00, 0x00, 0x00, 0x00, 0xFF }; // READ_SINGLE_BLOCK (default address = 0)
    static constexpr std::array<uint8_t, 6> cmd18 = { 0x52, 0x00, 0x00, 0x00, 0x00, 0xFF }; // READ_MULTIPLE_BLOCK (default address = 0)
    static constexpr std::array<uint8_t, 6> cmd12 = { 0x4C, 0x00, 0x00, 0x00, 0x00, 0x61 }; // STOP_TRANSMISSION
    static constexpr std::array<uint8_t, 6> cmd24 = { 0x58, 0x00, 0x00, 0x00, 0x00, 0xFF }; // WRITE_BLOCK (default address = 0)
    static constexpr std::array<uint8_t, 6> cmd25 = { 0x59, 0x00, 0x00, 0x00, 0x00, 0xFF }; // WRITE_MULTIPLE_BLOCK (default address = 0)

    static constexpr std::size_t sectorSize = 512u;

    constexpr SdLowLevelBase() = default;

    /**
     * Extracts bitfield from a 128-bit big-endian uint8 array.
     * Ensure that `startBit - endBit < 32`!
     * \param raw 16-byte raw CSD data array.
     * \param startBit MSB index of the field [0..127].
     * \param endBit LSB index of the field [0..127].
     * \return Extracted value.
     */
    static constexpr uint32_t extract128Bits(const std::array<uint8_t, 16>& raw, uint8_t startBit, uint8_t endBit) {
        uint32_t result = 0;
        for (int bit = startBit; bit >= endBit; --bit) {
            size_t byteIdx = (127 - bit) / 8;
            size_t bitIdx = bit % 8;
            uint8_t bitVal = (raw[byteIdx] >> bitIdx) & 0x01;
            result = (result << 1) | bitVal;
        }
        return result;
    }
};


/**
 * TBD.
 * 
 * \tparam Spi SPI instance.
 * \tparam CS Chip Select GPIO instance. Expects that CS is set high when calling.
 * \tparam Clock Clock instance.
 */
template <hal::SpiLike Spi, hal::GpioPinLike CS, hal::ClockLike Clock>
class SdLowLevel : public SdLowLevelBase {
private:
    std::array<uint8_t, 10> rxBuffer{};
    bool isInitialized_ = false;
    SdProperties properties_{};

    /** Result codes of private method `sdCommand()`. */
    enum class SdCmdRes {
        Ok = 0,
        BufferTooSmall,
        NoData
    };

public:
    SdLowLevel() = default;

    ~SdLowLevel() {
        deInitialize();
    }

    /**
     * Get initialization status.
     * \return True if card is initialized.
     */
    bool isInitialized(void) const {
        return isInitialized_;
    }

    /**
     * Get SD card properties (read out during initialization)
     */
    const SdProperties& getProperties(void) const {
        return properties_;
    }

    /**
     * Initialization routine. Also retrieves SD card properties.
     * \return Result code, see `SdInitRes`.
     */
    SdInitRes initialize(void) {
        CS cs;
        cs.setHigh();
        Clock::waitFor(std::chrono::milliseconds(1));

        for (size_t i = 0; i < 10; i++) {
            (void) Spi::transferByte(0xFF);
        }
        // Spi::init(100000);  // 100 kHz

        // cmd0
        SdCmdRes res = sdCommand(cmd0, 1, rxBuffer);
        if ((res != SdCmdRes::Ok) || (rxBuffer[0] != 0x01)) {
            return SdInitRes::Cmd0_Failed;
        }
        Clock::waitFor(std::chrono::milliseconds(1));

        // cmd8
        res = sdCommand(cmd8, 5, rxBuffer);
        if ((res != SdCmdRes::Ok)) {
            // CMD processing failed
            return SdInitRes::Cmd8_Failed;
        }
        const bool unknownCmd = (rxBuffer[0] & 0x04) != 0;
        if (!unknownCmd) {
            const bool inIdleState = (rxBuffer[0] & 0x01) != 0;
            const bool voltageAccepted = ((rxBuffer[3] & 0x0F) == 0x01) && (rxBuffer[4] == 0xAA);
            if (!inIdleState) {
                return SdInitRes::Cmd8_Failed;
            }
            else if (!voltageAccepted) {
                return SdInitRes::Cmd8_VoltageNotOk;
            }
        }
        // NOTE: Ignoring CMD8 checks if unknown.

        Clock::waitFor(std::chrono::milliseconds(1));

        // cmd55 + acmd41 - special case
        const SdInitRes cmd55Acmd41Res = initialize_Cmd55_Acmd41(unknownCmd); // Expect v1 card if cmd8 is unknown
        if (cmd55Acmd41Res != SdInitRes::Success) {
            return cmd55Acmd41Res;
        }
        Clock::waitFor(std::chrono::milliseconds(1));

        // cmd58
        res = sdCommand(cmd58, 5, rxBuffer);
        if (res != SdCmdRes::Ok) {
            return SdInitRes::Cmd58_Failed;
        }

        // R1 status byte
        if (rxBuffer[0] != 0x0) {
            return SdInitRes::Cmd58_NotReady;
        }

        const uint32_t ocr = ((uint32_t) rxBuffer[1] << 24) | ((uint32_t) rxBuffer[2] << 16) | ((uint32_t) rxBuffer[3] << 8) | rxBuffer[4];
        if (util::testBit(ocr, 31)) {
            // power ok
            properties_.powerOk = true;
        }
        else {
            properties_.powerOk = false;
        }

        if (!util::testBit(ocr, 30)) {
            // capacity - detailed check via cmd9
            properties_.ccs = SdCcs::SDSC;
        }

        if (util::testBit(ocr, 29)) {
            properties_.supportsUhsII = true;
        }
        else {
            properties_.supportsUhsII = false;
        }

        // voltage ranges
        float maxVcc = 0.0f;
        float minVcc = 100.0f;
        for (size_t i = 0; i < 9; i++) {
            const size_t bitpos = 23 - i;
            if (util::testBit(ocr, bitpos)) {
                float maxVcc_i = 3.6f - (i * 0.1f);
                float minVcc_i = 3.5f - (i * 0.1f);

                if (maxVcc < maxVcc_i) {
                    maxVcc = maxVcc_i;
                }
                if (minVcc > minVcc_i) {
                    minVcc = minVcc_i;
                }
            }
        }
        properties_.minVcc = minVcc;
        properties_.maxVcc = maxVcc;

        // cmd9 - special case
        const SdInitRes cmd9Res = initialize_Cmd9();
        if (cmd9Res != SdInitRes::Success) {
            return cmd9Res;
        }

        isInitialized_ = true;
        return SdInitRes::Success;
    }


    /**
     * De-initialize SD card.
     */
    void deInitialize(void) noexcept {
        if (!isInitialized()) {
            return;
        }

        CS cs;
        cs.setLow();

        // 0xFF means the card is no longer holding MISO low (0x00)
        (void) waitForToken(0xFF, std::chrono::milliseconds(500));

        // Always release CS, even if the card timed out
        cs.setHigh();

        // Send 10 dummy clocks (80 cycles) to tri-state MISO completely
        for (size_t i = 0; i < 10; ++i) {
            (void) Spi::transferByte(0xFF);
        }

        isInitialized_ = false;
    }


    /**
     * Read SD card sectors (a 512 bytes).
     * \param startSectorNum Start sector number.
     * \param sectorCount Number of sectors to read.
     * \param [out] buffer Data buffer.
     * \return Result code.
     */
    SdReadRes read(uint32_t startSectorNum, std::size_t sectorCount, std::span<uint8_t> buffer) {
        if (!isInitialized()) {
            return SdReadRes::NotInitialized;
        }
        if (sectorCount < 1 || (sectorCount + 1 > properties_.capacityBytes / sectorSize)) {
            return SdReadRes::SectorArgsInvalid;
        }
        if (buffer.size() < (sectorSize * sectorCount)) {
            return SdReadRes::BufferTooSmall;
        }

        CS cs;
        const bool isMultiBlock = (sectorCount > 1);

        const uint32_t arg = (properties_.ccs == SdCcs::SDSC) ? (startSectorNum * sectorSize) : startSectorNum;  // graceful wrap-around?
        auto localCmd = (isMultiBlock) ? cmd18 : cmd17;
        localCmd.at(1) = util::getByte(arg, 0, true);
        localCmd.at(2) = util::getByte(arg, 1, true);
        localCmd.at(3) = util::getByte(arg, 2, true);
        localCmd.at(4) = util::getByte(arg, 3, true);

        // can't use sdCommand() here due to manual CS handling
        cs.setLow();
        Spi::transfer(localCmd.data(), nullptr, localCmd.size());
        const bool r1 = waitForData(rxBuffer[0]);
        if (!r1 || rxBuffer[0] != 0x00) {
            // printf("read error:  rx: %u\n", (unsigned int)rxBuffer[0]);
            cs.setHigh();
            return SdReadRes::CmdFailed;
        }

        for (std::size_t sector = 0; sector < sectorCount; sector++) {
            if (!waitForToken(0xFE, ms(500))) {
                cs.setHigh();
                return SdReadRes::Timeout;
            }

            Spi::transfer(nullptr, buffer.data() + (sectorSize * sector), sectorSize);

            // Read and discard CRC
            (void) Spi::transferByte(0xFF);
            (void) Spi::transferByte(0xFF);
        }

        if (isMultiBlock) {
            Spi::transfer(cmd12.data(), nullptr, cmd12.size());
            (void) Spi::transferByte(0xFF); // "Stuff byte"
            const bool rEnd = waitForData(rxBuffer[0], ms(100));
            if (!rEnd || rxBuffer[0] != 0x00) {
                // printf("read error @ CMD12:  rx: %u\n", (unsigned int)rxBuffer[0]);
                cs.setHigh();
                return SdReadRes::EndCmdFailed;
            }
        }
        else {
            // Send dummy byte
            (void) Spi::transferByte(0xFF);
        }

        cs.setHigh();

        return SdReadRes::Ok;
    }


    /**
     * Write SD card sectors.
     * \param startSectorNum Start sector number.
     * \param data Data. 
     */
    SdWriteRes write(uint32_t startSectorNum, std::span<uint8_t> data) {
        if (!isInitialized()) {
            return SdWriteRes::NotInitialized;
        }

        if (data.size() == 0 || (data.size() % sectorSize) != 0) {
            return SdWriteRes::DataMisaligned;
        }

        const std::size_t sectorCount = data.size() / sectorSize;
        const std::size_t maxSectors = properties_.capacityBytes / sectorSize;
        if (startSectorNum >= maxSectors || (startSectorNum + sectorCount) > maxSectors) {
            return SdWriteRes::InsufficientCapacity;
        }

        // Start address calculation
        const uint32_t arg = (properties_.ccs == SdCcs::SDSC) ? startSectorNum * sectorSize : startSectorNum;
        const bool isMultiBlock = (sectorCount > 1);
        auto localCmd = (isMultiBlock) ? cmd25 : cmd24;
        localCmd.at(1) = util::getByte(arg, 0, true);
        localCmd.at(2) = util::getByte(arg, 1, true);
        localCmd.at(3) = util::getByte(arg, 2, true);
        localCmd.at(4) = util::getByte(arg, 3, true);

        // can't use sdCommand() here due to manual CS handling
        CS cs;
        cs.setLow();

        // Send write command
        Spi::transfer(localCmd.data(), nullptr, localCmd.size());
        const bool r1 = waitForData(rxBuffer[0]);
        if (!r1 || rxBuffer[0] != 0x00) {
            cs.setHigh();
            return SdWriteRes::CmdFailed;
        }

        // Idle byte
        (void) Spi::transferByte(0xFF);

        const uint8_t sbToken = (isMultiBlock) ? 0xFC : 0xFE;

        for (std::size_t sector = 0; sector < sectorCount; sector++) {
            // Start Block token
            (void) Spi::transferByte(sbToken);

            // Transfer data payload for this sector
            Spi::transfer(data.data() + (sectorSize * sector), nullptr, sectorSize);

            // Send 2 bytes CRC
            (void) Spi::transferByte(0xFF);
            (void) Spi::transferByte(0xFF);

            // Wait for "data accepted"
            if (!waitForToken(0x05, ms(10), 0x1Fu)) {
                cs.setHigh();
                return SdWriteRes::TransferFailed;
            }

            // Wait for "not busy"
            if (!waitForToken(0xFF, ms(500))) {
                cs.setHigh();
                return SdWriteRes::TransferFailed;
            }
        }

        if (isMultiBlock) {
            // Stop Tran token (0xFD)
            (void) Spi::transferByte(0xFD);

            // Idle byte / dummy read
            (void) Spi::transferByte(0xFF);

            // Wait for card to finish programming after stop token
            if (!waitForToken(0xFF, ms(500))) {
                cs.setHigh();
                return SdWriteRes::TransferFailed;
            }
        }

        cs.setHigh();
        return SdWriteRes::Ok;
    }

private:
    SdInitRes initialize_Cmd55_Acmd41(bool useV1Cmd) {
        const auto timeout = Clock::now() + std::chrono::milliseconds(500);

        while (Clock::now() <= timeout) {
            SdCmdRes res = sdCommand(cmd55, 1, rxBuffer);
            if ((res != SdCmdRes::Ok) || (rxBuffer[0] != 0x01)) {
                return SdInitRes::Cmd55_Failed;
            }

            const auto* const acmd41 = (useV1Cmd) ? &acmd41_sdv1 : &acmd41_sdv2;
            res = sdCommand(*acmd41, 1, rxBuffer);
            if (res != SdCmdRes::Ok) {
                return SdInitRes::Acmd41_Failed;
            }

            if (rxBuffer[0] == 0x01) {
                Clock::waitFor(std::chrono::milliseconds(10));  // graceful delay
                continue;
            }
            else if (rxBuffer[0] == 0x00) {
                return SdInitRes::Success;
            }
            else {
                return SdInitRes::Acmd41_WeirdRes;  // 0x05 = illegal command
            }
        }
        return SdInitRes::Acmd41_Timeout;
    }


    SdInitRes initialize_Cmd9(void) {
        CS cs;

        cs.setLow();
        Spi::transfer(cmd9.data(), nullptr, cmd9.size());
        if (!waitForData(rxBuffer[0])) {
            cs.setHigh();
            return SdInitRes::Cmd9_Failed;
        }
        Clock::waitFor(std::chrono::microseconds(100));

        // wait for ready token
        if (!waitForToken(0xFE, ms(5000))) {
            return SdInitRes::Cmd9_Timeout;
        }
        Clock::waitFor(std::chrono::microseconds(10));

        // read CSD block
        std::array<uint8_t, 16> csd;
        for (size_t i = 0; i < 16; i++) {
            csd[i] = Spi::transferByte(0xFF);
        }

        // read and discard CRC
        (void) Spi::transferByte(0xFF);
        (void) Spi::transferByte(0xFF);
        cs.setHigh();

        // dummy 8 clock cycles
        (void) Spi::transferByte(0xFF);

        parseCsd(csd, properties_);

        // Fast clock.
        const size_t defaultFastClockHz = 20000000;
        const size_t fastClockHz = std::min(defaultFastClockHz, properties_.maxDatarateHz);
        Spi::setDatarate(fastClockHz);

        return SdInitRes::Success;
    }


    /**
     * Wait for SD response data on SPI RX.
     * \param [out] rxByte Response byte if received.
     * \param maxWait Maximum wait time before timeout return.
     * \return True if data received; false on timeout.
     */
    bool waitForData(uint8_t& rxByte, ms maxWait = ms(10)) {
        const auto timeout = Clock::now() + maxWait;

        while (true) {
            if (Clock::now() > timeout) {
                break;
            }

            const uint8_t rx = Spi::transferByte(0xFF);
            if (rx < 0x80) {
                rxByte = rx;
                return true;
            }
        }
        return false;
    }

    /**
     * Wait for SD response token on SPI RX.
     * \param token Specific token to wait for.
     * \param maxWait Maximum wait time before timeout return.
     * \param mask Response byte bitmask applied before comparing to `token`.
     * \return True if token received; false on timeout.
     */
    bool waitForToken(uint8_t token, ms maxWait = ms(10), uint8_t mask = 0xFFu) {
        const auto timeout = Clock::now() + maxWait;

        while (true) {
            if (Clock::now() > timeout) {
                return false;
            }

            const uint8_t rx = Spi::transferByte(0xFF);
            if ((rx & mask) == (token & mask)) {
                return true;
            }
        }
        return false;
    }

    /**
     * Worker function for SD CMD transactions.
     * \param cmd Command buffer.
     * \param resByteCount Expected length of response, depends on cmd #.
     * \param [out] res Response buffer.
     * \param maxWait Response timeout.
     * \return Result code.
     */
    SdCmdRes sdCommand(const std::array<uint8_t, 6>& cmd, size_t resByteCount, std::span<uint8_t> res, ms maxWait = ms(10)) {
        if (resByteCount > res.size()) {
            return SdCmdRes::BufferTooSmall;
        }

        CS cs;
        cs.setLow();

        Spi::transfer(cmd.data(), nullptr, 6);

        if (!waitForData(res[0], maxWait)) {
            cs.setHigh();
            return SdCmdRes::NoData;
        }

        for (size_t i = 1; i < resByteCount; i++) {
            res[i] = Spi::transferByte(0xFF);
        }

        cs.setHigh();
        return SdCmdRes::Ok;
    }


    // TODO: This must be tested
    static void parseCsd(const std::array<uint8_t, 16>& csd, SdProperties& props) {
        // 1. CSD Structure Version (bits 127-126)
        const uint8_t csdStructure = extract128Bits(csd, 127, 126);

        // 2. Max Read Block Length (bits 83-80) -> 2^READ_BL_LEN
        const uint8_t readBlLen = extract128Bits(csd, 83, 80);
        props.maxReadBlockLenBytes = 1U << readBlLen;

        // 3. Max Transfer Speed (bits 103-96)
        const uint8_t tranSpeed = extract128Bits(csd, 103, 96);
        static constexpr uint32_t unitMantissa[8] = {10, 12, 13, 15, 20, 25, 30, 35};
        static constexpr uint32_t rateExponent[4] = {100000, 1000000, 10000000, 100000000};

        const uint32_t timeUnit = rateExponent[tranSpeed & 0x07];
        const uint32_t dataRate = unitMantissa[(tranSpeed >> 3) & 0x0F];
        props.maxDatarateHz = (dataRate * timeUnit) / 10;

        // 4. Capacity & CCS Type Determination
        if (csdStructure == 0) {
            // CSD v1.0 -> SDSC (<= 2 GB)
            props.ccs = SdCcs::SDSC;

            const uint32_t cSize = extract128Bits(csd, 73, 62);
            const uint8_t cSizeMult = extract128Bits(csd, 49, 47);

            uint64_t blockNum = static_cast<uint64_t>(cSize + 1) * (1ULL << (cSizeMult + 2));
            props.capacityBytes = blockNum * props.maxReadBlockLenBytes;

        }
        else if (csdStructure == 1) {
            // CSD v2.0 -> SDHC (> 2 GB to 32 GB) or SDXC (> 32 GB to 2 TB)
            const uint32_t cSize = extract128Bits(csd, 69, 48);
            props.capacityBytes = static_cast<uint64_t>(cSize + 1) * 512 * 1024;

            constexpr uint64_t thirtyTwoGB = 32ULL * 1024 * 1024 * 1024;
            props.ccs = (props.capacityBytes > thirtyTwoGB) ? SdCcs::SDXC : SdCcs::SDHC;

        }
        else if (csdStructure == 2) {
            // CSD v3.0 -> SDUC (> 2 TB to 128 TB)
            props.ccs = SdCcs::SDUC;

            const uint32_t cSize = extract128Bits(csd, 74, 47);
            props.capacityBytes = static_cast<uint64_t>(cSize + 1) * 512 * 1024;

        }
        else {
            // Reserved or unsupported CSD Version
            props.capacityBytes = 0;
        }
    }
};
