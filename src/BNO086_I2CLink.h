#ifndef __BNO086_I2CLINK_H
#define __BNO086_I2CLINK_H

// I2C transport for the BNO086 (SHTP over I2C).
//
//  - No register addresses: every transaction is a raw SHTP transfer, ended
//    with a STOP (the hub does not support repeated starts).
//  - A transfer is read as: 4-byte header peek, then the transfer in chunks.
//    Every chunk the hub sends starts with a (continuation) header again,
//    which is checked and stripped.
//  - INT (H_INTN, active low): the BNO086 does not support I2C polling
//    (datasheet rev 1.12); polled without data it returns empty packets.
//    Wire INT: the hub is then only read while it signals data.
//  - RST (NRST) is optional; without it the hub is reset with the SHTP
//    "reset" command on the executable channel.

#include <Arduino.h>
#include <Wire.h>
#include <TwoWireDevice.h>

#include "BNO086_Link.h"

#define BNO086_I2C_ADDRESS          (0x4B)  // SA0 high (SparkFun default)
#define BNO086_I2C_ADDRESS_ALT      (0x4A)  // SA0 low (Adafruit default)
#define BNO086_I2C_MAX_CLOCK        (400000)

// Bytes per I2C read transaction (including the 4 header bytes the hub
// re-sends with each chunk). 32 works with every Arduino Wire buffer; raise
// it with setChunkSize() up to BNO086_I2C_CHUNK_MAX if your Wire buffer allows.
#define BNO086_I2C_CHUNK_DEFAULT    (32)
#ifndef BNO086_I2C_CHUNK_MAX
#define BNO086_I2C_CHUNK_MAX        (128)
#endif

// Largest single write (one I2C transaction). SH-2 commands are <= 25 bytes.
#ifndef BNO086_I2C_WRITE_MAX
#define BNO086_I2C_WRITE_MAX        (32)
#endif

#define BNO086_NO_PIN               (-1)

// Boot: wait for INT after a reset (INT wired), or a fixed delay (no INT).
// Datasheet startup timing: ~90 ms internal init + ~4 ms configuration.
#define BNO086_BOOT_TIMEOUT_MS      (500)
#define BNO086_BOOT_DELAY_MS        (200)

// While reading a multi-chunk transfer: max wait for INT to re-assert.
#define BNO086_CHUNK_INT_TIMEOUT_US (10000)

// Without INT: pause before each follow-up chunk of a multi-chunk transfer,
// giving the hub time to prepare it (it signals that with INT otherwise).
// Back-to-back reads (seen at 160 MHz) get a different cargo instead.
// Only the BNO085 can work without an INT pin, officially..
#ifndef BNO086_CHUNK_GAP_US
    #define BNO086_CHUNK_GAP_US         (200)
#endif

class BNO086_I2CLink : public BNO086_Link, protected TwoWireDevice
{
    public:
        BNO086_I2CLink(TwoWire& wire, const uint8_t addr = BNO086_I2C_ADDRESS,
                   const int8_t intPin = BNO086_NO_PIN, const int8_t rstPin = BNO086_NO_PIN);
        ~BNO086_I2CLink() {};

        uint32_t max_clock() const override { return BNO086_I2C_MAX_CLOCK; };

        // Bytes per read transaction, 5..BNO086_I2C_CHUNK_MAX. Returns false if out of range.
        bool setChunkSize(const uint8_t bytes);

        // BNO086_Link
        bool probe() override;
        bool open() override;
        void close() override;
        int read(uint8_t* buf, unsigned len, uint32_t* t_us) override;
        int write(const uint8_t* buf, unsigned len) override;
        bool dataReady() override;
        bool hardwareReset() override;

    private:
        bool _waitInt(const uint32_t timeout_us);
        static void _isr();

        int8_t _intPin;
        int8_t _rstPin;
        uint8_t _chunk = BNO086_I2C_CHUNK_DEFAULT;
        bool _more = false;     // no INT: last read returned a transfer
        uint8_t _buf[BNO086_I2C_CHUNK_MAX];

        // INT edge timestamp, written by the ISR (one BNO086 per program).
        static volatile uint32_t s_intTime;
        static volatile bool s_intFlag;
};

#endif // __BNO086_I2CLINK_H
