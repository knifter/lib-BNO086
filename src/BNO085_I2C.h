#ifndef __BNO085_I2C_H
#define __BNO085_I2C_H

// I2C transport for the BNO085 (SHTP over I2C).
//
//  - No register addresses: every transaction is a raw SHTP transfer, ended
//    with a STOP (the hub does not support repeated starts).
//  - A transfer is read as: 4-byte header peek, then the transfer in chunks.
//    Every chunk the hub sends starts with a (continuation) header again,
//    which is checked and stripped.
//  - INT (H_INTN, active low) is optional but strongly recommended: without
//    it every poll is a bus transaction, and the BNO085 holds SCL low
//    (clock stretching) until it has data, stalling the caller.
//  - RST (NRST) is optional; without it the hub is reset with the SHTP
//    "reset" command on the executable channel.

#include <Arduino.h>
#include <Wire.h>
#include <TwoWireDevice.h>

#include "BNO085Bus.h"

#define BNO085_I2C_ADDRESS          (0x4B)  // SA0 high (SparkFun default)
#define BNO085_I2C_ADDRESS_ALT      (0x4A)  // SA0 low (Adafruit default)
#define BNO085_I2C_MAX_CLOCK        (400000)

// Bytes per I2C read transaction (including the 4 header bytes the hub
// re-sends with each chunk). 32 works with every Arduino Wire buffer; raise
// it with setChunkSize() up to BNO085_I2C_CHUNK_MAX if your Wire buffer allows.
#define BNO085_I2C_CHUNK_DEFAULT    (32)
#ifndef BNO085_I2C_CHUNK_MAX
#define BNO085_I2C_CHUNK_MAX        (128)
#endif

// Largest single write (one I2C transaction). SH-2 commands are <= 25 bytes.
#ifndef BNO085_I2C_WRITE_MAX
#define BNO085_I2C_WRITE_MAX        (32)
#endif

#define BNO085_NO_PIN               (-1)

// Boot: wait for INT after a reset (INT wired), or a fixed delay (no INT).
// Datasheet startup timing: ~90 ms internal init + ~4 ms configuration.
#define BNO085_BOOT_TIMEOUT_MS      (500)
#define BNO085_BOOT_DELAY_MS        (200)

// While reading a multi-chunk transfer: max wait for INT to re-assert.
#define BNO085_CHUNK_INT_TIMEOUT_US (10000)

// Without INT: pause before each follow-up chunk of a multi-chunk transfer,
// giving the hub time to prepare it (it signals that with INT otherwise).
// Back-to-back reads (seen at 160 MHz) get a different cargo instead.
#ifndef BNO085_CHUNK_GAP_US
#define BNO085_CHUNK_GAP_US         (200)
#endif

class BNO085_I2C : public BNO085Bus, protected TwoWireDevice
{
    public:
        BNO085_I2C(TwoWire& wire, const uint8_t addr = BNO085_I2C_ADDRESS,
                   const int8_t intPin = BNO085_NO_PIN, const int8_t rstPin = BNO085_NO_PIN);
        ~BNO085_I2C() {};

        uint32_t max_clock() const override { return BNO085_I2C_MAX_CLOCK; };

        // Bytes per read transaction, 5..BNO085_I2C_CHUNK_MAX. Returns false if out of range.
        bool setChunkSize(const uint8_t bytes);

        // BNO085Bus
        bool probe() override;
        bool open() override;
        void close() override;
        int read(uint8_t* buf, unsigned len, uint32_t* t_us) override;
        int write(const uint8_t* buf, unsigned len) override;
        bool dataReady() override;
        bool hardwareReset() override;

    private:
        bool _readChunk(uint8_t* buf, const uint8_t num);
        bool _waitInt(const uint32_t timeout_us);
        static void _isr();

        int8_t _intPin;
        int8_t _rstPin;
        uint8_t _chunk = BNO085_I2C_CHUNK_DEFAULT;
        bool _more = false;     // no INT: last read returned a transfer
        uint8_t _buf[BNO085_I2C_CHUNK_MAX];

        // INT edge timestamp, written by the ISR (one BNO085 per program).
        static volatile uint32_t s_intTime;
        static volatile bool s_intFlag;
};

#endif // __BNO085_I2C_H
