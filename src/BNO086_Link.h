#ifndef __BNO086_LINK_H
#define __BNO086_LINK_H

// Transport interface for the BNO086 driver.
//
// A bus moves whole SHTP transfers (4-byte header + cargo) between the host and
// the hub. The SHTP reassembly and everything above it lives in the CEVA sh2
// driver; a bus only has to deal with its physical layer (I2C now, SPI later).
//
// Rules a bus implementation must follow (the CEVA driver relies on them):
//  - read() never blocks waiting for data. No data → return 0.
//  - write() never returns 0 forever: the driver retries a 0 in a busy loop.
//    Return the number of bytes accepted, or a negative SH2_ERR_* on failure.

#include <Arduino.h>

class BNO086_Link
{
    public:
        virtual ~BNO086_Link() {};

        // Is the device there at all (e.g. I2C address ACK)? Does not reset it.
        virtual bool probe() = 0;

        // Set up pins/peripheral, reset the hub and wait (bounded) until it
        // signals it is up. Called from BNO086::begin() via sh2_open().
        virtual bool open() = 0;

        // Release pins/peripheral.
        virtual void close() = 0;

        // Read one SHTP transfer into buf (capacity len).
        // Returns its length, 0 if nothing is pending, <0 on a bus error.
        // *t_us is set to the time the hub signalled the data (INT edge), or
        // the read time when no INT line is available.
        virtual int read(uint8_t* buf, unsigned len, uint32_t* t_us) = 0;

        // Write one SHTP transfer. Returns len, or <0 on error. Never 0.
        virtual int write(const uint8_t* buf, unsigned len) = 0;

        // True when the hub (probably) has more data pending: INT asserted, or,
        // without an INT line, the last read returned a transfer. service()
        // keeps reading (bounded) while this is true.
        virtual bool dataReady() { return false; };

        // Pulse the hardware reset line. Returns false if none is wired.
        virtual bool hardwareReset() { return false; };

        // Microsecond clock (may wrap at 2^32).
        virtual uint32_t timeUs() { return micros(); };

        // Diagnostics, maintained by the implementation.
        struct Stats
        {
            uint32_t readErrors = 0;       // bus error while reading
            uint32_t writeErrors = 0;      // bus error while writing
            uint32_t oversize = 0;         // transfer larger than the read buffer, drained and dropped
            uint32_t invalidHeader = 0;    // 0xFFFF length (failed peripheral) or length < 4
            uint32_t fragmentMismatch = 0; // continuation header did not match the expected length
            uint32_t aborted = 0;          // multi-chunk read abandoned (channel changed mid-transfer)
        };
        const Stats& stats() const { return _stats; };

    protected:
        Stats _stats;
};

#endif // __BNO086_LINK_H
