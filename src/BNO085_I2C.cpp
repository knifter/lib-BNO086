#include "BNO085_I2C.h"

#include <string.h>

extern "C"
{
#include "sh2/sh2_err.h"
}

#ifndef IRAM_ATTR
#define IRAM_ATTR
#endif

#define SHTP_HDR_LEN    (4)

volatile uint32_t BNO085_I2C::s_intTime = 0;
volatile bool BNO085_I2C::s_intFlag = false;

void IRAM_ATTR BNO085_I2C::_isr()
{
    s_intTime = micros();
    s_intFlag = true;
};

BNO085_I2C::BNO085_I2C(TwoWire& wire, const uint8_t addr, const int8_t intPin, const int8_t rstPin)
    : TwoWireDevice(wire, addr), _intPin(intPin), _rstPin(rstPin)
{
};

bool BNO085_I2C::setChunkSize(const uint8_t bytes)
{
    if(bytes <= SHTP_HDR_LEN || bytes > BNO085_I2C_CHUNK_MAX)
        return false;
    _chunk = bytes;
    return true;
};

bool BNO085_I2C::probe()
{
    // begin() checks the bus was started and clamps the clock to max_clock()
    if(!TwoWireDevice::begin())
        return false;
    return ping();
};

bool BNO085_I2C::open()
{
    if(!TwoWireDevice::begin())
        return false;

    if(_intPin != BNO085_NO_PIN)
    {
        pinMode(_intPin, INPUT_PULLUP);
        s_intFlag = false;
        attachInterrupt(digitalPinToInterrupt(_intPin), _isr, FALLING);
    };

    if(!hardwareReset())
    {
        // Soft reset: SHTP header (len 5, channel 1 = executable, seq 0) + command 1 = reset
        static const uint8_t reset_pkt[5] = {5, 0, 1, 0, 1};
        bool ok = false;
        for(uint8_t attempt = 0; attempt < 5; attempt++)
        {
            TwoWireDevice::write(reset_pkt, sizeof(reset_pkt));
            if(last_error() == TwoWireDevice::ERROR_OK)
            {
                ok = true;
                break;
            };
            delay(30);
        };
        if(!ok)
        {
            _stats.writeErrors++;
            return false;
        };
    };

    // Let the hub drop INT from before the reset, then wait until it is up.
    // sh2_open() then reads the advertisement and waits for "reset complete".
    delay(10);
    if(_intPin != BNO085_NO_PIN)
    {
        uint32_t start = millis();
        while(digitalRead(_intPin) == HIGH && (millis() - start) < BNO085_BOOT_TIMEOUT_MS)
            delay(1);
    }
    else
    {
        delay(BNO085_BOOT_DELAY_MS);
    };

    _stats = Stats();
    return true;
};

void BNO085_I2C::close()
{
    if(_intPin != BNO085_NO_PIN)
        detachInterrupt(digitalPinToInterrupt(_intPin));
};

bool BNO085_I2C::hardwareReset()
{
    if(_rstPin == BNO085_NO_PIN)
        return false;
    pinMode(_rstPin, OUTPUT);
    digitalWrite(_rstPin, LOW);
    delay(10);
    digitalWrite(_rstPin, HIGH);
    return true;
};

bool BNO085_I2C::dataReady()
{
    if(_intPin == BNO085_NO_PIN)
        return _more;
    return digitalRead(_intPin) == LOW;
};

bool BNO085_I2C::_waitInt(const uint32_t timeout_us)
{
    if(_intPin == BNO085_NO_PIN)
        return true;
    uint32_t start = micros();
    while(digitalRead(_intPin) == HIGH)
    {
        if((micros() - start) >= timeout_us)
            return false;
    };
    return true;
};

bool BNO085_I2C::_readChunk(uint8_t* buf, const uint8_t num)
{
    // One I2C read transaction, ended with a STOP
    uint8_t got = _wire.requestFrom(_i2caddr, num);
    for(uint8_t i = 0; i < got; i++)
    {
        uint8_t b = _wire.read();
        if(i < num)
            buf[i] = b;
    };
    return got == num;
};

int BNO085_I2C::read(uint8_t* buf, unsigned len, uint32_t* t_us)
{
    _more = false;

    // Nothing pending: never touch the bus (and never block)
    if(_intPin != BNO085_NO_PIN && digitalRead(_intPin) == HIGH)
        return 0;

    uint32_t t = micros();
    if(_intPin != BNO085_NO_PIN && s_intFlag)
    {
        t = s_intTime;
        s_intFlag = false;
    };

    // 1. Peek the header to learn the transfer length
    uint8_t hdr[SHTP_HDR_LEN];
    if(!_readChunk(hdr, SHTP_HDR_LEN))
    {
        _stats.readErrors++;
        return SH2_ERR_IO;
    };
    uint16_t raw = (uint16_t)hdr[0] | ((uint16_t)hdr[1] << 8);
    if(raw == 0xFFFF)
    {
        // Reserved: a failed peripheral produces all ones
        _stats.invalidHeader++;
        return 0;
    };
    uint16_t total = raw & 0x7FFF;  // header + cargo of this transfer
    if(total == 0)
        return 0;                   // null header: hub has nothing for us
    if(total < SHTP_HDR_LEN)
    {
        _stats.invalidHeader++;
        return 0;
    };
    const uint8_t chan = hdr[2];

    // Too large for the caller: still read it out (so the hub moves on), but drop it
    const bool keep = (total <= len);
    if(keep)
        memcpy(buf, hdr, SHTP_HDR_LEN);
    else
        _stats.oversize++;

    // 2. Read the rest; each chunk starts with a header that is stripped
    uint16_t done = SHTP_HDR_LEN;
    while(done < total)
    {
        if(_intPin == BNO085_NO_PIN)
        {
            delayMicroseconds(BNO085_CHUNK_GAP_US);
        }
        else if(!_waitInt(BNO085_CHUNK_INT_TIMEOUT_US))
        {
            _stats.aborted++;
            return 0;
        };
        uint16_t remaining = total - done;      // cargo bytes still to come
        uint16_t n = remaining + SHTP_HDR_LEN;
        if(n > _chunk)
            n = _chunk;
        if(!_readChunk(_buf, (uint8_t)n))
        {
            _stats.readErrors++;
            return SH2_ERR_IO;
        };
        if(_buf[2] != chan)
        {
            // A different cargo started: the one we were reading is lost
            _stats.aborted++;
            return 0;
        };
        uint16_t clen = ((uint16_t)_buf[0] | ((uint16_t)_buf[1] << 8)) & 0x7FFF;
        if(clen != remaining + SHTP_HDR_LEN)
            _stats.fragmentMismatch++;
        uint16_t got = n - SHTP_HDR_LEN;
        if(keep)
            memcpy(buf + done, _buf + SHTP_HDR_LEN, got);
        done += got;
    };

    _more = true;   // got one (even if dropped): there may be more queued
    if(!keep)
        return 0;
    *t_us = t;
    return total;
};

int BNO085_I2C::write(const uint8_t* buf, unsigned len)
{
    if(len > BNO085_I2C_WRITE_MAX)
    {
        _stats.writeErrors++;
        return SH2_ERR_BAD_PARAM;
    };
    TwoWireDevice::write(buf, (uint8_t)len);
    if(last_error() != TwoWireDevice::ERROR_OK)
    {
        _stats.writeErrors++;
        return SH2_ERR_IO;
    };
    return (int)len;
};
