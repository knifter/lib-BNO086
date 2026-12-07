// High-rate capture into a ring buffer: linear acceleration + rotation
// vector at 100 Hz, as needed for wave / motion analysis (FFT).
//
// The report handler only copies samples; the loop consumes them. Each
// sample keeps the hub timestamp (us, host time base), so gaps and jitter
// can be handled properly. Once a second the rates and missed-report
// counters are printed: a non-zero "missed" means reports were lost.
//
// At high rates wire INT: without it every poll is an I2C transaction.

#include <Arduino.h>
#include <Wire.h>
#include <BNO086.h>

#define SDA_PIN     4
#define SCL_PIN     3
#define INT_PIN     BNO086_NO_PIN
#define RST_PIN     BNO086_NO_PIN

#if INT_PIN == BNO086_NO_PIN
#warning "HighRate without INT_PIN: every service() polls the I2C bus and timestamps are read times, not sample times"
#endif

#define INTERVAL_US 10000           // 100 Hz
#define RING_SIZE   256             // power of two

BNO086_I2C imu(Wire, BNO086_I2C_ADDRESS, INT_PIN, RST_PIN);

struct Sample
{
    uint64_t t_us;
    BNO086::Vector acc;             // linear acceleration, device frame, m/s^2
};

static Sample ring[RING_SIZE];
static uint16_t head = 0;           // written by the handler
static uint16_t tail = 0;           // read by the loop
static uint32_t overruns = 0;

static void onReport(const BNO086::SensorReport& ev, void* ctx)
{
    if(ev.sensorId != BNO086::LINEAR_ACCELERATION)
        return;     // rotation vector: use imu.quaternion() when needed
    uint16_t next = (head + 1) & (RING_SIZE - 1);
    if(next == tail)
    {
        overruns++; // consumer too slow
        return;
    };
    ring[head].t_us = ev.timestamp;
    BNO086::vectorOf(ev, ring[head].acc);
    head = next;
};

void setup()
{
    Serial.begin(115200);
    // Give the USB host up to 3 s to (re)open the port, or the first lines are lost
    for(uint32_t t0 = millis(); !Serial && (millis() - t0) < 3000; )
        delay(10);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);

    if(!imu.begin())
    {
        Serial.printf("BNO086 not found (err %d)\n", imu.lastError());
        while(true)
            delay(1000);
    };

    imu.onReport(onReport);
    imu.enable(BNO086::LINEAR_ACCELERATION, INTERVAL_US);
    imu.enable(BNO086::ROTATION_VECTOR, INTERVAL_US);
    imu.setWatchdog(500);
};

void loop()
{
    imu.service();

    // Consume samples (here: just track the vertical-ish component and timing)
    static uint32_t n = 0;
    static float zmax = 0.0f;
    static uint64_t tprev = 0;
    static uint32_t dtmax = 0;
    while(tail != head)
    {
        const Sample& s = ring[tail];
        if(fabsf(s.acc.z) > zmax)
            zmax = fabsf(s.acc.z);
        if(tprev != 0 && (uint32_t)(s.t_us - tprev) > dtmax)
            dtmax = (uint32_t)(s.t_us - tprev);
        tprev = s.t_us;
        n++;
        tail = (tail + 1) & (RING_SIZE - 1);
    };

    static uint32_t last = 0;
    if(millis() - last >= 1000)
    {
        last = millis();
        BNO086::SensorStats la = imu.sensorStats(BNO086::LINEAR_ACCELERATION);
        BNO086::SensorStats rv = imu.sensorStats(BNO086::ROTATION_VECTOR);
        Serial.printf("lin.acc %lu/s (granted %lu us, missed %lu)  rv missed %lu  |z|max %.2f m/s2  max dt %lu us  overruns %lu  resets %lu\n",
            (unsigned long)n, (unsigned long)la.granted_us, (unsigned long)la.gaps,
            (unsigned long)rv.gaps, zmax, (unsigned long)dtmax,
            (unsigned long)overruns, (unsigned long)imu.stats().resets);
        n = 0;
        zmax = 0.0f;
        dtmax = 0;
    };
};
