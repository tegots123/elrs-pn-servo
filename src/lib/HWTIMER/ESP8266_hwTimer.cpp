#if defined(PLATFORM_ESP8266)
#include "hwTimer.h"

void (*hwTimer::callbackTick)() = nullptr;
void (*hwTimer::callbackTock)() = nullptr;

volatile bool hwTimer::running = false;
volatile bool hwTimer::isTick = false;

volatile uint32_t hwTimer::HWtimerInterval = TimerIntervalUSDefault;
volatile int32_t hwTimer::PhaseShift = 0;
volatile int32_t hwTimer::FreqOffset = 0;

// Internal implementation specific variables
static uint32_t NextTimeout;

#define HWTIMER_TICKS_PER_US 5
#define HWTIMER_PRESCALER (clockCyclesPerMicrosecond() / HWTIMER_TICKS_PER_US)

void hwTimer::init(void (*callbackTick)(), void (*callbackTock)())
{
    hwTimer::callbackTick = callbackTick;
    hwTimer::callbackTock = callbackTock;
    timer0_isr_init();
    running = false;
}

void hwTimer::stop()
{
    if (running)
    {
        timer0_detachInterrupt();
        running = false;
    }
}

void ICACHE_RAM_ATTR hwTimer::resume()
{
    if (!running)
    {
        noInterrupts();
        timer0_attachInterrupt(hwTimer::callback);
        // We want the timer to fire tock() ASAP after enabling
        // tock() should always be the first event to maintain consistency
        isTick = false;
#if defined(TARGET_TX)
        NextTimeout = ESP.getCycleCount() + HWtimerInterval;
#else
        // Fire the timer in 20us to get it started close to the correct starting time and phase.
        // The 20us delay is requied to allow the transceiver IRQ enough time to return and finish IsrCallback().
        // If it does not there is a chance that the IRQ will not be cleared and the radio will hang. 
        NextTimeout = ESP.getCycleCount() + (20 * HWTIMER_TICKS_PER_US * HWTIMER_PRESCALER);
#endif
        timer0_write(NextTimeout);
        interrupts();

        running = true;
    }
}

void hwTimer::updateInterval(uint32_t newTimerInterval)
{
    // timer should not be running when updateInterval() is called
    HWtimerInterval = newTimerInterval * (HWTIMER_TICKS_PER_US * HWTIMER_PRESCALER);
}

void ICACHE_RAM_ATTR hwTimer::phaseShift(int32_t newPhaseShift)
{
    int32_t minTicks = -(HWtimerInterval >> 2);
    int32_t maxTicks = (HWtimerInterval >> 2);

    // Convert microseconds to ticks first, then clamp to the valid tick range
    int32_t newPhaseShiftTicks = newPhaseShift * HWTIMER_TICKS_PER_US * HWTIMER_PRESCALER;
    PhaseShift = constrain(newPhaseShiftTicks, minTicks, maxTicks);
}

// The next timeout is relative to the previous one. If interrupts were held off
// for longer than that (bit-banged ESC/servo programming does this for ~1 ms),
// it is already in the past and timer0 would not fire again until the cycle
// counter wraps (~53 s at 80 MHz): the link drops and LostConnection() spins
// waiting for a tock until the soft WDT reboots. Push it just ahead instead.
static inline void ICACHE_RAM_ATTR writeNextTimeout()
{
    const uint32_t minAhead = 10 * clockCyclesPerMicrosecond();
    const uint32_t now = ESP.getCycleCount();
    if ((int32_t)(NextTimeout - now) < (int32_t)minAhead)
        NextTimeout = now + minAhead;
    timer0_write(NextTimeout);
}

void ICACHE_RAM_ATTR hwTimer::callback()
{
    if (running)
    {
#if defined(TARGET_TX)
        NextTimeout += HWtimerInterval;
        writeNextTimeout();
        callbackTock();
#else
        NextTimeout += (HWtimerInterval >> 1) + (FreqOffset * HWTIMER_PRESCALER);
        if (hwTimer::isTick)
        {
            writeNextTimeout();
            callbackTick();
        }
        else
        {
            NextTimeout += PhaseShift;
            writeNextTimeout();
            PhaseShift = 0;
            callbackTock();
        }
        hwTimer::isTick = !hwTimer::isTick;
#endif
    }
}

#endif
