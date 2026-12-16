#include "rc_input.h"

#ifdef DEBUG_PLOT
int16_t rcRaw[RC_DEBUG_CHANNELS];
#endif

#if RC_MODE == RC_MODE_SBUS

#include <sbus.h>

static bfs::SbusRx sbus(&RC_SERIAL, RC_RX_PIN, RC_TX_PIN, SBUS_INVERTED);

void rcBegin()
{
    sbus.Begin();
}

bool rcRead(int16_t &throttle, int16_t &steering, int16_t &weapon)
{
    if (!sbus.Read())
        return false;
    const bfs::SbusData &data = sbus.data();
#ifdef DEBUG_PLOT
    for (uint8_t i = 0; i < RC_DEBUG_CHANNELS; i++)
        rcRaw[i] = data.ch[i];
#endif
    if (data.failsafe)
        return false; // not counted as valid, so the timeout in main stops the robot
    throttle = data.ch[CH_THROTTLE - 1];
    steering = data.ch[CH_STEERING - 1];
    weapon = data.ch[CH_WEAPON - 1];
    return true;
}

#elif RC_MODE == RC_MODE_IBUS

#include <IBusBM.h>

static IBusBM ibus;
static uint8_t lastFrameCount = 0;

void rcBegin()
{
    ibus.begin(RC_SERIAL, IBUSBM_NOTIMER, RC_RX_PIN, RC_TX_PIN);
}

bool rcRead(int16_t &throttle, int16_t &steering, int16_t &weapon)
{
    ibus.loop();
    if (ibus.cnt_rec == lastFrameCount)
        return false;
    lastFrameCount = ibus.cnt_rec;
#ifdef DEBUG_PLOT
    for (uint8_t i = 0; i < RC_DEBUG_CHANNELS; i++)
        rcRaw[i] = ibus.readChannel(i);
#endif
    throttle = ibus.readChannel(CH_THROTTLE - 1);
    steering = ibus.readChannel(CH_STEERING - 1);
    weapon = ibus.readChannel(CH_WEAPON - 1);
    return true;
}

#elif RC_MODE == RC_MODE_PWM

#include <driver/gpio.h>

static const uint8_t pwmPins[3] = {PWM_THROTTLE_PIN, PWM_STEERING_PIN, PWM_WEAPON_PIN};
static volatile uint32_t riseUs[3];
static volatile uint16_t widthUs[3]; // 0 until the first pulse on that pin
static volatile uint32_t pulseCount;
static uint32_t lastPulseCount = 0;

// Timestamps both edges, so the width is the time the pin was HIGH.
static void IRAM_ATTR onEdge(void *arg)
{
    uint8_t i = (uint8_t)(uintptr_t)arg;
    uint32_t now = micros();
    if (gpio_get_level((gpio_num_t)pwmPins[i]))
    {
        riseUs[i] = now;
    }
    else
    {
        uint32_t width = now - riseUs[i];
        widthUs[i] = width > 0xFFFF ? 0xFFFF : (uint16_t)width;
        pulseCount++;
    }
}

void rcBegin()
{
    for (uint8_t i = 0; i < 3; i++)
    {
        pinMode(pwmPins[i], INPUT);
        attachInterruptArg(pwmPins[i], onEdge, (void *)(uintptr_t)i, CHANGE);
    }
}

bool rcRead(int16_t &throttle, int16_t &steering, int16_t &weapon)
{
    uint32_t count = pulseCount;
    if (count == lastPulseCount)
        return false;
    lastPulseCount = count;

    uint16_t w[3] = {widthUs[0], widthUs[1], widthUs[2]};
#ifdef DEBUG_PLOT
    for (uint8_t i = 0; i < 3; i++)
        rcRaw[i] = w[i];
#endif
    for (uint8_t i = 0; i < 3; i++)
        if (w[i] < PWM_VALID_MIN_US || w[i] > PWM_VALID_MAX_US)
            return false;

    throttle = w[0];
    steering = w[1];
    weapon = w[2];
    return true;
}

#else
#error "Unknown RC_MODE"
#endif
