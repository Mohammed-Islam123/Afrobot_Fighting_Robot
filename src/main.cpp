#include "config.h"
#include "hoverboard.h"
#include "rc_input.h"

HoverboardDriver hoverboard;

int16_t targetSpeed = 0;
int16_t targetSteer = 0;
bool weaponOn = false;
bool gotValidFrame = false;
unsigned long lastValidFrameMs = 0;
unsigned long lastSendMs = 0;

#ifdef DEBUG_PLOT
// Teleplot format: one ">name:value" line per value. Monitor only, see README.
void printDebug(unsigned long now, bool signalOk)
{
    static unsigned long lastPrintMs = 0;
    if ((now - lastPrintMs) < DEBUG_PRINT_INTERVAL_MS)
        return;
    lastPrintMs = now;
    for (uint8_t i = 0; i < RC_DEBUG_CHANNELS; i++)
        Serial.printf(">CH%u:%d\n", i + 1, rcRaw[i]);
    Serial.printf(">speed:%d\n>steer:%d\n>weapon:%d\n>signalOk:%d\n",
                  signalOk ? targetSpeed : 0, signalOk ? targetSteer : 0,
                  signalOk && weaponOn, signalOk);
}
#endif

// Maps a raw radio value to -limit..limit and zeroes the deadzone around center.
int16_t stickToCommand(int16_t raw, int16_t limit)
{
    raw = constrain(raw, RC_MIN, RC_MAX);
    int16_t value = map(raw, RC_MIN, RC_MAX, -limit, limit);
    return abs(value) <= STICK_DEADZONE ? 0 : value;
}

void setup()
{
    pinMode(WEAPON_PIN, OUTPUT);
    digitalWrite(WEAPON_PIN, LOW);
    rcBegin();
#ifdef DEBUG_PLOT
    Serial.begin(115200); // the hoverboard UART stays closed: debug builds never drive
#else
    hoverboard.begin();
#endif
}

void loop()
{
    int16_t rawThrottle, rawSteering, rawWeapon;
    if (rcRead(rawThrottle, rawSteering, rawWeapon))
    {
        targetSpeed = stickToCommand(rawThrottle, SPEED_LIMIT);
        targetSteer = STEER_SIGN * stickToCommand(rawSteering, STEER_LIMIT);
        weaponOn = rawWeapon <= WEAPON_ON_MAX_RAW;
        gotValidFrame = true;
        lastValidFrameMs = millis();
    }

    unsigned long now = millis();
    bool signalOk = gotValidFrame && (now - lastValidFrameMs) <= SIGNAL_TIMEOUT_MS;

#ifdef DEBUG_PLOT
    printDebug(now, signalOk); // weapon pin stays LOW, no hoverboard frames
#else
    // Weapon is LOW until a valid frame arrives and whenever the signal is lost.
    digitalWrite(WEAPON_PIN, signalOk && weaponOn ? HIGH : LOW);

    // Keep sending even when stopped: the hoverboard firmware cuts motors if frames stop.
    if ((now - lastSendMs) >= SEND_INTERVAL_MS)
    {
        hoverboard.send(signalOk ? targetSteer : 0, signalOk ? targetSpeed : 0);
        lastSendMs = now;
    }
#endif
}
