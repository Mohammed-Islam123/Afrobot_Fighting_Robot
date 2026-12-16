#ifndef HOVERBOARD_H
#define HOVERBOARD_H

#include "config.h"

struct SerialCommand
{
    uint16_t start;
    int16_t steer;
    int16_t speed;
    uint16_t checksum;
};

class HoverboardDriver
{
public:
    void begin();
    void send(int16_t uSteer, int16_t uSpeed);

private:
    SerialCommand command;
};

#endif // HOVERBOARD_H
