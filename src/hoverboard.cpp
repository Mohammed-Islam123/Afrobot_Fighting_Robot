#include "hoverboard.h"

void HoverboardDriver::begin()
{
    HOVER_SERIAL.begin(HOVER_BAUD, SERIAL_8N1, HOVER_RX_PIN, HOVER_TX_PIN);
}

void HoverboardDriver::send(int16_t uSteer, int16_t uSpeed)
{
    command.start = (uint16_t)HOVER_START_FRAME;
    command.steer = uSteer;
    command.speed = uSpeed;
    command.checksum = (uint16_t)(command.start ^ command.steer ^ command.speed);
    HOVER_SERIAL.write((uint8_t *)&command, sizeof(command));
}
