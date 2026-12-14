/**
 * @file    canMppt.cpp
 * @brief   CAN interface: battery data and commands in, telemetry out.
 */

#include "canMppt.h"
#include "mppt.h"

CANMPPT::CANMPPT(CAN_TypeDef* canPort, CAN_PINS pins, int frequency)
    : CANManager(canPort, pins, frequency) {};

// =============================================================================
// Receive
// =============================================================================

void CANMPPT::readHandler(CAN_message_t msg) {
    uint8_t* data = msg.buf;
    switch (msg.id) {
        case 0x050:  // Output capacitor discharge command
            setCapDischarge(*data);
            break;
        case 0x051:  // Overvoltage fault reset command
            clearOVFaultReset(*data);
            break;
        case 0x101:  // Pack current, 0.1 A/bit, and state of charge, 0.5 %/bit
            // Decoded as unsigned. A negative current would read as a large
            // positive one, so confirm the BMS format before relying on it.
            packCurrent = ((data[0] << 8) + data[1]) * 0.1;
            packSOC = (float)(data[4]) / 2;
            packStatusTime = millis();
            break;
        case 0x103:  // Charge current limit, 1 A/bit, low byte first
            packChargeCurrentLimit =
                (float)(*(uint16_t*)data) * CONST_CURR_SAFETY_MULT;
            chargeLimitTime = millis();
            break;
        default:
            break;
    }
}

// =============================================================================
// Transmit
// =============================================================================

void CANMPPT::sendMPPTData() {
    this->sendMessage(0x400, (void*)&boostEnabled, sizeof(boostEnabled));
    this->sendMessage(0x401, (void*)&chargeMode, sizeof(ChargeMode));

    // Each string has five consecutive IDs, starting at 0x402. The third was
    // string temperature. It is not sent, because the board has no thermistor.
    for (int i = 0; i < NUM_ARRAYS; i++) {
        int id = 0x402 + 5 * i;
        volatile ArrayData& data = arrayData[i];
        this->sendMessage(id, (void*)&data.voltage, sizeof(float));
        this->sendMessage(id + 1, (void*)&data.current, sizeof(float));
        this->sendMessage(id + 3, (void*)&data.dutyCycle, sizeof(float));

        // A target of -1 reports that the converter is held off.
        if (chargeMode == ChargeMode::MPPT) {
            this->sendMessage(id + 4, (void*)&targetVoltage[i], sizeof(float));
        } else {
            float temp = -1;
            this->sendMessage(id + 4, (void*)&temp, sizeof(float));
        }
    }
}
