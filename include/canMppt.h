/**
 * @file    canMppt.h
 * @brief   CAN interface: battery data and commands in, telemetry out.
 */

#ifndef __CAN_MPPT_H__
#define __CAN_MPPT_H__

#include "canmanager.h"
#include "const.h"
#include "IOManagement.h"

/// CAN node for the MPPT board. README.md lists every message.
class CANMPPT : public CANManager {
public:
    /**
         * @brief   Opens the CAN peripheral.
         * @param   canPort    CAN peripheral to use.
         * @param   pins       Pin mapping for the peripheral.
         * @param   frequency  Bus bit rate. [bit/s]
         */
    CANMPPT(CAN_TypeDef* canPort, CAN_PINS pins,
            int frequency = DEFAULT_CAN_FREQ);

    /**
         * @brief   Applies one received message. Unknown IDs are ignored.
         * @param   msg  Received message.
         */
    void readHandler(CAN_message_t msg) override;

    /**
         * @brief   Transmits the board status and the data of every string.
         */
    void sendMPPTData();
};

#endif  // __CAN_MPPT_H__
