#pragma once

#include "AP_DroneCAN_Custom.h"

#if HAL_ENABLE_DRONECAN_DRIVERS

/*
  Parsers for the private battery protocols carried on the same physical
  bus as DroneCAN:

  1) "format battery": multi frame payloads with message type 0x1092, the
     last byte of every frame is a tail byte (start/end/toggle) and the
     first two bytes of a transfer are a CRC16 which is not checked.
     One CAN source node ID per battery.

  2) ANX battery (protocol V1.0): 14S real time data with message type 721.
     The framing is carried in the CAN ID (packet index in bits 9..4 and a
     last packet flag in bit 3), there is no tail byte and all 8 data bytes
     belong to the logical message. Only the 14S real time message is
     parsed, every other ANX message is ignored. The BMS expects the
     flight controller to send the 0x2E4 handshake at 1Hz, which is done
     from update().
 */

class AP_DroneCAN_XTBatt : public AP_DroneCAN_CustomHandler {
public:
    // maximum number of format batteries tracked on one bus
    static const uint8_t MAX_BAT_NUM = 8;
    // maximum number of ANX batteries tracked on one bus
    static const uint8_t MAX_ANX_NUM = 4;

    // ANX handshake request: message type 740 / 0x2E4, single frame
    static constexpr uint32_t ANX_HANDSHAKE_ID = 0x1724040BU;
    static constexpr uint8_t ANX_HANDSHAKE_DATA = 0xA1;

    // ANX 14S real time data: message type 721 / 0x2D1
    static constexpr uint32_t ANX_ID_MASK = 0x1FFFFC00U;
    static constexpr uint32_t ANX_ID_VALUE = 0x168C0400U;

    // format battery
    uint32_t id_mask() const override { return 0x00FFFF00U; }
    uint32_t id_value() const override { return 0x00109200U; }

    // this handler serves both battery protocols
    bool matches(uint32_t id) const override;

    const char *name() const override { return "XTBatt"; }
    void set_dronecan(AP_DroneCAN *dronecan) override { _dronecan = dronecan; }
    bool handle(const AP_HAL::CANFrame &frame) override;

    // called regularly from the DroneCAN thread, sends the ANX handshake
    void update();

    // number of frames seen, for diagnostics
    uint32_t rx_count() const { return _rx_count; }

private:
    struct RxState {
        uint8_t bat_id;
        uint8_t payload[64];
        uint8_t offset;
        bool toggle;
        bool receiving;
    };

    struct AnxRxState {
        uint8_t src_id;
        uint8_t payload[40];
        uint8_t offset;
        uint8_t expected_count;
        bool receiving;
        bool used;
    };

    void parse_battery(const uint8_t *payload, uint8_t len, uint8_t node_id);
    void parse_anx_battery(const uint8_t *payload, uint8_t len, uint8_t src_id);
    bool handle_anx(const AP_HAL::CANFrame &frame, uint32_t id);

    RxState _rx[MAX_BAT_NUM] {};
    AnxRxState _anx[MAX_ANX_NUM] {};
    AP_DroneCAN *_dronecan;
    uint32_t _rx_count;
    uint32_t _last_handshake_ms;
    uint32_t _handshake_count;
};

#endif // HAL_ENABLE_DRONECAN_DRIVERS
