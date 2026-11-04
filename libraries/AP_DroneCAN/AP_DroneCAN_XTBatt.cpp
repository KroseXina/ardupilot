#include "AP_DroneCAN_XTBatt.h"

#if HAL_ENABLE_DRONECAN_DRIVERS

#include "AP_DroneCAN.h"
#include <AP_BattMonitor/AP_BattMonitor_config.h>

#if AP_BATTERY_UAVCAN_BATTERYINFO_ENABLED
#include <AP_BattMonitor/AP_BattMonitor_DroneCAN.h>
#endif

// convert a percentage which may be scaled by 100 into 0..100
static uint8_t to_pct(uint32_t value)
{
    if (value > 100) {
        value = (value + 50) / 100;
    }
    return (uint8_t)MIN(value, 100U);
}

bool AP_DroneCAN_XTBatt::matches(uint32_t id) const
{
    return (id & id_mask()) == id_value() || (id & ANX_ID_MASK) == ANX_ID_VALUE;
}

bool AP_DroneCAN_XTBatt::handle(const AP_HAL::CANFrame &frame)
{
    const uint32_t id = frame.id & AP_HAL::CANFrame::MaskExtID;

    if ((id & ANX_ID_MASK) == ANX_ID_VALUE) {
        return handle_anx(frame, id);
    }

    const uint8_t node_id = id & 0x7F;

    // find the receive state for this battery, or allocate a new slot
    RxState *rx = nullptr;
    for (uint8_t i = 0; i < MAX_BAT_NUM; i++) {
        if (_rx[i].bat_id == node_id) {
            rx = &_rx[i];
            break;
        }
    }
    if (rx == nullptr) {
        for (uint8_t i = 0; i < MAX_BAT_NUM; i++) {
            if (_rx[i].bat_id == 0) {
                rx = &_rx[i];
                rx->bat_id = node_id;
                rx->offset = 0;
                rx->receiving = false;
                break;
            }
        }
    }
    if (rx == nullptr) {
        // no room to track this battery
        return true;
    }

    _rx_count++;

    const uint8_t dlc = AP_HAL::CANFrame::dlcToDataLength(frame.dlc);
    if (dlc < 1) {
        return true;
    }

    const uint8_t tail_byte = frame.data[dlc - 1];
    const bool toggle = (tail_byte & 0x20) != 0;

    if (tail_byte & 0x80) {
        // start of transfer, the first two bytes hold a CRC which we do not check
        if (dlc < 3) {
            return true;
        }
        const uint8_t copy_len = dlc - 3;
        if (copy_len > sizeof(rx->payload)) {
            rx->receiving = false;
            return true;
        }
        rx->receiving = true;
        rx->offset = 0;
        rx->toggle = toggle;
        memcpy(&rx->payload[0], &frame.data[2], copy_len);
        rx->offset = copy_len;

        if (tail_byte & 0x40) {
            // single frame transfer
            rx->receiving = false;
            parse_battery(rx->payload, rx->offset, node_id);
        }
        return true;
    }

    if (!rx->receiving) {
        return true;
    }
    if (toggle == rx->toggle) {
        // toggle did not flip, abandon this transfer
        rx->receiving = false;
        return true;
    }
    const uint8_t copy_len = dlc - 1;
    if ((uint16_t)rx->offset + copy_len > sizeof(rx->payload)) {
        rx->receiving = false;
        rx->offset = 0;
        return true;
    }
    rx->toggle = toggle;
    memcpy(&rx->payload[rx->offset], frame.data, copy_len);
    rx->offset += copy_len;

    if (tail_byte & 0x40) {
        rx->receiving = false;
        parse_battery(rx->payload, rx->offset, node_id);
    }

    return true;
}

void AP_DroneCAN_XTBatt::parse_battery(const uint8_t *payload, uint8_t len, uint8_t node_id)
{
    // payload layout:
    //   [4..5]  voltage   u16, 0.01V
    //   [6..7]  current   i16, 0.01A
    //   [8..9]  temperature i16, degC
    //   [10..11] state of charge u16, %
    //   [14..15] state of health u16, %
    if (payload == nullptr || len < 16) {
        return;
    }

    const float voltage = (payload[4] | (payload[5] << 8)) / 100.0f;
    const int16_t current_raw = (int16_t)(payload[6] | (payload[7] << 8));
    const int16_t temperature = (int16_t)(payload[8] | (payload[9] << 8));
    const uint16_t soc_raw = payload[10] | (payload[11] << 8);
    const uint16_t soh_raw = payload[14] | (payload[15] << 8);

#if AP_BATTERY_UAVCAN_BATTERYINFO_ENABLED
    AP_BattMonitor_DroneCAN::handle_xt_battery_info(
        _dronecan, node_id,
        voltage,
        current_raw / 100.0f,
        temperature,
        to_pct(soc_raw),
        (soh_raw == 0) ? UAVCAN_EQUIPMENT_POWER_BATTERYINFO_STATE_OF_HEALTH_UNKNOWN : to_pct(soh_raw));
#endif
}

/*
  ANX battery: the packet index and the last packet flag are in the CAN ID,
  the free running packet count starts at zero for every logical message
 */
bool AP_DroneCAN_XTBatt::handle_anx(const AP_HAL::CANFrame &frame, uint32_t id)
{
    const uint8_t src_id = id & 0x07;
    const uint8_t packet_count = (id >> 4) & 0x3F;
    const bool last_packet = (id & 0x08) != 0;
    const uint8_t dlc = AP_HAL::CANFrame::dlcToDataLength(frame.dlc);

    AnxRxState *rx = nullptr;
    for (uint8_t i = 0; i < MAX_ANX_NUM; i++) {
        if (_anx[i].used && _anx[i].src_id == src_id) {
            rx = &_anx[i];
            break;
        }
    }
    if (rx == nullptr) {
        for (uint8_t i = 0; i < MAX_ANX_NUM; i++) {
            if (!_anx[i].used) {
                rx = &_anx[i];
                rx->used = true;
                rx->src_id = src_id;
                rx->offset = 0;
                rx->expected_count = 0;
                rx->receiving = false;
                break;
            }
        }
    }
    if (rx == nullptr) {
        // no room to track this battery
        return true;
    }

    _rx_count++;

    if (packet_count == 0) {
        // start of a new transfer
        rx->offset = 0;
        rx->expected_count = 0;
        rx->receiving = true;
    }
    if (!rx->receiving || packet_count != rx->expected_count) {
        // a packet was lost, drop the rest of this transfer
        rx->receiving = false;
        return true;
    }
    if ((uint16_t)rx->offset + dlc > sizeof(rx->payload)) {
        rx->receiving = false;
        return true;
    }

    memcpy(&rx->payload[rx->offset], frame.data, dlc);
    rx->offset += dlc;
    rx->expected_count++;

    if (!last_packet) {
        return true;
    }

    rx->receiving = false;

    // the first two bytes of the transfer are a CRC16 over the payload,
    // which is not checked here
    if (rx->offset > 2) {
        parse_anx_battery(&rx->payload[2], rx->offset - 2, src_id);
    }

    return true;
}

void AP_DroneCAN_XTBatt::parse_anx_battery(const uint8_t *payload, uint8_t len, uint8_t src_id)
{
    // 14S real time data, payload after the 2 byte CRC, little endian:
    //   [0..1]  pack voltage    u16, 10mV
    //   [2..3]  pack current    i16, 10mA, positive when charging
    //   [4..5]  state of charge u16, 0.1%
    //   [6..7]  pack temperature i16, 0.1 degC
    //   [8..9]  pack status, ignored
    //   [10..]  14 cell voltages u16, mV, ignored
    if (payload == nullptr || len < 8) {
        return;
    }

    const float voltage = (payload[0] | (payload[1] << 8)) / 100.0f;
    const int16_t current_raw = (int16_t)(payload[2] | (payload[3] << 8));
    const uint16_t soc_raw = payload[4] | (payload[5] << 8);
    const int16_t temperature_raw = (int16_t)(payload[6] | (payload[7] << 8));
    const uint8_t soc_pct = (uint8_t)MIN(soc_raw / 10U, 100U);

#if AP_BATTERY_UAVCAN_BATTERYINFO_ENABLED
    // this protocol does not report the state of health in the real time
    // message, only in the parameter message which is not parsed
    AP_BattMonitor_DroneCAN::handle_xt_battery_info(
        _dronecan, src_id,
        voltage,
        current_raw / 100.0f,
        temperature_raw / 10.0f,
        soc_pct,
        UAVCAN_EQUIPMENT_POWER_BATTERYINFO_STATE_OF_HEALTH_UNKNOWN);
#endif
}

/*
  the ANX BMS expects a 1Hz handshake from the flight controller, send it
  from the DroneCAN thread
 */
void AP_DroneCAN_XTBatt::update()
{
    if (_dronecan == nullptr) {
        return;
    }

    const uint32_t now_ms = AP_HAL::millis();
    if (now_ms - _last_handshake_ms < 1000) {
        return;
    }
    _last_handshake_ms = now_ms;

    const uint8_t data = ANX_HANDSHAKE_DATA;
    AP_HAL::CANFrame frame(ANX_HANDSHAKE_ID | AP_HAL::CANFrame::FlagEFF, &data, 1);
    if (_dronecan->send_custom_frame(frame)) {
        _handshake_count++;
    }
}

#endif // HAL_ENABLE_DRONECAN_DRIVERS
