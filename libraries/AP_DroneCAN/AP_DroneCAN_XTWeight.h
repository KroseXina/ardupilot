#pragma once

#include "AP_DroneCAN_Custom.h"

#if HAL_ENABLE_DRONECAN_DRIVERS

/*
  Parser for the load-cell ("weight") private protocol:
  0x81320 carries 24 bit samples, 0x81326 carries a 16 bit correction value
  which is applied to the average of the samples collected so far.
 */

class AP_DroneCAN_XTWeight : public AP_DroneCAN_CustomHandler {
public:
    uint32_t id_mask() const override { return 0x1FFFFFF0U; }
    uint32_t id_value() const override { return 0x00081320U; }
    const char *name() const override { return "XTWeight"; }
    void set_dronecan(AP_DroneCAN *dronecan) override { _dronecan = dronecan; }
    bool handle(const AP_HAL::CANFrame &frame) override;

    // return true and fill in weight_kg if a new value is available
    bool get_weight(float &weight_kg);

private:
    HAL_Semaphore _sem;
    float _weight_kg;
    bool _new_data;
    uint16_t _cor;
    uint32_t _total_weight;
    uint8_t _count;
    AP_DroneCAN *_dronecan;
};

#endif // HAL_ENABLE_DRONECAN_DRIVERS
