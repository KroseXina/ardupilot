#include "AP_DroneCAN_XTWeight.h"

#if HAL_ENABLE_DRONECAN_DRIVERS

bool AP_DroneCAN_XTWeight::handle(const AP_HAL::CANFrame &frame)
{
    const uint32_t id = frame.id & AP_HAL::CANFrame::MaskExtID;
    const uint8_t dlc = AP_HAL::CANFrame::dlcToDataLength(frame.dlc);

    switch (id & 0xF) {
    case 0x6: {
        // correction frame, apply it to the samples collected so far
        if (dlc >= 6 && _count > 0) {
            const uint32_t avg_weight = (_total_weight / _count) + _cor;
            WITH_SEMAPHORE(_sem);
            _weight_kg = avg_weight / 1000.0f;
            _new_data = true;
        }
        _cor = (frame.data[5] << 8) | frame.data[4];
        _total_weight = 0;
        _count = 0;
        break;
    }
    case 0x0: {
        // data frame, 24 bit little endian sample in grams
        if (dlc < 7) {
            break;
        }
        const uint32_t sample = ((uint32_t)frame.data[6] << 16) |
                                ((uint32_t)frame.data[5] << 8) |
                                (uint32_t)frame.data[4];
        _total_weight += sample;
        _count++;
        break;
    }
    default:
        break;
    }

    return true;
}

bool AP_DroneCAN_XTWeight::get_weight(float &weight_kg)
{
    WITH_SEMAPHORE(_sem);
    if (!_new_data) {
        return false;
    }
    weight_kg = _weight_kg;
    _new_data = false;
    return true;
}

#endif // HAL_ENABLE_DRONECAN_DRIVERS
