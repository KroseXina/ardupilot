#pragma once

/*
  Support for private 29-bit protocols sharing the physical bus with DroneCAN.

  A handler is registered on the CanardInterface of one AP_DroneCAN driver.
  Every received extended frame is offered to the registered handlers before
  it reaches canard; a frame matching (id & id_mask()) == id_value() is
  consumed by the handler and never passed to canard. Normal DroneCAN
  traffic (GPS, ESCs, ...) is therefore unaffected.

  Handlers run in the DroneCAN receive thread and must not block.
 */

#include <AP_HAL/AP_HAL.h>

#if HAL_ENABLE_DRONECAN_DRIVERS

class AP_DroneCAN;

class AP_DroneCAN_CustomHandler {
public:
    virtual ~AP_DroneCAN_CustomHandler() = default;

    // mask/value pair selecting the extended CAN IDs owned by this handler.
    // Both must fit in the 29 bit extended ID (<= 0x1FFFFFFF)
    virtual uint32_t id_mask() const = 0;
    virtual uint32_t id_value() const = 0;

    // short name, used for debug messages
    virtual const char *name() const = 0;

    // called once from AP_DroneCAN::init()
    virtual void set_dronecan(AP_DroneCAN *dronecan) = 0;

    // return true if the frame was consumed
    virtual bool handle(const AP_HAL::CANFrame &frame) = 0;

    // handlers owning more than one protocol may override this
    virtual bool matches(uint32_t id) const {
        return (id & id_mask()) == id_value();
    }
};

#endif // HAL_ENABLE_DRONECAN_DRIVERS
