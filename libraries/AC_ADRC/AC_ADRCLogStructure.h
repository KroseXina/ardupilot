#pragma once

#include <AP_Logger/LogStructure.h>

#define LOG_IDS_FROM_ADRC \
        LOG_ADRC_R_MSG, \
        LOG_ADRC_P_MSG

// 速率环扰动观测器日志：实测角速度、观测角速度、扰动估计、前馈输出
struct PACKED log_ADRC_Rate {
        LOG_PACKET_HEADER;
        uint64_t time_us;
        float rate;
        float z1;
        float z2;
        float ff;
};

#define LOG_STRUCTURE_FROM_ADRC   \
        { LOG_ADRC_R_MSG, sizeof(log_ADRC_Rate), \
        "ADRR", "Qffff", "TimeUS,Rate,Z1,Z2,FF", "srrnn", "F----" }, \
        { LOG_ADRC_P_MSG, sizeof(log_ADRC_Rate), \
        "ADRP", "Qffff", "TimeUS,Rate,Z1,Z2,FF", "srrnn", "F----" }
