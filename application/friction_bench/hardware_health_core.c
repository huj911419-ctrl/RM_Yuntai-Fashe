#include "hardware_health_core.h"
#include "dm_mit_drive.h"
#include "feeder_control.h"
#include "friction_control.h"
#include "pitch_aim_core.h"
#include <stdio.h>
#include <string.h>

typedef struct
{
    uint32_t mask;
    const char *label;
} FaultLabel_s;

static void FormatBitmask(uint32_t fault, const FaultLabel_s *table, size_t count,
                          char *buf, size_t size)
{
    if (buf == NULL || size == 0U)
    {
        return;
    }
    buf[0] = '\0';
    if (fault == 0U)
    {
        (void)snprintf(buf, size, "%s", "无");
        return;
    }

    size_t used = 0U;
    uint32_t remaining = fault;
    for (size_t i = 0U; i < count; ++i)
    {
        if ((fault & table[i].mask) == 0U)
        {
            continue;
        }
        remaining &= ~table[i].mask;
        const char *sep = used > 0U ? "+" : "";
        size_t sep_len = strlen(sep);
        size_t lbl_len = strlen(table[i].label);
        if (used + sep_len + lbl_len + 1U > size)
        {
            break;
        }
        memcpy(buf + used, sep, sep_len);
        used += sep_len;
        memcpy(buf + used, table[i].label, lbl_len);
        used += lbl_len;
        buf[used] = '\0';
    }
    if (remaining != 0U)
    {
        char hex[20];
        const char *sep = used > 0U ? "+" : "";
        int n = snprintf(hex, sizeof(hex), "%s0x%lx", sep, (unsigned long)remaining);
        if (n > 0 && used + (size_t)n + 1U <= size)
        {
            memcpy(buf + used, hex, (size_t)n + 1U);
        }
    }
    if (used == 0U && buf[0] == '\0')
    {
        (void)snprintf(buf, size, "0x%lx", (unsigned long)fault);
    }
}

void HwLinkTrackerInit(HwLinkTracker_s *tracker)
{
    if (tracker == NULL)
    {
        return;
    }
    *tracker = (HwLinkTracker_s){0};
}

void HwLinkTrackerStep(HwLinkTracker_s *tracker, bool is_online, uint32_t now_ms)
{
    if (tracker == NULL)
    {
        return;
    }
    if (is_online)
    {
        if (!tracker->online && tracker->ever_online)
        {
            uint32_t dur = now_ms - tracker->offline_since_ms;
            if (dur > tracker->max_outage_ms)
            {
                tracker->max_outage_ms = dur;
            }
            tracker->last_offline_ms = now_ms;
        }
        tracker->online = true;
        tracker->ever_online = true;
        return;
    }

    if (tracker->online)
    {
        ++tracker->drop_count;
        tracker->offline_since_ms = now_ms;
        tracker->last_offline_ms = now_ms;
    }
    else if (tracker->ever_online)
    {
        uint32_t dur = now_ms - tracker->offline_since_ms;
        if (dur > tracker->max_outage_ms)
        {
            tracker->max_outage_ms = dur;
        }
        tracker->last_offline_ms = now_ms;
    }
    tracker->online = false;
}

uint32_t HwLinkTrackerCurrentOutageMs(const HwLinkTracker_s *tracker, uint32_t now_ms)
{
    if (tracker == NULL || tracker->online || !tracker->ever_online)
    {
        return 0U;
    }
    return now_ms - tracker->offline_since_ms;
}

void HwLinkTrackerResetHistory(HwLinkTracker_s *tracker, uint32_t now_ms)
{
    (void)now_ms;
    if (tracker == NULL)
    {
        return;
    }
    tracker->drop_count = 0U;
    tracker->max_outage_ms = 0U;
    tracker->last_offline_ms = 0U;
    if (tracker->online)
    {
        tracker->ever_online = true;
    }
    else
    {
        tracker->ever_online = false;
        tracker->offline_since_ms = 0U;
    }
}

const char *HwS1Name(uint8_t s1)
{
    switch (s1)
    {
        case 1U: return "上(停)";
        case 3U: return "中(低速)";
        case 2U: return "下(高速)";
        default: return "未知";
    }
}

const char *HwS2Name(uint8_t s2)
{
    switch (s2)
    {
        case 1U: return "上";
        case 3U: return "中";
        case 2U: return "下";
        default: return "未知";
    }
}

void HwFormatFrictionFault(uint32_t fault, char *buf, size_t size)
{
    static const FaultLabel_s table[] = {
        {FRICTION_FAULT_CONFIG,      "配置错"},
        {FRICTION_FAULT_COMMAND,     "命令超时"},
        {FRICTION_FAULT_OFFLINE,     "电机掉线"},
        {FRICTION_FAULT_TEMPERATURE, "超温"},
        {FRICTION_FAULT_TIMING,      "周期异常"},
        {FRICTION_FAULT_DRIVER,      "CAN发失败"},
    };
    FormatBitmask(fault, table, sizeof(table) / sizeof(table[0]), buf, size);
}

void HwFormatFeederFault(uint32_t fault, char *buf, size_t size)
{
    static const FaultLabel_s table[] = {
        {FEEDER_CONFIG,       "配置错"},
        {FEEDER_INPUT,        "输入异常"},
        {FEEDER_FEEDBACK,     "电机断连"},
        {FEEDER_TIMING,       "周期异常"},
        {FEEDER_NUMERIC,      "数值异常"},
        {FEEDER_HOT,          "超温"},
        {FEEDER_JAM,          "卡弹"},
        {FEEDER_REFERENCE,    "零点重置"},
        {FEEDER_MOVE_TIMEOUT, "拨弹超时"},
    };
    FormatBitmask(fault, table, sizeof(table) / sizeof(table[0]), buf, size);
}

void HwFormatPitchFault(uint32_t fault, char *buf, size_t size)
{
    static const FaultLabel_s table[] = {
        {PITCH_AIM_FAULT_CONFIG,   "配置错"},
        {PITCH_AIM_FAULT_REMOTE,   "遥控断连"},
        {PITCH_AIM_FAULT_MOTOR,    "电机故障"},
        {PITCH_AIM_FAULT_TIMING,   "周期异常"},
        {PITCH_AIM_FAULT_LIMIT,    "超限位"},
        {PITCH_AIM_FAULT_TRACKING, "跟踪误差大"},
        {PITCH_AIM_FAULT_TEMP,     "超温"},
        {PITCH_AIM_FAULT_DATA,     "数据异常"},
        {PITCH_AIM_FAULT_USB_OFF,  "USB停机"},
    };
    FormatBitmask(fault, table, sizeof(table) / sizeof(table[0]), buf, size);
}

void HwFormatDmDriveFault(uint32_t fault, char *buf, size_t size)
{
    static const FaultLabel_s table[] = {
        {DM_DRIVE_CONFIG,   "配置错"},
        {DM_DRIVE_MODE,     "模式非MIT"},
        {DM_DRIVE_TIMEOUT,  "通信超时"},
        {DM_DRIVE_FEEDBACK, "反馈异常"},
        {DM_DRIVE_TX,       "CAN发失败"},
        {DM_DRIVE_POSITION, "角度异常"},
    };
    FormatBitmask(fault, table, sizeof(table) / sizeof(table[0]), buf, size);
}
