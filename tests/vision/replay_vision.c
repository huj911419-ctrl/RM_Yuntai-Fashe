/* stdin: decimal arrival_ms + 68 hex digits. Host ONLY, never opens a device. */
#include "virtual_hardware.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define MAX_FRAMES 13000U
typedef struct { unsigned time; uint8_t bytes[34]; } Packet_s;
static Packet_s packets[MAX_FRAMES];
static VirtualHardware_s plant;
static int Hex(char c)
{
    if (c>='0' && c<='9') return c-'0';
    if (c>='a' && c<='f') return c-'a'+10;
    if (c>='A' && c<='F') return c-'A'+10;
    return -1;
}
int main(void)
{
    char line[128],hex[69],extra; unsigned count=0U,wire_valid=0U;
    Vision_Rx_Frame_s last_wire={0}; uint8_t last_seq=0U;
    while (fgets(line,sizeof(line),stdin)!=NULL)
    {
        unsigned time;
        if (count>=MAX_FRAMES || sscanf(line,"%u %68s %c",&time,hex,&extra)!=2 || strlen(hex)!=68U ||
            time>60200U || (count && time<packets[count-1U].time)) return 2;
        packets[count].time=time;
        for (unsigned i=0;i<34U;++i)
        {
            int a=Hex(hex[2U*i]),b=Hex(hex[2U*i+1U]);
            if (a<0 || b<0) return 2;
            packets[count].bytes[i]=(uint8_t)((a<<4)|b);
        }
        Vision_Rx_Frame_s decoded;
        uint8_t sequence;
        if (VisionUnpackRxFrameWithSequence(packets[count].bytes,34U,&decoded,&sequence))
        {
            ++wire_valid; last_wire=decoded; last_seq=sequence;
        }
        ++count;
    }
    if (count==0U) return 2;
    DualRuntimeConfig_s config=VirtualRuntimeConfig();
    VirtualPlantConfig_s dynamics=VirtualPlantConfig();
    if (!VirtualInit(&plant,&config,&dynamics)) return 3;
    unsigned cursor=0U,samples=0U,saturated[2]={0U,0U},fault_at=0U;
    double squared[2]={0.,0.},peak[2]={0.,0.};
    bool ran=false,auto_restart=false;
    for (unsigned t=0U;t<=packets[count-1U].time;++t)
    {
        if (t%10U==0U) VirtualRemote(&plant,t<3000U?2U:3U,2U,0,0);
        if (t!=0U) VirtualTick(&plant);
        while (cursor<count && packets[cursor].time==t)
        {
            for (unsigned i=0U;i<34U;++i) DualRuntimeVisionByte(&plant.runtime,packets[cursor].bytes[i],t);
            ++cursor;
        }
        if (t%2U!=0U) continue;
        VirtualControl(&plant,false);
        const DualRuntimeStatus_s *s=&plant.runtime.status;
        if (t>=3100U && s->control.fault && fault_at==0U) fault_at=t;
        if (s->motor_running_mask==3U)
        {
            ran=true;
            /* Allow drive shutdown handshake latency, not any later recovery. */
            if (fault_at && t>fault_at+100U) auto_restart=true;
            if (t>=3500U && s->control.fault==0U && s->vision.valid)
            {
                ++samples;
                for(unsigned axis=0U;axis<2U;++axis)
                {
                    double error=s->vision.angle_rad[axis]-plant.motor[axis].angle;
                    squared[axis]+=error*error; peak[axis]=fmax(peak[axis],fabs(error));
                    saturated[axis]+=s->control.axis[axis].saturated?1U:0U;
                }
            }
        }
    }
    printf("{\"synthetic_model\":true,\"hardware_io\":false,\"input_frames\":%u,\"wire_valid\":%u,\"target_updates\":%u,\"torque_frames\":%u,\"ran_both_axes\":%s,\"fault_first_ms\":%u,\"final_fault\":%u,\"restart_without_off\":%s,\"samples\":%u,\"last_wire\":{\"sequence\":%u,\"yaw_rad\":%.9g,\"pitch_rad\":%.9g,\"yaw_rate_rad_s\":%.9g},\"axes\":[",
        count,wire_valid,plant.runtime.status.vision_updates,plant.torque_frames,ran?"true":"false",fault_at,
        plant.runtime.status.control.fault,auto_restart?"true":"false",samples,last_seq,
        isfinite(last_wire.yaw)?last_wire.yaw:0.,isfinite(last_wire.pitch)?last_wire.pitch:0.,isfinite(last_wire.yaw_speed)?last_wire.yaw_speed:0.);
    for (unsigned a=0U;a<2U;++a)
    {
        printf("%s{\"axis\":%u,",a?",":"",a);
        if (samples) printf("\"rmse_rad\":%.8f,\"peak_error_rad\":%.8f,\"saturation_ratio\":%.8f}",sqrt(squared[a]/samples),peak[a],(double)saturated[a]/samples);
        else printf("\"rmse_rad\":null,\"peak_error_rad\":null,\"saturation_ratio\":null}");
    }
    puts("]}");
    return auto_restart?4:0;
}
