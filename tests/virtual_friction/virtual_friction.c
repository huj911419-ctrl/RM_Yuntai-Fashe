#include "virtual_friction.h"
#include "dji_motor.h"
#include <assert.h>
#include <math.h>
#include <string.h>
FDCAN_HandleTypeDef hfdcan1={1},hfdcan2={2},hfdcan3={3};
VirtualFrictionWheel_s vf_wheel[3];
static CANInstance instances[3];
static unsigned registered,disturbed,scenario;
static uint32_t clock_ms;
static uint8_t history[16][3][8];
static const double PI=3.14159265358979323846;
uint32_t HAL_GetTick(void) { return clock_ms; }
float DWT_GetDeltaT(uint32_t *last)
{ float dt=(float)(clock_ms-*last)*.001f; *last=clock_ms; return dt>0.f?dt:.001f; }
CANInstance *CANRegister(CAN_Init_Config_s *c)
{
    assert(registered<3U); CANInstance *i=&instances[registered++];
    *i=(CANInstance){.can_handle=c->can_handle,.tx_id=c->tx_id,.rx_id=c->rx_id,
        .rx_len=8U,.can_module_callback=c->can_module_callback,.id=c->id};
    return i;
}
HAL_StatusTypeDef CANTransmit(CANInstance *i,float timeout)
{ (void)i; (void)timeout; assert(0 && "guarded nonblocking sender required"); return HAL_ERROR; }
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h)
{ (void)h; return scenario==2U && clock_ms>=1500U && clock_ms<1600U?0U:1U; }
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *h,FDCAN_ProtocolStatusTypeDef *s)
{ (void)h; s->BusOff=0U; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,FDCAN_TxHeaderTypeDef *head,uint8_t *data)
{
    assert(head->DataLength==8U && (head->Identifier==0x200U || head->Identifier==0x1ffU));
    for (unsigned i=0U;i<registered;++i)
    {
        unsigned id=instances[i].tx_id;
        if (instances[i].can_handle!=h || head->Identifier!=(id<=4U?0x200U:0x1ffU)) continue;
        unsigned offset=(id<=4U?id-1U:id-5U)*2U;
        uint16_t bits=(uint16_t)data[offset]<<8|data[offset+1U];
        vf_wheel[i].raw_command=bits>=32768U?(int32_t)bits-65536:bits;
        assert(fabs(vf_wheel[i].raw_command)<=1500.0);
        vf_wheel[i].last_tx_ms=clock_ms;
    }
    return HAL_OK;
}
void VirtualFrictionInit(unsigned inertia_factor,unsigned noise)
{
    assert(registered==0U && inertia_factor>=1U && inertia_factor<=2U);
    disturbed=noise;
    for (unsigned i=0U;i<3U;++i)
        vf_wheel[i]=(VirtualFrictionWheel_s){.inertia_kg_m2=.0002*inertia_factor*(1.+.05*i),
            .damping_nm_s=.00008,.coulomb_nm=.004,.torque_per_raw=.0001};
    memset(history,0,sizeof(history));
    for (unsigned n=0U;n<16U;++n) for (unsigned i=0U;i<3U;++i) history[n][i][6]=25U;
}
void VirtualFrictionInputs(uint32_t now,unsigned fault)
{
    clock_ms=now; scenario=fault;
    for (unsigned i=0U;i<3U;++i)
    {
        VirtualFrictionWheel_s *p=&vf_wheel[i];
        double rpm=p->rate_rad_s*60./(2.*PI)+(disturbed?1.5*sin(now*.017+i):0.);
        assert(isfinite(rpm) && fabs(rpm)<32767.);
        double angle=fmod(p->angle_rad,2.*PI); if(angle<0.) angle+=2.*PI;
        uint16_t ecd=(uint16_t)(angle/(2.*PI)*8192.);
        uint16_t speed=(uint16_t)(int16_t)lround(rpm),current=(uint16_t)(int16_t)p->raw_command;
        uint8_t *bytes=history[now%16U][i];
        bytes[0]=(uint8_t)(ecd>>8); bytes[1]=(uint8_t)ecd;
        bytes[2]=(uint8_t)(speed>>8); bytes[3]=(uint8_t)speed;
        bytes[4]=(uint8_t)(current>>8); bytes[5]=(uint8_t)current;
        bytes[6]=(fault==3U && now>=1500U && now<1600U)?80U:25U;
        unsigned lag=disturbed?5U:0U;
        if ((fault==1U && now>=1500U && now<1600U) || (disturbed && now%7U==0U)) continue;
        memcpy(instances[i].rx_buff,history[(now+16U-lag)%16U][i],8U);
        instances[i].can_module_callback(&instances[i]);
    }
}
void VirtualFrictionTick(void)
{
    for (unsigned i=0U;i<3U;++i)
    {
        VirtualFrictionWheel_s *p=&vf_wheel[i];
        /* Assumed drive watchdog 20 ms, NOT a claimed C620 firmware feature. */
        double raw=clock_ms-p->last_tx_ms>20U?0.:p->raw_command;
        double load=scenario==9U?.16:((disturbed && clock_ms>=4500U && clock_ms<4600U)?.02:0.);
        double drive=raw*p->torque_per_raw-p->damping_nm_s*p->rate_rad_s;
        double drag=(p->coulomb_nm+load)*tanh(p->rate_rad_s/.1);
        if (fabs(p->rate_rad_s)<.0001 && fabs(drive)<p->coulomb_nm) p->rate_rad_s=0.;
        else p->rate_rad_s+=(drive-drag)/p->inertia_kg_m2*.001;
        p->angle_rad+=p->rate_rad_s*.001;
    }
}
