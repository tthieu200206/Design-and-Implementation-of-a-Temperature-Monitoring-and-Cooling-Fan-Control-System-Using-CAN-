/*
 * fan.c
 *
 *  Created on: Nov 28, 2026
 *      Author: ht200
 */
/*
 * fan.c -- dieu khien quat L9110 + nut SW2
 *
 *  PTA12 -> L9110 INA   PTA13 -> L9110 INB
 *  PTC12 -> SW2
 *
 *
 */
#include "fan.h"
#include "StandardTypes.h"
#include "pins_driver.h"
#include "device_registers.h"        /* PTA, PTC, PDIR                    */
#include "osif.h"

#define FAN_INA_MASK          (1u << 12)   /* PTA12 -> L9110 INA          */
#define FAN_INB_MASK          (1u << 13)   /* PTA13 -> L9110 INB          */
#define FAN_SW_MASK           (1u << 12)   /* PTC12 -> SW2    */

/* --- nguong nhiet do (0.01 do C), co hysteresis 2 C -------------------- */
#define FAN_ON_TEMP01         (3000)       /* bat quat tai 30.00 C         */
#define FAN_OFF_TEMP01        (2800)       /* tat quat tai 28.00 C         */

#define FAN_DEBOUNCE_MS       (30u)
#define FAN_LONGPRESS_MS      (2000u)

static uint8  Fan_Mode       = FAN_MODE_AUTO;
static uint8  Fan_State      = FAN_OFF;

/* --- trang thai nut nhan ------------------------------------------------ */
static uint8  Fan_SwRawLast  = 0u;         /* 0 = khong nhan     */
static uint8  Fan_SwStable   = 0u;
static uint32 Fan_SwChanged  = 0u;         /* luc raw doi                 */
static uint32 Fan_PressAt    = 0u;         /* luc bat dau nhan            */
static uint8  Fan_Pressed    = 0u;

/* ------------------------------------------------------------------------ *
 *  viet truc tiep 2 chan L9110
 * ------------------------------------------------------------------------ */
static void FAN_Write(uint8 on)
{
    if (on != 0u)
    {
        PINS_DRV_SetPins(PTA, FAN_INB_MASK);
        PINS_DRV_ClearPins(PTA, FAN_INA_MASK);
    }
    else
    {
        /* ca hai chan = 0 -> L9110 o che do standby, quat dung           */
        PINS_DRV_ClearPins(PTA, FAN_INA_MASK | FAN_INB_MASK);
    }
}

void FAN_Init(void)
{
    Fan_Mode       = FAN_MODE_AUTO;
    Fan_State      = FAN_OFF;
    Fan_SwRawLast  = 0u;
    Fan_SwStable   = 0u;
    Fan_SwChanged  = 0u;
    Fan_PressAt    = 0u;
    Fan_Pressed    = 0u;

    PINS_DRV_ClearPins(PTA, FAN_INA_MASK | FAN_INB_MASK);
}

/* ------------------------------------------------------------------------ *
 *  Xu ly SW2 + dieu khien tu dong.  Goi dinh ky 10 ms.
 * ------------------------------------------------------------------------ */
void FAN_Task(int32_t temp01, uint8 tempValid)
{
    uint32 now = OSIF_GetMilliseconds();
    uint8  raw;
    uint8  want;

    /* --- 1. doc va debounce -------------------------------------------- */
    raw = ((PTC->PDIR & FAN_SW_MASK) != 0u) ? 1u : 0u;

    if (raw != Fan_SwRawLast)
    {
        Fan_SwRawLast = raw;
        Fan_SwChanged = now;                /* bat dau do thoi gian on dinh */
    }
    else if ((uint32)(now - Fan_SwChanged) >= FAN_DEBOUNCE_MS)
    {
        if (raw != Fan_SwStable)
        {
            Fan_SwStable = raw;

            if (raw == 1u)                  /* --- nhan xuong ------------ */
            {
                Fan_Pressed = 1u;
                Fan_PressAt = now;
            }
            else if (Fan_Pressed != 0u)     /* --- nha ra ---------------- */
            {
                Fan_Pressed = 0u;
                if ((uint32)(now - Fan_PressAt) >= FAN_LONGPRESS_MS)
                {
                    Fan_Mode = FAN_MODE_AUTO;        /* dai -> ve AUTO     */
                }
                else
                {
                    Fan_Mode = FAN_MODE_MANUAL;      /* ngan -> MANUAL     */
                    Fan_State = (Fan_State != 0u) ? FAN_OFF : FAN_ON;
                    FAN_Write(Fan_State);
                }
            }
        }

        /* nhan giu: chuyen ve AUTO ngay khi vuot 2 s (khong can nha)     */
        if ((Fan_Pressed != 0u) && (Fan_Mode != FAN_MODE_AUTO) &&
            ((uint32)(now - Fan_PressAt) >= FAN_LONGPRESS_MS))
        {
            Fan_Mode = FAN_MODE_AUTO;
        }
    }

    /* --- 2. dieu khien tu dong ----------------------------------------- */
    if (Fan_Mode == FAN_MODE_AUTO)
    {
    	if (tempValid == 0u)
    	    {
    	        Fan_State = FAN_OFF;
    	        FAN_Write(FAN_OFF);
    	        return;
    	    }
        want = Fan_State;                    /* giu nguyen trong vung 2 C   */
        if (temp01 >= (int32_t)FAN_ON_TEMP01)
        {
            want = FAN_ON;
        }
        else if (temp01 <= (int32_t)FAN_OFF_TEMP01)
        {
            want = FAN_OFF;
        }

        if (want != Fan_State)
        {
            Fan_State = want;
            FAN_Write(Fan_State);
        }
    }
}

uint8 FAN_GetMode(void)
{
    return Fan_Mode;
}

uint8 FAN_GetState(void)
{
    return Fan_State;
}



