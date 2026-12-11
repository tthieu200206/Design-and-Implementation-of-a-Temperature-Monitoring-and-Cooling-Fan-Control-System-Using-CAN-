/*
 * main.c -- TRUYEN DU LIEU S32K144 -> ESP32 qua CAN
 *
 *  Bo du lieu gui di (TxPduId 0 -> CanId 0x123, HTH = MB 8, DLC = 8):
 *
 *    byte 0..1  Nhiet do * 100, int16 big-endian
 *               2534  =  25.34 do C
 *              -1250  = -12.50 do C
 *               0x8000 = chua doc duoc cam bien
 *    byte 2     Che do hoat dong   0 = AUTO, 1 = MANUAL
 *    byte 3     Trang thai quat    0 = OFF,  1 = ON
 *    byte 4     Co trang thai      bit0 = nhiet do hop le
 *    byte 5     So thu tu khung    0..255, lap lai (phan biet gui lai)
 *    byte 6     Du tru             = 0x00
 *    byte 7     XOR cua byte 0..6  (kiem tra du lieu)

 */
#include <stddef.h>
#include "sdk_project_config.h"
#include "pin_mux.h"
#include "Can.h"
#include "Can_GeneralTypes.h"
#include "CanIf.h"
#include "SchM_Can.h"
#include "bme280.h"
#include "fan.h"


#define APP_TICK_MS             (10u)
#define APP_TEMP_PERIOD_MS      (100u)   /* doc BME280 moi 100 ms          */
#define APP_TX_PERIOD_MS        (100u)   /* gui CAN moi 200 ms             */
#define APP_TX_PDU_ID           (0u)     /* TxPdu 0 -> CanId 0x123 -> ESP32 RxPduId 0 */
#define APP_FRAME_LEN           (8u)     /* bat buoc: ESP32 yeu cau 8 byte  */
#define APP_TEMP_INVALID        ((int16_t)0x8000)

/* --- Trang thai (xem trong S32DS Debugger) ------------------------------ */
static int32_t App_Temp01 = 0;       /* nhiet do * 0.01 do C            */
volatile uint8   App_TempValid = 0u;
volatile uint8   App_Seq       = 0u;     /* so thu tu khung                */
volatile uint8   App_Mode      = 0u;     /* 0 = AUTO, 1 = MANUAL           */
volatile uint8   App_FanOn     = 0u;     /* 0 = OFF,  1 = ON               */
volatile uint8   App_TxOk      = 0u;     /* so khung gui thanh cong        */
volatile uint8   App_TxFail    = 0u;     /* so khung loi / ban              */
static uint8 App_BmpRetry = 0u;
/* ======================================================================== *
 *  Goi 8 byte trang thai len CAN (TxPduId 0 -> CanId 0x123)
 * ======================================================================== */
static void App_SendStatus(void)
{
    uint8 data[APP_FRAME_LEN];
    uint16 tempRaw;
    uint8  chk;
    uint8  i;
    PduInfoType pdu;
    Std_ReturnType rv;

    /* --- byte 0..3: du lieu nghiep vu ---------------------------------- */
    tempRaw = (App_TempValid != 0u) ? (uint16)(int16_t)App_Temp01
                                    : (uint16)APP_TEMP_INVALID;

    data[0] = (uint8)((tempRaw >> 8) & 0xFFu);   /* nhiet do cao           */
    data[1] = (uint8)(tempRaw & 0xFFu);          /* nhiet do thap          */
    data[2] = App_Mode;                          /* AUTO / MANUAL          */
    data[3] = App_FanOn;                         /* OFF / ON               */

    /* --- byte 4..7: bo sung de du 8 byte + kiem tra -------------------- */
    data[4] = (App_TempValid != 0u) ? 0x01u : 0x00u;   /* co trang thai    */
    data[5] = App_Seq;                                  /* so thu tu khung */
    data[6] = 0x00u;                                    /* du tru           */

    chk = 0u;
    for (i = 0u; i < (APP_FRAME_LEN - 1u); i++)
    {
        chk ^= data[i];
    }
    data[APP_FRAME_LEN - 1u] = chk;              /* byte 7 = XOR           */

    pdu.SduDataPtr  = data;
    pdu.SduLength   = (PduLengthType)APP_FRAME_LEN;
    pdu.MetaDataPtr = NULL;

    rv = CanIf_Transmit(APP_TX_PDU_ID, &pdu);

    if (rv == E_OK)
    {
        App_TxOk++;
        App_Seq++;
    }
    else
    {
        /* MB dang ban (Can_Write tra CAN_BUSY) -> thu lai o chu ky ke tiep  */
        App_TxFail++;
    }
}


int main(void)
{
    uint32 tick = 0u;


    if (CLOCK_DRV_Init(&clockMan1_InitConfig0) != STATUS_SUCCESS)
    {
        while (1) { }
    }
    (void)PINS_DRV_Init(NUM_OF_CONFIGURED_PINS0, g_pin_mux_InitConfigArr0);

    Can_Init(&Can_ConfigSet);                       /* 0x00 -> CAN_READY    */
    CanIf_Init(&CanIf_ConfigSet);                   /* 0x01 -> CanIf INIT   */
    (void)Can_SetControllerMode(0u, CAN_CS_STARTED);/* 0x03 -> bus chay      */



    (void)BME280_Init();        /* loi I2C van chay tiep, App_TempValid = 0 */
    FAN_Init();

    /* ---------------------------------------------------------------
     * 4. Super-loop
     * ------------------------------------------------------------- */
    for (;;)
    {
        OSIF_TimeDelay(APP_TICK_MS);
        tick++;

        /* --- 10 ms: xu ly SW2 + dieu khien quat theo nhiet do --------- */
        FAN_Task(App_Temp01, App_TempValid);
        App_Mode  = FAN_GetMode();
        App_FanOn = FAN_GetState();

        /* --- 100 ms: doc nhiet do BME280 ------------------------------ */
        if ((tick % (APP_TEMP_PERIOD_MS / APP_TICK_MS)) == 0u)
        {
        	if (BME280_ReadTemperature(&App_Temp01) == E_OK)
        	{
        	    App_TempValid = 1u;
        	    App_BmpRetry = 0u;
        	}
        	else
        	{
        	    App_TempValid = 0u;
        	    if (App_BmpRetry < 10u)
        	           {
        	               App_BmpRetry++;
        	           }
        	           else
        	           {
        	               App_BmpRetry = 0u;
        	               (void)BME280_Recover();
        	           }
        	}
            /* loi I2C -> giu nguyen gia tri cu, khong reset ve 0         */
        }

        /* --- 200 ms: gui du lieu sang ESP32 ---------------------------- */
        if ((tick % (APP_TX_PERIOD_MS / APP_TICK_MS)) == 0u)
        {
            App_SendStatus();
        }

        /* --- 4 ham polling cua Can driver (khong dung interrupt) ------- */
        Can_MainFunction_Write();

        if ((tick % 5u) == 0u)
        {
            Can_MainFunction_BusOff();
        }
        if ((tick % 10u) == 0u)
        {
            Can_MainFunction_Mode();
        }
    }

}

