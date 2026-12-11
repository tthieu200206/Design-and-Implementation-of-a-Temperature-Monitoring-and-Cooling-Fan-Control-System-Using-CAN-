/*
 * bme280.c -- doc nhiet do BME280 (6 chan) qua LPSPI0 (S32K144 SDK)
 *
 *  Clock: LPSPI0_CLK = SIRCDIV2_CLK = 8 MHz (da bat trong board/clock_config.c)
 *  Dau noi module 6 chan (4-wire SPI, Mode 0: CPOL=0, CPHA=0, 500 kHz):
 *    VCC -> 3.3 V                |  GND -> GND
 *    SCL -> PTB2 (SCK,  J2-11)   |  SDO -> PTB3 (MISO/SIN,  J2-09)
 *    SDA -> PTB4 (MOSI, J2-07)   |  CSB -> PTB5 (GPIO CS,   J2-05)
 *
 *  Giao thuc SPI (datasheet Bosch BST-BME280-DS002, muc 6.3):
 *    Write (6.3.1): CSB=0 -> [reg & 0x7F, val]         -> CSB=1  (bit7 = 0)
 *    Read  (6.3.2): CSB=0 -> [reg | 0x80, 0xFF x len]  -> CSB=1  (bit7 = 1)
 *
 *  Xem nhanh trong S32DS Debugger -> Expressions:
 *    Bme280_ChipId     : 0x60=BME280 | 0x58=BMP280 | 0x00/0xFF=loi day/nguon
 *    Bme280_LastStatus : 0=SUCCESS | 1=ERROR | 2=BUSY | 3=TIMEOUT
 */
#include <stdbool.h>
#include <stddef.h>
#include "bme280.h"
#include "sdk_project_config.h"
#include "lpspi_master_driver.h"
#include "pins_driver.h"
#include "osif.h"

/* --- Khoi #define goc (giu nguyen 100%; BME280_ADDR khong dung o SPI) --- */
#define BME280_ADDR              (0x76u)
#define BME280_CHIP_ID           (0x58u)

#define BME280_REG_CALIB_T1      (0x88u)
#define BME280_REG_ID            (0xD0u)
#define BME280_REG_RESET         (0xE0u)

#define BME280_REG_STATUS        (0xF3u)
#define BME280_REG_CTRL_MEAS     (0xF4u)
#define BME280_REG_CONFIG        (0xF5u)
#define BME280_REG_TEMP_MSB      (0xFAu)

#define BME280_RESET_CMD         (0xB6u)
#define BME280_TIMEOUT_MS        (20u)

/* ctrl_meas: osrs_t = x2 (0b010 << 5) | mode = normal (0b011) = 0x43 */
#define BME280_CTRL_MEAS_VAL     (0x43u)

/* --- Cau hinh LPSPI0 & chan PTB2..PTB5 ---------------------------------- */
#define SPI_INST                 (0u)        /* LPSPI0                       */
#define SPI_SRC_CLK_HZ           (8000000UL) /* SIRCDIV2_CLK = 8 MHz         */
#define SPI_BAUD_HZ              (500000UL)  /* 500 kHz an toan tren day cam */
#define SPI_SCK_PIN              (2u)        /* PTB2 = LPSPI0_SCK  (ALT3)    */
#define SPI_SIN_PIN              (3u)        /* PTB3 = LPSPI0_SIN  (ALT3)    */
#define SPI_SOUT_PIN             (4u)        /* PTB4 = LPSPI0_SOUT (ALT3)    */
#define SPI_CS_PIN               (5u)        /* PTB5 = GPIO CS     (ALT1)    */
#define SPI_CS_MASK              ((pins_channel_type_t)(1u << SPI_CS_PIN))
#define SPI_MAX_BURST            (8u)        /* toi da 8 byte / lan doc      */

/* Bien xem nhanh trong S32DS Debugger -> Expressions */
volatile uint8    Bme280_ChipId     = 0u;
volatile status_t Bme280_LastStatus = STATUS_SUCCESS;

/* Cau hinh LPSPI0 Master (Mode 0: CPOL=0, CPHA=0, 8-bit, MSB first).
 * CSB dieu khien bang PINS_DRV_* de giu CSB=0 suot khung burst nhieu byte. */
static const lpspi_master_config_t Bme280_SpiConfig =
{
    .bitsPerSec      = SPI_BAUD_HZ,
    .whichPcs        = LPSPI_PCS0,
    .pcsPolarity     = LPSPI_ACTIVE_HIGH,
    .isPcsContinuous = false,
    .bitcount        = 8U,
    .lpspiSrcClk     = SPI_SRC_CLK_HZ,
    .clkPhase        = LPSPI_CLOCK_PHASE_1ST_EDGE,   /* CPHA = 0 */
    .clkPolarity     = LPSPI_SCK_ACTIVE_HIGH,        /* CPOL = 0 */
    .lsbFirst        = false,                        /* MSB first */
    .transferType    = LPSPI_USING_INTERRUPTS,
    .rxDMAChannel    = 0U,
    .txDMAChannel    = 0U,
    .callback        = NULL,
    .callbackParam   = NULL
};

static lpspi_state_t Bme280_SpiState;
static uint16        Bme280_dig_T1;
static int32_t       Bme280_dig_T2;
static int32_t       Bme280_dig_T3;
static bool          Bme280_SpiReady      = false;
static bool          Bme280_IsInitialized = false;

/* ------------------------------------------------------------------------ */
static void BME280_ConfigPins(void)
{
    /* PTB5 = GPIO output (CSB), dat muc 1 truoc khi mux tranh xung 0 gia */
    PINS_DRV_SetPins(PTB, SPI_CS_MASK);
    PINS_DRV_SetPinDirection(PTB, SPI_CS_PIN, 1u);
    PINS_DRV_SetMuxModeSel(PORTB, SPI_CS_PIN, PORT_MUX_AS_GPIO);

    /* PTB2 = SCK, PTB3 = SIN (MISO), PTB4 = SOUT (MOSI) -> ALT3 */
    PINS_DRV_SetMuxModeSel(PORTB, SPI_SCK_PIN, PORT_MUX_ALT3);
    PINS_DRV_SetMuxModeSel(PORTB, SPI_SIN_PIN, PORT_MUX_ALT3);
    PINS_DRV_SetMuxModeSel(PORTB, SPI_SOUT_PIN, PORT_MUX_ALT3);
}

/* SPI Write (datasheet 6.3.1): bit 7 = 0 */
static Std_ReturnType BME280_WriteReg(uint8 reg, uint8 val)
{
    uint8    tx[2];
    uint8    rx[2] = { 0u, 0u };
    status_t st;

    tx[0] = (uint8)(reg & 0x7Fu);
    tx[1] = val;

    PINS_DRV_ClearPins(PTB, SPI_CS_MASK);
    st = LPSPI_DRV_MasterTransferBlocking(SPI_INST, tx, rx, 2u,
                                          BME280_TIMEOUT_MS);
    PINS_DRV_SetPins(PTB, SPI_CS_MASK);

    if ((st != STATUS_SUCCESS) || (Bme280_SpiState.status != LPSPI_TRANSFER_OK))
    {
        Bme280_LastStatus = (st != STATUS_SUCCESS) ? st : STATUS_ERROR;
        return E_NOT_OK;
    }

    Bme280_LastStatus = STATUS_SUCCESS;
    return E_OK;
}

/* SPI Burst Read (datasheet 6.3.2): bit 7 = 1, dia chi tu tang */
static Std_ReturnType BME280_ReadRegs(uint8 reg, uint8 *buf, uint32 len)
{
    uint8    tx[SPI_MAX_BURST + 1u];
    uint8    rx[SPI_MAX_BURST + 1u];
    uint32   i;
    status_t st;

    if ((buf == NULL) || (len == 0u) || (len > SPI_MAX_BURST))
    {
        return E_NOT_OK;
    }

    tx[0] = (uint8)(reg | 0x80u);
    rx[0] = 0u;
    for (i = 0u; i < len; i++)
    {
        tx[i + 1u] = 0xFFu;
        rx[i + 1u] = 0u;
    }

    PINS_DRV_ClearPins(PTB, SPI_CS_MASK);
    st = LPSPI_DRV_MasterTransferBlocking(SPI_INST, tx, rx,
                                          (uint16_t)(len + 1u),
                                          BME280_TIMEOUT_MS);
    PINS_DRV_SetPins(PTB, SPI_CS_MASK);

    if ((st != STATUS_SUCCESS) || (Bme280_SpiState.status != LPSPI_TRANSFER_OK))
    {
        Bme280_LastStatus = (st != STATUS_SUCCESS) ? st : STATUS_ERROR;
        return E_NOT_OK;
    }

    for (i = 0u; i < len; i++)
    {
        buf[i] = rx[i + 1u];            /* bo rx[0] (byte luc gui dia chi)  */
    }

    Bme280_LastStatus = STATUS_SUCCESS;
    return E_OK;
}

/* ------------------------------------------------------------------------ */
Std_ReturnType BME280_Init(void)
{
    uint8    id = 0u;
    uint8    cal[6];
    uint8    status;
    uint8    wait;
    uint8    retry;
    status_t st;

    Bme280_IsInitialized = false;
    Bme280_ChipId        = 0u;
    Bme280_LastStatus    = STATUS_SUCCESS;

    /* --- 1. Cho POR cam bien (<= 2 ms), cau hinh chan & LPSPI0 SDK ------ */
    OSIF_TimeDelay(5u);
    BME280_ConfigPins();

    if (Bme280_SpiReady == true)
    {
        (void)LPSPI_DRV_MasterDeinit(SPI_INST);
        Bme280_SpiReady = false;
    }

    st = LPSPI_DRV_MasterInit(SPI_INST, &Bme280_SpiState, &Bme280_SpiConfig);
    if (st != STATUS_SUCCESS)
    {
        Bme280_LastStatus = st;
        return E_NOT_OK;
    }
    Bme280_SpiReady = true;

    /* Delay 2 us giua cac byte, SCK->PCS va PCS->SCK */
    st = LPSPI_DRV_MasterSetDelay(SPI_INST, 2u, 2u, 2u);
    if (st != STATUS_SUCCESS)
    {
        Bme280_LastStatus = st;
        return E_NOT_OK;
    }
    OSIF_TimeDelay(2u);

    /* --- 2. Doc chip ID = 0x60 (canh xuong CSB kich hoat SPI, 6.1) ------ */
    for (retry = 0u; retry < 3u; retry++)
    {
        id = 0u;
        if (BME280_ReadRegs(BME280_REG_ID, &id, 1u) == E_OK)
        {
            Bme280_ChipId = id;         /* 0x60 = BME280, 0x58 = BMP280     */
            if (id == BME280_CHIP_ID)
            {
                break;
            }
        }
        OSIF_TimeDelay(2u);
    }
    if (id != BME280_CHIP_ID)
    {
        return E_NOT_OK;
    }

    /* --- 3. Soft reset (0xE0 & 0x7F = 0x60, data 0xB6; 5.4.2) ----------- */
    if (BME280_WriteReg(BME280_REG_RESET, BME280_RESET_CMD) != E_OK)
    {
        return E_NOT_OK;
    }
    OSIF_TimeDelay(10u);

    /* Cho im_update (bit 0 cua status 0xF3) = 0: copy NVM xong (5.4.4)     */
    wait = 100u;
    do
    {
        if (BME280_ReadRegs(BME280_REG_STATUS, &status, 1u) != E_OK)
        {
            return E_NOT_OK;
        }
        if ((status & 0x01u) == 0u)
        {
            break;
        }
        OSIF_TimeDelay(2u);
        wait--;
    } while (wait > 0u);
    if (wait == 0u)
    {
        return E_NOT_OK;
    }

    /* --- 4. Doc calibration T1/T2/T3 (little-endian, Table 16) ---------- */
    if (BME280_ReadRegs(BME280_REG_CALIB_T1, cal, 6u) != E_OK)
    {
        return E_NOT_OK;
    }
    Bme280_dig_T1 = (uint16)(((uint16)cal[1] << 8u) | (uint16)cal[0]);
    Bme280_dig_T2 = (int32_t)(int16_t)(((uint16)cal[3] << 8u) | (uint16)cal[2]);
    Bme280_dig_T3 = (int32_t)(int16_t)(((uint16)cal[5] << 8u) | (uint16)cal[4]);
    if ((Bme280_dig_T1 == 0u) || (Bme280_dig_T1 == 0xFFFFu))
    {
        return E_NOT_OK;
    }

    /* --- 5. Cau hinh o sleep mode: ctrl_hum -> config -> ctrl_meas ------ */

    if (BME280_WriteReg(BME280_REG_CONFIG, 0x00u) != E_OK)     /* spi3w_en=0 */
    {
        return E_NOT_OK;
    }
    if (BME280_WriteReg(BME280_REG_CTRL_MEAS, BME280_CTRL_MEAS_VAL) != E_OK)
    {
        return E_NOT_OK;
    }

    OSIF_TimeDelay(10u);                /* > t_measure,max = 5.85 ms (9.1)  */
    Bme280_IsInitialized = true;
    return E_OK;
}

/* ------------------------------------------------------------------------ */
Std_ReturnType BME280_ReadTemperature(int32_t *temp01)
{
    uint8   raw[3];
    int32_t adc_T;
    int32_t var1;
    int32_t var2;
    int32_t tFine;

    if ((temp01 == NULL) || (Bme280_IsInitialized == false))
    {
        return E_NOT_OK;
    }
    uint8 chipId = 0u;

    if (BME280_ReadRegs(BME280_REG_ID, &chipId, 1u) != E_OK)
    {
        return E_NOT_OK;
    }

    if (chipId != 0x58u)
    {
        return E_NOT_OK;
    }
    /* Burst read 3 byte 0xFA..0xFC trong 1 khung CSB=0 (datasheet 4.1) */
    if (BME280_ReadRegs(BME280_REG_TEMP_MSB, raw, 3u) != E_OK)
    {
        return E_NOT_OK;
    }

    /* 20 bit, big endian: [19:12] [11:4] [3:0] (Table 30) */
    adc_T = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | ((int32_t)raw[2] >> 4);
    if ((adc_T == 0) || (adc_T == 0xFFFFFu))
    {
        return E_NOT_OK;
    }
    /* Cong thuc bu nhiet do fixed-point, datasheet 4.2.3 */
    var1 = ((((adc_T >> 3) - ((int32_t)Bme280_dig_T1 << 1))) *
            ((int32_t)Bme280_dig_T2)) >> 11;
    var2 = (((((adc_T >> 4) - ((int32_t)Bme280_dig_T1)) *
              ((adc_T >> 4) - ((int32_t)Bme280_dig_T1))) >> 12) *
            ((int32_t)Bme280_dig_T3)) >> 14;
    tFine = var1 + var2;

    *temp01 = (tFine * 5 + 128) >> 8;   /* 0.01 do C */
    return E_OK;
}
Std_ReturnType BME280_Recover(void)
{
    uint8 chipId = 0u;

    if (BME280_ReadRegs(BME280_REG_ID, &chipId, 1u) != E_OK)
    {
        return E_NOT_OK;
    }

    if (chipId != 0x58u)
    {
        return E_NOT_OK;
    }

    return BME280_Init();
}
