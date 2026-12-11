/*
 * bme280.h -- doc nhiet do BME280 qua LPI2C0 (S32K144)
 *
 *  Pin da cau hinh trong board/pin_mux.c:
 *    PTA2 = I2C SCL, PTA3 = I2C SDA   (ALT3 -> LPI2C0)
 *
 *  Chi dung 1 thanh ghi duy nhat: nhiet do (khong doc humidity/pressure).
 */
#ifndef INC_BME280_H_
#define INC_BME280_H_

#include "StandardTypes.h"

/* khoi tao LPI2C0, doc chip id (0x60), doc calibration, bat che do do
 *  nhiet do x2/normal.  Tra E_OK neu co sensor va khoi tao thanh cong.   */
Std_ReturnType BME280_Init(void);

/* Doc nhiet do mot lan.
 *  *temp01 = nhiet do * 100  (don vi 0.01 do C)
 *      2534 ->  25.34 do C
 *     -1250 -> -12.50 do C
 *  Tra E_NOT_OK neu loi I2C / sensor khong phan hoi -> *temp01 giu nguyen. */
Std_ReturnType BME280_ReadTemperature(int32_t *temp01);
Std_ReturnType BME280_Recover(void);
#endif /* INC_BME280_H_ */

