/*
 * fan.h -- dieu khien quat L9110 + nut SW2 (manual) + che do auto
 *
 *  Pin da cau hinh trong board/pin_mux.c:
 *    PTA12 = L9110 INA   (output)
 *    PTA13 = L9110 INB   (output)
 *    PTC12 = SW2         (input)
 *
 *  Bang chan L9110:
 *    INA  INB   ket qua
 *     1     0   quay thuan  -> QUAT BAT
 *     0     0   dung        -> QUAT TAT
 *     0     1   quay nguoc
 *     1     1   brake (chan)
 *
 *  Che do:
 *    AUTO   : quat bat khi nhiet do >= 30.00 C, tat khi <= 28.00 C
 *             (co hysteresis 2 C de khong rung)
 *    MANUAL : SW2 ngan ( < 2 s ) -> dao trang thai quat
 *             SW2 dai  ( >= 2 s ) -> quay lai che do AUTO
 */
#ifndef INC_FAN_H_
#define INC_FAN_H_

#include "StandardTypes.h"

#define FAN_MODE_AUTO     (0u)
#define FAN_MODE_MANUAL   (1u)

#define FAN_OFF           (0u)
#define FAN_ON            (1u)

/* dat ban dau: quat tat, che do AUTO, PTA12/13 = 0 */
void FAN_Init(void);

/* goi dinh ky (10 ms).  temp01 = nhiet do * 0.01 do C de dieu khien tu dong */
void FAN_Task(int32_t temp01, uint8 tempValid);

uint8 FAN_GetMode(void);    /* FAN_MODE_AUTO / FAN_MODE_MANUAL */
uint8 FAN_GetState(void);   /* FAN_OFF / FAN_ON                */

#endif /* INC_FAN_H_ */

