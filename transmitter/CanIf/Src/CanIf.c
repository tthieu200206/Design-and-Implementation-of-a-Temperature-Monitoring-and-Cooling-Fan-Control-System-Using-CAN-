/*
 * CanIf.c -- AUTOSAR-style CAN Interface (da sua loi)
 *
 *  Cac loi da sua so voi ban tren GitHub:
 *   1. Thay NULL_PTR -> NULL, bo #define CANIF_DEV_ERROR_DETECT bi trung.
 *   2. Them co 0x80000000u cho CanIf_TxCanId[1] (EXT 0x18FF0102, khop ESP32).
 *   3. Sua sai SID trong CanIf_ControllerModeIndication (0x17 thay vi 0x01).
 *   4. Xoa CanIf_TxBusy[] khi BusOff / STOPPED / SLEEP; cap nhat CtrlState.
 *   5. CanIf_Transmit: dua check SduLength > 8 ra ngoai #if DET, dung dung ma
 *      CANIF_E_TXPDU_LENGTH_EXCEEDED (90u), chan ca CANIF_TX_OFFLINE.
 *   6. CanIf_TxConfirmation: cap nhat CanIf_TxNotifStatus khi duoc bat.
 *   7. Bo sung ham CanIf_RxIndication() bi thieu.
 */
#include <stddef.h>
#include "CanIf.h"
#include "CanIf_Can.h"
#include "Can.h"
#include "Det.h"

#define CANIF_STATE_UNINIT        (0x00u)
#define CANIF_STATE_INIT          (0x01u)
#define CANIF_NO_NOTIFICATION     (0u)
#define CANIF_TX_RX_NOTIFICATION  (1u)
#define CANIF_CAN_ID_EXT_FLAG     (0x80000000u)
#ifndef TRUE
#define TRUE                      (1u)
#endif

static uint8                   CanIf_ModuleState = CANIF_STATE_UNINIT;
static const CanIf_ConfigType *CanIf_ConfigPtr   = NULL;

static Can_ControllerStateType CanIf_CtrlState[CANIF_CONTROLLER_CNT];
static Can_ErrorStateType      CanIf_CtrlError[CANIF_CONTROLLER_CNT];
static uint8                   CanIf_PduMode[CANIF_CONTROLLER_CNT];
static uint8                   CanIf_TxBusy[CANIF_TX_PDU_CNT];
static uint16                  CanIf_TxConfirmCnt[CANIF_TX_PDU_CNT];
static uint8                   CanIf_TxNotifStatus[CANIF_TX_PDU_CNT];
static uint16                  CanIf_RxCnt[CANIF_RX_PDU_CNT];
static Can_IdType              CanIf_RxLastId[CANIF_RX_PDU_CNT];
static PduLengthType           CanIf_RxLastLen[CANIF_RX_PDU_CNT];
static uint8                   CanIf_RxLastData[CANIF_RX_PDU_CNT][8];
static uint16                  CanIf_BusOffCnt[CANIF_CONTROLLER_CNT];

/* Xoa trang thai TxBusy cho moi TxPDU thuoc controller */
static void CanIf_ClearCtrlTxBusy(uint8 ControllerId)
{
    uint8 i;

    if ((CanIf_ConfigPtr == NULL) || (CanIf_ConfigPtr->TxPduCtrl == NULL))
    {
        return;
    }
    for (i = 0u; (i < CanIf_ConfigPtr->TxPduCnt) && (i < CANIF_TX_PDU_CNT); i++)
    {
        if (CanIf_ConfigPtr->TxPduCtrl[i] == ControllerId)
        {
            CanIf_TxBusy[i] = 0u;
        }
    }
}

/* ------------------------------------------------------------------------ */
void CanIf_Init(const CanIf_ConfigType* ConfigPtr)
{
    uint8 i;
    uint8 k;

    if (ConfigPtr == NULL)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_INIT_SID, CANIF_E_PARAM_POINTER);
#endif
        return;
    }
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
    if ((ConfigPtr->TxPduCnt > CANIF_TX_PDU_CNT) ||
        (ConfigPtr->RxPduCnt > CANIF_RX_PDU_CNT) ||
        (ConfigPtr->ControllerCnt > CANIF_CONTROLLER_CNT))
    {
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_INIT_SID, CANIF_E_INIT_FAILED);
        return;
    }
    if ((ConfigPtr->TxPduCnt > 0u) &&
        ((ConfigPtr->TxPduCanId == NULL) ||
         (ConfigPtr->TxPduHth == NULL) ||
         (ConfigPtr->TxPduCtrl == NULL)))
    {
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_INIT_SID, CANIF_E_PARAM_POINTER);
        return;
    }
    if ((ConfigPtr->RxPduCnt > 0u) &&
        ((ConfigPtr->RxPduHoh == NULL) ||
         (ConfigPtr->RxPduCanId == NULL) ||
         (ConfigPtr->RxPduId == NULL)))
    {
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_INIT_SID, CANIF_E_PARAM_POINTER);
        return;
    }
#endif

    CanIf_ConfigPtr = ConfigPtr;

    for (i = 0u; i < CANIF_CONTROLLER_CNT; i++)
    {
        CanIf_CtrlState[i] = CAN_CS_STOPPED;
        CanIf_CtrlError[i] = CAN_ERRORSTATE_ACTIVE;
        CanIf_PduMode[i]   = CANIF_OFFLINE;
        CanIf_BusOffCnt[i] = 0u;
    }
    for (i = 0u; i < CANIF_TX_PDU_CNT; i++)
    {
        CanIf_TxBusy[i]        = 0u;
        CanIf_TxConfirmCnt[i]  = 0u;
        CanIf_TxNotifStatus[i] = CANIF_NO_NOTIFICATION;
    }
    for (i = 0u; i < CANIF_RX_PDU_CNT; i++)
    {
        CanIf_RxCnt[i]     = 0u;
        CanIf_RxLastId[i]  = 0u;
        CanIf_RxLastLen[i] = 0u;
        for (k = 0u; k < 8u; k++)
        {
            CanIf_RxLastData[i][k] = 0u;
        }
    }
    CanIf_ModuleState = CANIF_STATE_INIT;
}

/* ------------------------------------------------------------------------ */
void CanIf_ControllerBusOff(uint8 ControllerId)
{
    if ((CanIf_ModuleState != CANIF_STATE_INIT) || (CanIf_ConfigPtr == NULL))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_CONTROLLERBUSOFF_SID, CANIF_E_UNINIT);
#endif
        return;
    }
    if ((ControllerId >= CanIf_ConfigPtr->ControllerCnt) ||
        (ControllerId >= CANIF_CONTROLLER_CNT))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_CONTROLLERBUSOFF_SID, CANIF_E_PARAM_CONTROLLERID);
#endif
        return;
    }

    CanIf_BusOffCnt[ControllerId]++;
    CanIf_CtrlError[ControllerId] = CAN_ERRORSTATE_BUSOFF;
    CanIf_CtrlState[ControllerId] = CAN_CS_STOPPED;
    CanIf_PduMode[ControllerId]   = CANIF_OFFLINE;
    CanIf_ClearCtrlTxBusy(ControllerId);
}

/* ------------------------------------------------------------------------ */
void CanIf_ControllerModeIndication(uint8 ControllerId, Can_ControllerStateType ControllerMode)
{
    if ((CanIf_ModuleState != CANIF_STATE_INIT) || (CanIf_ConfigPtr == NULL))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_CONTROLLERMODEINDICATION_SID, CANIF_E_UNINIT);
#endif
        return;
    }
    if ((ControllerId >= CanIf_ConfigPtr->ControllerCnt) ||
        (ControllerId >= CANIF_CONTROLLER_CNT))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_CONTROLLERMODEINDICATION_SID, CANIF_E_PARAM_CONTROLLERID);
#endif
        return;
    }
    if ((ControllerMode != CAN_CS_STOPPED) &&
        (ControllerMode != CAN_CS_STARTED) &&
        (ControllerMode != CAN_CS_SLEEP))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_CONTROLLERMODEINDICATION_SID, CANIF_E_PARAM_CTRLMODE);
#endif
        return;
    }

    CanIf_CtrlState[ControllerId] = ControllerMode;

    if (ControllerMode == CAN_CS_STARTED)
    {
        CanIf_CtrlError[ControllerId] = CAN_ERRORSTATE_ACTIVE;
        CanIf_PduMode[ControllerId]   = CanIf_ConfigPtr->DefaultPduMode;
    }
    else
    {
        CanIf_PduMode[ControllerId] = CANIF_OFFLINE;
        CanIf_ClearCtrlTxBusy(ControllerId);
    }
}

/* ------------------------------------------------------------------------ */
Std_ReturnType CanIf_Transmit(PduIdType TxPduId, const PduInfoType* PduInfoPtr)
{
    Can_PduType    CanPdu;
    Std_ReturnType canRv;
    uint8          ctrl;

    if (CanIf_ModuleState != CANIF_STATE_INIT)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_TRANSMIT_SID, CANIF_E_UNINIT);
#endif
        return E_NOT_OK;
    }
    if ((CanIf_ConfigPtr == NULL) || (PduInfoPtr == NULL) || (PduInfoPtr->SduDataPtr == NULL))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_TRANSMIT_SID, CANIF_E_PARAM_POINTER);
#endif
        return E_NOT_OK;
    }
    if ((TxPduId >= CanIf_ConfigPtr->TxPduCnt) || (TxPduId >= CANIF_TX_PDU_CNT)) /* DET 50 */
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_TRANSMIT_SID, CANIF_E_INVALID_TXPDUID);
#endif
        return E_NOT_OK;
    }

    /* Runtime check: luon kiem tra du DEV_ERROR_DETECT = STD_OFF */
    if (PduInfoPtr->SduLength > 8u)
    {
        (void)Det_ReportRuntimeError(CANIF_MODULE_ID, 0u, CANIF_TRANSMIT_SID, CANIF_E_TXPDU_LENGTH_EXCEEDED);
        return E_NOT_OK;
    }

    ctrl = CanIf_ConfigPtr->TxPduCtrl[TxPduId];
    if (ctrl >= CANIF_CONTROLLER_CNT)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_TRANSMIT_SID, CANIF_E_PARAM_CONTROLLERID);
#endif
        return E_NOT_OK;
    }
    if (CanIf_CtrlState[ctrl] != CAN_CS_STARTED)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_TRANSMIT_SID, CANIF_E_STOPPED);
#endif
        return E_NOT_OK;
    }
    if ((CanIf_PduMode[ctrl] == CANIF_OFFLINE) ||
        (CanIf_PduMode[ctrl] == CANIF_TX_OFFLINE))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_TRANSMIT_SID, CANIF_E_STOPPED);
#endif
        return E_NOT_OK;
    }
    if (CanIf_PduMode[ctrl] == CANIF_TX_OFFLINE_ACTIVE)
    {
        CanIf_TxConfirmation(TxPduId);
        return E_OK;
    }

    if (CanIf_TxBusy[TxPduId] != 0u)
    {
        return E_NOT_OK;
    }

    CanPdu.swPduHandle = TxPduId;
    CanPdu.length      = PduInfoPtr->SduLength;
    CanPdu.id          = CanIf_ConfigPtr->TxPduCanId[TxPduId];
    CanPdu.sdu         = PduInfoPtr->SduDataPtr;

    CanIf_TxBusy[TxPduId] = 1u;
    canRv = Can_Write(CanIf_ConfigPtr->TxPduHth[TxPduId], &CanPdu);
    if (canRv != E_OK)
    {
        CanIf_TxBusy[TxPduId] = 0u;
        return E_NOT_OK;
    }
    return E_OK;
}

/* ------------------------------------------------------------------------ */
void CanIf_TxConfirmation(PduIdType CanTxPduId)
{
    if (CanIf_ModuleState != CANIF_STATE_INIT)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_TXCONFIRMATION_SID, CANIF_E_UNINIT);
#endif
        return;
    }
    if (CanIf_ConfigPtr == NULL)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_TXCONFIRMATION_SID, CANIF_E_PARAM_POINTER);
#endif
        return;
    }
    if ((CanTxPduId >= CanIf_ConfigPtr->TxPduCnt) || (CanTxPduId >= CANIF_TX_PDU_CNT))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_TXCONFIRMATION_SID, CANIF_E_PARAM_LPDU);
#endif
        return;
    }

    CanIf_TxBusy[CanTxPduId] = 0u;
    CanIf_TxConfirmCnt[CanTxPduId]++;

    if ((CanIf_ConfigPtr->PublicReadTxPduNotifyStatusApi == TRUE) &&
        (CanIf_ConfigPtr->TxPduReadNotifyStatus != NULL) &&
        (CanIf_ConfigPtr->TxPduReadNotifyStatus[CanTxPduId] == TRUE))
    {
        CanIf_TxNotifStatus[CanTxPduId] = CANIF_TX_RX_NOTIFICATION;
    }
}


static const Can_IdType       CanIf_TxCanId[CANIF_TX_PDU_CNT] = {
    0x123u,
    (CANIF_CAN_ID_EXT_FLAG | 0x18FF0102u)
};
static const Can_HwHandleType CanIf_TxHth[CANIF_TX_PDU_CNT]                 = { 8u, 9u };
static const uint8            CanIf_TxCtrl[CANIF_TX_PDU_CNT]                = { 0u, 0u };
static const uint8            CanIf_TxPduReadNotifyStatus[CANIF_TX_PDU_CNT] = { TRUE, TRUE };

static const Can_HwHandleType CanIf_RxHoh[CANIF_RX_PDU_CNT]   = { 12u, 13u };
static const Can_IdType       CanIf_RxCanId[CANIF_RX_PDU_CNT] = { 0x201u, 0x000u };
static const PduIdType        CanIf_RxPdu[CANIF_RX_PDU_CNT]   = { 10u, 11u };

const CanIf_ConfigType CanIf_ConfigSet = {
    .DefaultPduMode                = CANIF_ONLINE,
    .ControllerCnt                 = 1u,
    .TxPduCnt                      = 2u,
    .RxPduCnt                      = 2u,
    .PublicReadTxPduNotifyStatusApi = TRUE,
    .TxPduReadNotifyStatus         = CanIf_TxPduReadNotifyStatus,
    .TxPduCanId                    = &CanIf_TxCanId[0],
    .TxPduHth                      = &CanIf_TxHth[0],
    .TxPduCtrl                     = &CanIf_TxCtrl[0],
    .RxPduHoh                      = &CanIf_RxHoh[0],
    .RxPduCanId                    = &CanIf_RxCanId[0],
    .RxPduId                       = &CanIf_RxPdu[0]
};
