/*
 * CanIf.c
 * AUTOSAR CP Release 4.4.0 CAN Interface Implementation for ESP32
 * Merged: Nghia (Init & Indications) + Trung (RxIndication)
 */

#include "CanIf.h"
#include "Det.h"

#define CANIF_STATE_UNINIT  (0x00u)
#define CANIF_STATE_INIT    (0x01u)

/* --- Internal State ----------------------------------------------------- */
static uint8              CanIf_ModuleState = CANIF_STATE_UNINIT;
static CanIf_PduModeType  CanIf_PduMode[CANIF_CONTROLLER_CNT];
static Can_ErrorStateType CanIf_CtrlError[CANIF_CONTROLLER_CNT];
static uint16             CanIf_BusOffCnt[CANIF_CONTROLLER_CNT];

/* --- Shared State ------------------------------------------------------- */
Can_ControllerStateType CanIf_CtrlMode  = CAN_CS_UNINIT;
const CanIf_ConfigType* CanIf_ActiveCfg = NULL;

/* =========================================================================
 * 1. CanIf_Init()  [SWS_CANIF_00001]  Service ID: 0x01
 * ========================================================================= */
void CanIf_Init(const CanIf_ConfigType* ConfigPtr)
{
    uint8 i;

#if (CANIF_DEV_ERROR_DETECT == STD_ON)
    if (ConfigPtr == NULL)
    {
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_SID_INIT, CANIF_E_PARAM_POINTER);
        return;
    }
    if ((ConfigPtr->ControllerCnt == 0u) ||
        (ConfigPtr->ControllerCnt > CANIF_CONTROLLER_CNT) ||
        ((ConfigPtr->NumRxPdus > 0u) && (ConfigPtr->RxPduCfg == NULL)))
    {
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_SID_INIT, CANIF_E_INIT_FAILED);
        return;
    }
#endif

    /* [SWS_CANIF_00085], [SWS_CANIF_00864]: Initialize state, buffers & flags */
    CanIf_ActiveCfg = ConfigPtr;
    CanIf_CtrlMode  = CAN_CS_STOPPED;

    for (i = 0u; i < CANIF_CONTROLLER_CNT; i++)
    {
        CanIf_PduMode[i]   = CANIF_OFFLINE;
        CanIf_CtrlError[i] = CAN_ERRORSTATE_ACTIVE;
        CanIf_BusOffCnt[i] = 0u;
    }

    CanIf_ModuleState = CANIF_STATE_INIT;
}

/* =========================================================================
 * 2. CanIf_ControllerModeIndication()  [SWS_CANIF_00699]  Service ID: 0x17
 * ========================================================================= */
void CanIf_ControllerModeIndication(uint8 ControllerId, Can_ControllerStateType ControllerMode)
{
    /* [SWS_CANIF_00702]: Ignore notification if CanIf is not initialized */
    if ((CanIf_ModuleState != CANIF_STATE_INIT) ||
        (CanIf_CtrlMode == CAN_CS_UNINIT) ||
        (CanIf_ActiveCfg == NULL))
    {
        return;
    }

    if (ControllerId >= CanIf_ActiveCfg->ControllerCnt)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_SID_CONTROLLER_MODE_INDICATION, CANIF_E_PARAM_CONTROLLERID); /* [SWS_CANIF_00700] */
#endif
        return;
    }

#if (CANIF_DEV_ERROR_DETECT == STD_ON)
    if ((ControllerMode != CAN_CS_STOPPED) &&
        (ControllerMode != CAN_CS_STARTED) &&
        (ControllerMode != CAN_CS_SLEEP))
    {
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_SID_CONTROLLER_MODE_INDICATION, CANIF_E_PARAM_CTRLMODE);
        return;
    }
#endif

    CanIf_CtrlMode = ControllerMode;

    if (ControllerMode == CAN_CS_STARTED)
    {
        CanIf_PduMode[ControllerId]   = CanIf_ActiveCfg->DefaultPduMode;
        CanIf_CtrlError[ControllerId] = CAN_ERRORSTATE_ACTIVE;
    }
    else if (ControllerMode == CAN_CS_STOPPED)
    {
        /* [SWS_CANIF_00866]: STOPPED sets PDU channel mode to CANIF_TX_OFFLINE */
        CanIf_PduMode[ControllerId] = CANIF_TX_OFFLINE;
    }
    else
    {
        /* [SWS_CANIF_00865]: SLEEP sets PDU channel mode to CANIF_OFFLINE */
        CanIf_PduMode[ControllerId] = CANIF_OFFLINE;
    }
}

/* =========================================================================
 * 3. CanIf_ControllerBusOff()  [SWS_CANIF_00218]  Service ID: 0x16
 * ========================================================================= */
void CanIf_ControllerBusOff(uint8 ControllerId)
{
    /* [SWS_CANIF_00431]: Ignore notification if CanIf is not initialized */
    if ((CanIf_ModuleState != CANIF_STATE_INIT) ||
        (CanIf_CtrlMode == CAN_CS_UNINIT) ||
        (CanIf_ActiveCfg == NULL))
    {
        return;
    }

    if (ControllerId >= CanIf_ActiveCfg->ControllerCnt)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_SID_CONTROLLER_BUSOFF, CANIF_E_PARAM_CONTROLLERID); /* [SWS_CANIF_00429] */
#endif
        return;
    }

    CanIf_BusOffCnt[ControllerId]++;
    CanIf_CtrlError[ControllerId] = CAN_ERRORSTATE_BUSOFF;
    CanIf_CtrlMode                = CAN_CS_STOPPED;
    /* [SWS_CANIF_00866]: BusOff sets PDU channel mode to CANIF_TX_OFFLINE */
    CanIf_PduMode[ControllerId]   = CANIF_TX_OFFLINE;
}

/* =========================================================================
 * 4. CanIf_RxIndication()  [SWS_CANIF_00006]  Service ID: 0x14
 * ========================================================================= */
void CanIf_RxIndication(const Can_HwType* Mailbox, const PduInfoType* PduInfoPtr)
{
    if ((CanIf_CtrlMode == CAN_CS_UNINIT) || (CanIf_ActiveCfg == NULL))
    {
        return;
    }
    if ((Mailbox == NULL) || (PduInfoPtr == NULL) || (PduInfoPtr->SduDataPtr == NULL))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0U, CANIF_SID_RX_INDICATION, CANIF_E_PARAM_POINTER);
#endif
        return;
    }
    if (Mailbox->Hoh != 0U)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0U, CANIF_SID_RX_INDICATION, CANIF_E_PARAM_HOH);
#endif
        return;
    }

    uint32_t rx_id_raw  = Mailbox->CanId & 0x1FFFFFFFUL;
    uint32_t rx_id_type = Mailbox->CanId & 0xC0000000UL;

    /* [SWS_CANIF_00389]: Lọc phần mềm theo danh sách RxPduCfg */
    for (uint8_t i = 0U; i < CanIf_ActiveCfg->NumRxPdus; i++)
    {
        const CanIf_RxPduCfgType* cfg = &CanIf_ActiveCfg->RxPduCfg[i];
        uint32_t cfg_id_raw  = cfg->CanId & 0x1FFFFFFFUL;
        uint32_t cfg_id_type = cfg->CanId & 0xC0000000UL;

        if ((cfg->Hoh == Mailbox->Hoh) && (cfg_id_raw == rx_id_raw) && (cfg_id_type == rx_id_type))
        {
            /* [SWS_CANIF_00390], [SWS_CANIF_00168]: Kiểm tra độ dài dữ liệu DLC */
            if (cfg->LengthCheck && (PduInfoPtr->SduLength < cfg->DataLength))
            {
                (void)Det_ReportRuntimeError(CANIF_MODULE_ID, 0U, CANIF_SID_RX_INDICATION, CANIF_E_INVALID_DATA_LENGTH);
                return;
            }
            /* [SWS_CANIF_00135]: Gửi dữ liệu hợp lệ lên tầng ứng dụng */
            User_CanRxIndication(cfg->RxPduId, PduInfoPtr);
            return;
        }
    }
}

/* --- Helper Getters for Diagnostics / Testing --------------------------- */
Std_ReturnType CanIf_GetControllerMode(uint8 ControllerId, Can_ControllerStateType* ControllerModePtr)
{
    if ((CanIf_ModuleState != CANIF_STATE_INIT) || (CanIf_ActiveCfg == NULL))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_SID_GET_CONTROLLER_MODE, CANIF_E_UNINIT);
#endif
        return E_NOT_OK;
    }
    if (ControllerId >= CanIf_ActiveCfg->ControllerCnt)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_SID_GET_CONTROLLER_MODE, CANIF_E_PARAM_CONTROLLERID);
#endif
        return E_NOT_OK;
    }
    if (ControllerModePtr == NULL)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, CANIF_SID_GET_CONTROLLER_MODE, CANIF_E_PARAM_POINTER);
#endif
        return E_NOT_OK;
    }
    *ControllerModePtr = CanIf_CtrlMode;
    return E_OK;
}

Std_ReturnType CanIf_GetPduMode(uint8 ControllerId, CanIf_PduModeType* PduModePtr)
{
    if ((CanIf_ModuleState != CANIF_STATE_INIT) || (CanIf_ActiveCfg == NULL))
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, 0x0Au, CANIF_E_UNINIT);
#endif
        return E_NOT_OK;
    }
    if (ControllerId >= CanIf_ActiveCfg->ControllerCnt)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, 0x0Au, CANIF_E_PARAM_CONTROLLERID);
#endif
        return E_NOT_OK;
    }
    if (PduModePtr == NULL)
    {
#if (CANIF_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CANIF_MODULE_ID, 0u, 0x0Au, CANIF_E_PARAM_POINTER);
#endif
        return E_NOT_OK;
    }
    *PduModePtr = CanIf_PduMode[ControllerId];
    return E_OK;
}

/* --- Default Rx PDU Configuration matching S32K144 Transmitter ---------- */
static const CanIf_RxPduCfgType CanIf_RxPduCfgTable[CANIF_RX_PDU_CNT] = {
    { .Hoh = 0u, .CanId = 0x123u,                        .LengthCheck = TRUE, .DataLength = 8u, .RxPduId = 0u },
    { .Hoh = 0u, .CanId = (0x80000000UL | 0x18FF0102UL), .LengthCheck = TRUE, .DataLength = 8u, .RxPduId = 1u }
};

const CanIf_ConfigType CanIf_ConfigSet = {
    .DefaultPduMode = CANIF_ONLINE,
    .ControllerCnt  = 1u,
    .NumRxPdus      = CANIF_RX_PDU_CNT,
    .RxPduCfg       = &CanIf_RxPduCfgTable[0]
};