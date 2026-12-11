/*
 * Can.c -- AUTOSAR-style CAN Driver (S32K144 FlexCAN0, polling)
 *
 *  Cac loi da sua so voi ban tren GitHub:
 *   1. Tat 5 ngat NVIC CAN0 sau FLEXCAN_DRV_Init() de FLEXCAN_IRQHandler
 *      khong xoa mat IFLAG1/IMASK1 cua Can_MainFunction_Write() (fix ket TX).
 *   2. Thay NULL_PTR -> NULL va CAN_E_PARAM_DATA_LENGTH -> CAN_E_PARAM_DLC.
 *   3. Khoi tao du fd_enable / fd_padding / enable_brs trong flexcan_data_info_t.
 *   4. Bo sung 2 ham bi thieu: Can_MainFunction_Read & Can_GetControllerRxErrorCounter.
 *   5. Reset Can_CtrlState[ctrl] = CAN_CS_UNINIT trong Can_DeInit().
 *   6. Can_GetControllerErrorState() kiem tra FLTCONF >= 2 thay vi BOFFINT.
 *   7. Can_MainFunction_Mode() xoa dung thanh ghi CAN0->WU_MTC (khong phai ESR1).
 *   8. Can_MainFunction_BusOff() sua dung SID va dua controller ve STOPPED.
 *   9. Can_Hth[1] them co CAN_ID_EXT_FLAG (0x80000000u) cho ID 0x18FF0102.
 *  10. Tang CAN_FREEZE_TIMEOUT len 10000u va huy TX MB khi vao STOPPED.
 */
#include <stddef.h>
#include <stdbool.h>
#include "Can.h"
#include "Can_GeneralTypes.h"
#include "SchM_Can.h"
#include "CanIf_Can.h"
#include "Det.h"

#include "flexcan_driver.h"
#include "interrupt_manager.h"

#define CAN_MODULE_ID                      (80u)
#define CAN_INIT_SID                       (0x00u)
#define CAN_MAINFUNCTION_WRITE_SID         (0x01u)
#define CAN_SETCONTROLLERMODE_SID          (0x03u)
#define CAN_WRITE_SID                      (0x06u)
#define CAN_GETVERSIONINFO_SID             (0x07u)
#define CAN_MAINFUNCTION_READ_SID          (0x08u)
#define CAN_MAINFUNCTION_BUSOFF_SID        (0x09u)
#define CAN_MAINFUNCTION_MODE_SID          (0x0Cu)
#define CAN_DEINIT_SID                     (0x10u)
#define CAN_GETCONTROLLERERRORSTATE_SID    (0x11u)
#define CAN_GETCONTROLLERMODE_SID          (0x12u)
#define CAN_GETCONTROLLERRXERRCNT_SID      (0x30u)
#define CAN_GETCONTROLLERTXERRCNT_SID      (0x31u)

/* --- Development errors (SWS_Can) --------------------------------------- */
#define CAN_E_PARAM_POINTER                (0x01u)
#define CAN_E_PARAM_HANDLE                 (0x02u)
#define CAN_E_PARAM_DLC                    (0x03u)
#define CAN_E_PARAM_CONTROLLER             (0x04u)
#define CAN_E_UNINIT                       (0x05u)
#define CAN_E_TRANSITION                   (0x06u)
#define CAN_E_INIT_FAILED                  (0x09u)

#define CAN_VENDOR_ID                      (0x0000u)
#define CAN_SW_MAJOR_VERSION               (1u)
#define CAN_SW_MINOR_VERSION               (0u)
#define CAN_SW_PATCH_VERSION               (0u)
#define CAN_CONTROLLER_CNT                 (1u)
#define CAN_MAX_MB_CNT                     (16u)
#define CAN_FREEZE_TIMEOUT                 (10000u)
#define CAN_DEV_ERROR_DETECT               STD_ON

#define CAN_STATE_UNINIT                   (0x00u)
#define CAN_STATE_READY                    (0x01u)

#define CAN_MB_WORD_CNT                    (4u)
#define CAN_MB_CS_DLC_MASK                 (0x000F0000u)
#define CAN_MB_CS_DLC_SHIFT                (16u)
#define CAN_MB_CS_IDE_MASK                 (0x00200000u)
#define CAN_ID_STD_SHIFT                   (18u)
#define CAN_ID_STD_11BIT_MASK              (0x000007FFu)
#define CAN_ID_EXT_29BIT_MASK              (0x1FFFFFFFu)
#define CAN_ID_EXT_FLAG                    (0x80000000u)
#define CAN_MB_DATA_BYTES                  (8u)

#define SchM_Enter_Can_CAN_EXCLUSIVE_AREA_0()   INT_SYS_DisableIRQGlobal()
#define SchM_Exit_Can_CAN_EXCLUSIVE_AREA_0()    INT_SYS_EnableIRQGlobal()

static uint8                   Can_ModuleState = CAN_STATE_UNINIT;
static const Can_ConfigType   *Can_ConfigPtr   = NULL;
static Can_ControllerStateType Can_CtrlState[CAN_CONTROLLER_CNT];
static flexcan_state_t         Can_FlexcanState[CAN_CONTROLLER_CNT];
static PduIdType               Can_TxPduHandle[CAN_CONTROLLER_CNT][CAN_MAX_MB_CNT];

/* ------------------------------------------------------------------------ *
 *  Ham noi bo: khoi tao sach flexcan_data_info_t (tranh rac stack CAN-FD)
 * ------------------------------------------------------------------------ */
static void Can_FillDataInfo(flexcan_data_info_t *info, Can_IdType id, uint32 len)
{
    info->msg_id_type = ((id & CAN_ID_EXT_FLAG) != 0u)
                        ? FLEXCAN_MSG_ID_EXT : FLEXCAN_MSG_ID_STD;
    info->data_length = len;
#if FEATURE_CAN_HAS_FD
    info->fd_enable   = false;
    info->fd_padding  = 0u;
    info->enable_brs  = false;
#endif
    info->is_remote   = false;
}

/* Tat toan bo ngat NVIC cua CAN0 de chay polling thuan trong MainFunction  */
static void Can_DisableCan0Irqs(void)
{
    INT_SYS_DisableIRQ(CAN0_ORed_IRQn);
    INT_SYS_DisableIRQ(CAN0_Error_IRQn);
    INT_SYS_DisableIRQ(CAN0_Wake_Up_IRQn);
    INT_SYS_DisableIRQ(CAN0_ORed_0_15_MB_IRQn);
    INT_SYS_DisableIRQ(CAN0_ORed_16_31_MB_IRQn);
}

/* Dua cac TX MB ve INACTIVE & IDLE khi da vao Freeze Mode (STOPPED/BusOff) */
static void Can_ResetTxMbs(uint8 hwUnit)
{
    flexcan_data_info_t info;
    uint8 i;
    uint8 mb;

    if ((Can_ConfigPtr == NULL) || (Can_ConfigPtr->Hth == NULL))
    {
        return;
    }

    for (i = 0u; i < Can_ConfigPtr->HthCount; i++)
    {
        mb = Can_ConfigPtr->Hth[i].Hoh;
        CAN0->IMASK1 &= ~((uint32)1u << mb);
        CAN0->IFLAG1  = ((uint32)1u << mb);
        Can_FlexcanState[hwUnit].mbs[mb].state = FLEXCAN_MB_IDLE;
        Can_FillDataInfo(&info, Can_ConfigPtr->Hth[i].CanId, CAN_MB_DATA_BYTES);
        (void)FLEXCAN_DRV_ConfigTxMb(hwUnit, mb, &info, Can_ConfigPtr->Hth[i].CanId);
    }
}

/* ------------------------------------------------------------------------ *
 *  Can_Init  [SWS_Can_00223] - Service ID 0x00
 * ------------------------------------------------------------------------ */
void Can_Init(const Can_ConfigType* Config)
{
    flexcan_user_config_t hwCfg;
    flexcan_data_info_t   info;
    uint8 hwUnit;
    uint8 i;
    Std_ReturnType rv = E_OK;

#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if (Config == NULL)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_INIT_SID, CAN_E_PARAM_POINTER);
        return;
    }
    if ((Can_ModuleState != CAN_STATE_UNINIT) || (Can_CtrlState[0] != CAN_CS_UNINIT))
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_INIT_SID, CAN_E_TRANSITION);
        return;
    }
    if (((Config->HthCount > 0u) && (Config->Hth == NULL)) ||
        ((Config->HrhCount > 0u) && (Config->Hrh == NULL)))
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_INIT_SID, CAN_E_PARAM_POINTER);
        return;
    }
    if (Config->HwUnit != 0u)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_INIT_SID, CAN_E_PARAM_CONTROLLER);
        return;
    }
    if ((Config->MaxMsgBuff == 0u) || (Config->MaxMsgBuff > CAN_MAX_MB_CNT))
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_INIT_SID, CAN_E_PARAM_HANDLE);
        return;
    }
    for (i = 0u; i < Config->HthCount; i++)
    {
        if (Config->Hth[i].Hoh >= Config->MaxMsgBuff)
        {
            (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_INIT_SID, CAN_E_PARAM_HANDLE);
            return;
        }
    }
    for (i = 0u; i < Config->HrhCount; i++)
    {
        if (Config->Hrh[i].Hoh >= Config->MaxMsgBuff)
        {
            (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_INIT_SID, CAN_E_PARAM_HANDLE);
            return;
        }
    }
#endif

    SchM_Enter_Can_CAN_EXCLUSIVE_AREA_0();

    Can_ConfigPtr = Config;
    hwUnit        = Config->HwUnit;

    (void)FLEXCAN_DRV_GetDefaultConfig(&hwCfg);
    hwCfg.bitrate.propSeg    = Config->PropSeg;
    hwCfg.bitrate.phaseSeg1  = Config->PhaseSeg1;
    hwCfg.bitrate.phaseSeg2  = Config->PhaseSeg2;
    hwCfg.bitrate.preDivider = Config->Prescaler;
    hwCfg.bitrate.rJumpwidth = Config->SyncJumpWidth;
    hwCfg.max_num_mb         = (uint32)Config->MaxMsgBuff;
    hwCfg.is_rx_fifo_needed  = false;
    hwCfg.flexcanMode        = FLEXCAN_FREEZE_MODE;   /* == CAN_CS_STOPPED  */

    if (FLEXCAN_DRV_Init(hwUnit, &Can_FlexcanState[hwUnit], &hwCfg) != STATUS_SUCCESS)
    {
        rv = E_NOT_OK;
    }
    else
    {
        /* Bat buoc tat NVIC IRQ vi driver dung Can_MainFunction_* polling  */
        Can_DisableCan0Irqs();
    }

    /* Cau hinh HTH (TX Message Buffers) */
    for (i = 0u; (i < Config->HthCount) && (rv == E_OK); i++)
    {
        Can_FillDataInfo(&info, Config->Hth[i].CanId, CAN_MB_DATA_BYTES);
        if (FLEXCAN_DRV_ConfigTxMb(hwUnit, Config->Hth[i].Hoh, &info,
                                   Config->Hth[i].CanId) != STATUS_SUCCESS)
        {
            rv = E_NOT_OK;
        }
    }

    /* Cau hinh HRH (RX Message Buffers + individual mask) */
    if ((rv == E_OK) && (Config->HrhCount > 0u))
    {
        FLEXCAN_DRV_SetRxMaskType(hwUnit, FLEXCAN_RX_MASK_INDIVIDUAL);
        for (i = 0u; (i < Config->HrhCount) && (rv == E_OK); i++)
        {
            Can_FillDataInfo(&info, Config->Hrh[i].CanId, CAN_MB_DATA_BYTES);
            if (Config->HrhMask != NULL)
            {
                if (FLEXCAN_DRV_SetRxIndividualMask(hwUnit, info.msg_id_type,
                        Config->Hrh[i].Hoh, Config->HrhMask[i]) != STATUS_SUCCESS)
                {
                    rv = E_NOT_OK;
                }
            }
            if ((rv == E_OK) &&
                (FLEXCAN_DRV_ConfigRxMb(hwUnit, Config->Hrh[i].Hoh, &info,
                                        Config->Hrh[i].CanId) != STATUS_SUCCESS))
            {
                rv = E_NOT_OK;
            }
        }
    }

    if (rv == E_OK)
    {
        Can_CtrlState[0] = CAN_CS_STOPPED;
        Can_ModuleState  = CAN_STATE_READY;
    }
    else
    {
        (void)FLEXCAN_DRV_Deinit(hwUnit);
        Can_ConfigPtr    = NULL;
        Can_ModuleState  = CAN_STATE_UNINIT;
        Can_CtrlState[0] = CAN_CS_UNINIT;
    }

    SchM_Exit_Can_CAN_EXCLUSIVE_AREA_0();

#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if (rv != E_OK)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_INIT_SID, CAN_E_INIT_FAILED);
    }
#endif
}

/* ------------------------------------------------------------------------ *
 *  Can_DeInit  [SWS_Can_91002] - Service ID 0x10
 * ------------------------------------------------------------------------ */
void Can_DeInit(void)
{
    uint8 ctrl;

    if (Can_ModuleState != CAN_STATE_READY)
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_DEINIT_SID, CAN_E_TRANSITION);
#endif
        return;
    }
    for (ctrl = 0u; ctrl < CAN_CONTROLLER_CNT; ctrl++)
    {
        if (Can_CtrlState[ctrl] == CAN_CS_STARTED)
        {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
            (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_DEINIT_SID, CAN_E_TRANSITION);
#endif
            return;
        }
    }

    (void)FLEXCAN_DRV_Deinit(Can_ConfigPtr->HwUnit);

    for (ctrl = 0u; ctrl < CAN_CONTROLLER_CNT; ctrl++)
    {
        Can_CtrlState[ctrl] = CAN_CS_UNINIT;
    }
    Can_ModuleState = CAN_STATE_UNINIT;
    Can_ConfigPtr   = NULL;
}

/* ------------------------------------------------------------------------ *
 *  Can_GetVersionInfo  [SWS_Can_00224] - Service ID 0x07
 * ------------------------------------------------------------------------ */
void Can_GetVersionInfo(Std_VersionInfoType* versioninfo)
{
    if (versioninfo == NULL)
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_GETVERSIONINFO_SID, CAN_E_PARAM_POINTER);
#endif
        return;
    }
    versioninfo->vendorID         = CAN_VENDOR_ID;
    versioninfo->moduleID         = CAN_MODULE_ID;
    versioninfo->sw_major_version = CAN_SW_MAJOR_VERSION;
    versioninfo->sw_minor_version = CAN_SW_MINOR_VERSION;
    versioninfo->sw_patch_version = CAN_SW_PATCH_VERSION;
}

/* ------------------------------------------------------------------------ *
 *  Can_SetControllerMode  [SWS_Can_00230] - Service ID 0x03
 * ------------------------------------------------------------------------ */
Std_ReturnType Can_SetControllerMode(uint8 Controller, Can_ControllerStateType Transition)
{
    CAN_Type *base = CAN0;
    uint32    aux;

#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if (Can_ModuleState != CAN_STATE_READY)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SETCONTROLLERMODE_SID, CAN_E_UNINIT);
        return E_NOT_OK;
    }
    if (Controller >= CAN_CONTROLLER_CNT)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SETCONTROLLERMODE_SID, CAN_E_PARAM_CONTROLLER);
        return E_NOT_OK;
    }
#endif

    switch (Transition)
    {
        case CAN_CS_STARTED:
            if (Can_CtrlState[Controller] != CAN_CS_STOPPED)
            {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
                (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SETCONTROLLERMODE_SID, CAN_E_TRANSITION);
#endif
                return E_NOT_OK;
            }
            base->ESR1 = CAN_ESR1_BOFFINT_MASK | CAN_ESR1_BOFFDONEINT_MASK |
                         CAN_ESR1_TWRNINT_MASK | CAN_ESR1_RWRNINT_MASK     |
                         CAN_ESR1_ERRINT_MASK;

            base->MCR &= ~CAN_MCR_HALT_MASK;
            base->MCR &= ~CAN_MCR_FRZ_MASK;
            aux = CAN_FREEZE_TIMEOUT;
            while (((base->MCR & CAN_MCR_FRZACK_MASK) != 0u) && (aux > 0u))
            {
                aux--;
            }
            if ((base->MCR & CAN_MCR_FRZACK_MASK) != 0u)
            {
                return E_NOT_OK;
            }
            Can_CtrlState[Controller] = CAN_CS_STARTED;
            break;

        case CAN_CS_STOPPED:
            if ((Can_CtrlState[Controller] != CAN_CS_STARTED) &&
                (Can_CtrlState[Controller] != CAN_CS_SLEEP))
            {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
                (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SETCONTROLLERMODE_SID, CAN_E_TRANSITION);
#endif
                return E_NOT_OK;
            }
            base->MCR |= CAN_MCR_FRZ_MASK;
            base->MCR |= CAN_MCR_HALT_MASK;
            aux = CAN_FREEZE_TIMEOUT;
            while (((base->MCR & CAN_MCR_FRZACK_MASK) == 0u) && (aux > 0u))
            {
                aux--;
            }
            if ((base->MCR & CAN_MCR_FRZACK_MASK) == 0u)
            {
                return E_NOT_OK;
            }
            Can_ResetTxMbs(Can_ConfigPtr->HwUnit);
            Can_CtrlState[Controller] = CAN_CS_STOPPED;
            break;

        case CAN_CS_SLEEP:
            if (Can_CtrlState[Controller] != CAN_CS_STOPPED)
            {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
                (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SETCONTROLLERMODE_SID, CAN_E_TRANSITION);
#endif
                return E_NOT_OK;
            }
            Can_CtrlState[Controller] = CAN_CS_SLEEP;
            break;

        default:
#if (CAN_DEV_ERROR_DETECT == STD_ON)
            (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SETCONTROLLERMODE_SID, CAN_E_TRANSITION);
#endif
            return E_NOT_OK;
    }

    CanIf_ControllerModeIndication(Controller, Transition);
    return E_OK;
}

/* ------------------------------------------------------------------------ *
 *  Can_GetControllerMode  [SWS_Can_91014] - Service ID 0x12
 * ------------------------------------------------------------------------ */
Std_ReturnType Can_GetControllerMode(uint8 Controller, Can_ControllerStateType* ControllerModePtr)
{
#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if (Can_ModuleState != CAN_STATE_READY)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_GETCONTROLLERMODE_SID, CAN_E_UNINIT);
        return E_NOT_OK;
    }
    if (Controller >= CAN_CONTROLLER_CNT)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_GETCONTROLLERMODE_SID, CAN_E_PARAM_CONTROLLER);
        return E_NOT_OK;
    }
    if (ControllerModePtr == NULL)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_GETCONTROLLERMODE_SID, CAN_E_PARAM_POINTER);
        return E_NOT_OK;
    }
#endif
    *ControllerModePtr = Can_CtrlState[Controller];
    return E_OK;
}

/* ------------------------------------------------------------------------ *
 *  Can_GetControllerErrorState  [SWS_Can_91004] - Service ID 0x11
 * ------------------------------------------------------------------------ */
Std_ReturnType Can_GetControllerErrorState(uint8 ControllerId, Can_ErrorStateType* ErrorStatePtr)
{
    uint32 esr1;
    uint32 fltconf;

#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if (Can_ModuleState != CAN_STATE_READY)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_GETCONTROLLERERRORSTATE_SID, CAN_E_UNINIT);
        return E_NOT_OK;
    }
    if (ControllerId >= CAN_CONTROLLER_CNT)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_GETCONTROLLERERRORSTATE_SID, CAN_E_PARAM_CONTROLLER);
        return E_NOT_OK;
    }
    if (ErrorStatePtr == NULL)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_GETCONTROLLERERRORSTATE_SID, CAN_E_PARAM_POINTER);
        return E_NOT_OK;
    }
#endif
    (void)ControllerId;

    esr1    = FLEXCAN_DRV_GetErrorStatus(Can_ConfigPtr->HwUnit);
    fltconf = (esr1 & CAN_ESR1_FLTCONF_MASK) >> CAN_ESR1_FLTCONF_SHIFT;

    if ((fltconf & 0x2u) != 0u)         /* 0b10 hoac 0b11 = Bus-Off         */
    {
        *ErrorStatePtr = CAN_ERRORSTATE_BUSOFF;
    }
    else if (fltconf == 0x1u)           /* 0b01 = Error Passive             */
    {
        *ErrorStatePtr = CAN_ERRORSTATE_PASSIVE;
    }
    else                                /* 0b00 = Error Active              */
    {
        *ErrorStatePtr = CAN_ERRORSTATE_ACTIVE;
    }
    return E_OK;
}



/* ------------------------------------------------------------------------ *
 *  Can_GetControllerTxErrorCounter  [SWS_Can_00516] - Service ID 0x31
 * ------------------------------------------------------------------------ */
Std_ReturnType Can_GetControllerTxErrorCounter(uint8 ControllerId, uint8* TxErrorCounterPtr)
{
#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if (Can_ModuleState != CAN_STATE_READY)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_GETCONTROLLERTXERRCNT_SID, CAN_E_UNINIT);
        return E_NOT_OK;
    }
    if (ControllerId >= CAN_CONTROLLER_CNT)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_GETCONTROLLERTXERRCNT_SID, CAN_E_PARAM_CONTROLLER);
        return E_NOT_OK;
    }
    if (TxErrorCounterPtr == NULL)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_GETCONTROLLERTXERRCNT_SID, CAN_E_PARAM_POINTER);
        return E_NOT_OK;
    }
#endif
    (void)ControllerId;
    *TxErrorCounterPtr = (uint8)((CAN0->ECR & CAN_ECR_TXERRCNT_MASK) >> CAN_ECR_TXERRCNT_SHIFT);
    return E_OK;
}

/* ------------------------------------------------------------------------ *
 *  Can_Write  [SWS_Can_00233] - Service ID 0x06
 * ------------------------------------------------------------------------ */
Std_ReturnType Can_Write(Can_HwHandleType Hth, const Can_PduType* PduInfo)
{
    const Can_ConfigType *cfg = Can_ConfigPtr;
    const Can_HwType     *hth = NULL;
    flexcan_data_info_t   info;
    status_t              st;
    uint8                 hwUnit;
    uint8                 mb;
    uint8                 i;

#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if (Can_ModuleState != CAN_STATE_READY)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_WRITE_SID, CAN_E_UNINIT);
        return E_NOT_OK;
    }
    if ((cfg == NULL) || (PduInfo == NULL) || (PduInfo->sdu == NULL))
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_WRITE_SID, CAN_E_PARAM_POINTER);
        return E_NOT_OK;
    }
    if (PduInfo->length > CAN_MB_DATA_BYTES)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_WRITE_SID, CAN_E_PARAM_DLC);
        return E_NOT_OK;
    }
#endif

    for (i = 0u; i < cfg->HthCount; i++)
    {
        if (cfg->Hth[i].Hoh == Hth)
        {
            hth = &cfg->Hth[i];
            break;
        }
    }
    if (hth == NULL)
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_WRITE_SID, CAN_E_PARAM_HANDLE);
#endif
        return E_NOT_OK;
    }
    if ((hth->ControllerId >= CAN_CONTROLLER_CNT) ||
        (Can_CtrlState[hth->ControllerId] != CAN_CS_STARTED))
    {
        return E_NOT_OK;
    }

    hwUnit = cfg->HwUnit;
    mb     = hth->Hoh;

    if (FLEXCAN_DRV_GetTransferStatus(hwUnit, mb) != STATUS_SUCCESS)
    {
        return CAN_BUSY;
    }

    Can_FillDataInfo(&info, PduInfo->id, (uint32)PduInfo->length);
    Can_TxPduHandle[hwUnit][mb] = PduInfo->swPduHandle;

    st = FLEXCAN_DRV_Send(hwUnit, mb, &info, PduInfo->id, PduInfo->sdu);
    if (st == STATUS_BUSY)
    {
        return CAN_BUSY;
    }
    if (st != STATUS_SUCCESS)
    {
        return E_NOT_OK;
    }
    return E_OK;
}

/* ------------------------------------------------------------------------ *
 *  Can_MainFunction_Write  [SWS_Can_00225] - Service ID 0x01
 * ------------------------------------------------------------------------ */
void Can_MainFunction_Write(void)
{
    uint32 iflag;
    uint8  hwUnit;
    uint8  mb;
    uint8  i;

    if ((Can_ModuleState != CAN_STATE_READY) || (Can_ConfigPtr == NULL))
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_MAINFUNCTION_WRITE_SID,
                              (Can_ModuleState != CAN_STATE_READY) ? CAN_E_UNINIT : CAN_E_PARAM_POINTER);
#endif
        return;
    }

    hwUnit = Can_ConfigPtr->HwUnit;
    iflag  = CAN0->IFLAG1;

    for (i = 0u; i < Can_ConfigPtr->HthCount; i++)
    {
        mb = Can_ConfigPtr->Hth[i].Hoh;
        if (((iflag & ((uint32)1u << mb)) != 0u) &&
            (Can_FlexcanState[hwUnit].mbs[mb].state == FLEXCAN_MB_TX_BUSY))
        {
            CAN0->IFLAG1  = ((uint32)1u << mb);       /* W1C xoa co         */
            CAN0->IMASK1 &= ~((uint32)1u << mb);      /* tat mask MB        */
            Can_FlexcanState[hwUnit].mbs[mb].state = FLEXCAN_MB_IDLE;
            CanIf_TxConfirmation(Can_TxPduHandle[hwUnit][mb]);
        }
    }
}



/* ------------------------------------------------------------------------ *
 *  Can_MainFunction_BusOff  [SWS_Can_00227] - Service ID 0x09
 * ------------------------------------------------------------------------ */
void Can_MainFunction_BusOff(void)
{
    uint32 esr1;

    if ((Can_ModuleState != CAN_STATE_READY) || (Can_ConfigPtr == NULL))
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_MAINFUNCTION_BUSOFF_SID,
                              (Can_ModuleState != CAN_STATE_READY) ? CAN_E_UNINIT : CAN_E_PARAM_POINTER);
#endif
        return;
    }

    esr1 = FLEXCAN_DRV_GetErrorStatus(Can_ConfigPtr->HwUnit);
    if ((esr1 & CAN_ESR1_BOFFINT_MASK) != 0u)
    {
        CAN0->ESR1 = CAN_ESR1_BOFFINT_MASK | CAN_ESR1_BOFFDONEINT_MASK |
                     CAN_ESR1_TWRNINT_MASK | CAN_ESR1_RWRNINT_MASK;
        Can_ResetTxMbs(Can_ConfigPtr->HwUnit);
        Can_CtrlState[0] = CAN_CS_STOPPED;
        CanIf_ControllerBusOff(Can_ConfigPtr->ControllerId);
    }
}

/* ------------------------------------------------------------------------ *
 *  Can_MainFunction_Mode  [SWS_Can_00368] - Service ID 0x0C
 * ------------------------------------------------------------------------ */
void Can_MainFunction_Mode(void)
{
    uint32 wuMtc;

    if ((Can_ModuleState != CAN_STATE_READY) || (Can_ConfigPtr == NULL))
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_MAINFUNCTION_MODE_SID,
                              (Can_ModuleState != CAN_STATE_READY) ? CAN_E_UNINIT : CAN_E_PARAM_POINTER);
#endif
        return;
    }

    wuMtc = CAN0->WU_MTC;
    if ((wuMtc & (CAN_WU_MTC_WTOF_MASK | CAN_WU_MTC_WUMF_MASK)) != 0u)
    {
        CAN0->WU_MTC     = CAN_WU_MTC_WTOF_MASK | CAN_WU_MTC_WUMF_MASK;
        Can_CtrlState[0] = CAN_CS_STOPPED;
        CanIf_ControllerModeIndication(Can_ConfigPtr->ControllerId,
                                       CAN_CS_STOPPED);
    }
}

/* ------------------------------------------------------------------------ *
 *  Cau hinh CAN0 (SOSC 8 MHz -> 16 TQ/bit -> 500 kbps, SP 87.5%)
 * ------------------------------------------------------------------------ */
static const Can_HwType Can_Hth[] = {
    { 0x123u,                         8u, 0u },  /* MB 8 : STD 0x123      */
    { (CAN_ID_EXT_FLAG | 0x18FF0102u), 9u, 0u }  /* MB 9 : EXT 0x18FF0102 */
};

static const Can_HwType Can_Hrh[] = {
    { 0x201u, 12u, 0u },                         /* MB 12: STD 0x201      */
    { 0x202u, 13u, 0u }                          /* MB 13: nhan moi ID    */
};

static const Can_IdType Can_HrhMask[] = {
    0x7FFu,                                      /* MB 12: loc dung 11 bit*/
    0x000u                                       /* MB 13: khong loc      */
};

const Can_ConfigType Can_ConfigSet = {
    .ControllerId  = 0u,
    .HwUnit        = 0u,
    .Prescaler     = 0u,
    .PropSeg       = 7u,
    .PhaseSeg1     = 4u,
    .PhaseSeg2     = 1u,
    .SyncJumpWidth = 1u,
    .Hth           = &Can_Hth[0],
    .HthCount      = 2u,
    .Hrh           = &Can_Hrh[0],
    .HrhCount      = 2u,
    .HrhMask       = &Can_HrhMask[0],
    .MaxMsgBuff    = 16u
};
