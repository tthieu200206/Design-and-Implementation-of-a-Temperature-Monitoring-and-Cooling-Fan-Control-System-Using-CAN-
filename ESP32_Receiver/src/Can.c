/*
 * Can.c
 * AUTOSAR CP Release 4.4.0 CAN Driver Implementation for ESP32 (TWAI)
 * Merged: Nghia (Init & Mode Management) + Trung (Rx & Error Handling)
 */

#include "Can.h"
#include "SchM_Can.h"
#include "CanIf_Can.h"
#include "Det.h"

#define CAN_STATE_UNINIT    (0x00u)
#define CAN_STATE_READY     (0x01u)

/* --- Internal Driver State ---------------------------------------------- */
static uint8                   Can_ModuleState = CAN_STATE_UNINIT;
static const Can_ConfigType*   Can_ConfigPtr   = NULL;
static Can_ControllerStateType Can_TargetState = CAN_CS_UNINIT;

/* --- Shared State ------------------------------------------------------- */
Can_ControllerStateType Can_CurrentState = CAN_CS_UNINIT;
uint8                   Can_ActiveCtrlId = 0u;
bool                    Can_ModePending  = false;
uint32                  Can_LastRxMissed = 0u;

/* --- Internal Helper: Install TWAI driver from Can_ConfigType ----------- */
static Std_ReturnType Can_Prv_InstallTwai(const Can_ConfigType* Config)
{
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)Config->TxPin,
        (gpio_num_t)Config->RxPin,
        Config->OperatingMode
    );
    g_config.tx_queue_len   = Config->TxQueueLen;
    g_config.rx_queue_len   = Config->RxQueueLen;
    g_config.alerts_enabled = TWAI_ALERT_NONE;

    if (twai_driver_install(&g_config, &Config->TimingConfig, &Config->FilterConfig) != ESP_OK)
    {
        return E_NOT_OK;
    }
    return E_OK;
}

/* =========================================================================
 * 1. Can_Init()  [SWS_Can_00223]  Service ID: 0x00  (ESP32 TWAI Hardware)
 * ========================================================================= */
void Can_Init(const Can_ConfigType* Config)
{
#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if (Config == NULL)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_INIT, CAN_E_PARAM_POINTER);
        return;
    }
    if (Can_ModuleState != CAN_STATE_UNINIT) /* [SWS_Can_00174] */
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_INIT, CAN_E_TRANSITION);
        return;
    }
    if (Can_CurrentState != CAN_CS_UNINIT)   /* [SWS_Can_00408] */
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_INIT, CAN_E_TRANSITION);
        return;
    }
    if (Config->ControllerId >= CAN_CONTROLLER_CNT)
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_INIT, CAN_E_PARAM_CONTROLLER);
        return;
    }
    if ((Config->TxPin < 0) || (Config->RxPin < 0) ||
        (Config->TxPin == Config->RxPin) || (Config->RxQueueLen == 0u))
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_INIT, CAN_E_INIT_FAILED);
        return;
    }
#endif

    /* [SWS_Can_00245], [SWS_Can_00259]: Install TWAI driver -> TWAI_STATE_STOPPED */
    if (Can_Prv_InstallTwai(Config) != E_OK)
    {
        Can_ConfigPtr    = NULL;
        Can_ModuleState  = CAN_STATE_UNINIT;
        Can_CurrentState = CAN_CS_UNINIT;
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_INIT, CAN_E_INIT_FAILED);
        return;
    }

    /* [SWS_Can_00250], [SWS_Can_00246], [SWS_Can_00259] */
    Can_ConfigPtr    = Config;
    Can_ActiveCtrlId = Config->ControllerId;
    Can_TargetState  = CAN_CS_STOPPED;
    Can_ModePending  = false;
    Can_LastRxMissed = 0u;
    Can_CurrentState = CAN_CS_STOPPED;
    Can_ModuleState  = CAN_STATE_READY;
}

/* =========================================================================
 * 2. Can_GetVersionInfo()  [SWS_Can_00224]  Service ID: 0x07
 * ========================================================================= */
void Can_GetVersionInfo(Std_VersionInfoType* versioninfo)
{
#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if (versioninfo == NULL) /* [SWS_Can_00177] */
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_GET_VERSION_INFO, CAN_E_PARAM_POINTER);
        return;
    }
#endif

    versioninfo->vendorID         = CAN_VENDOR_ID;
    versioninfo->moduleID         = CAN_MODULE_ID;
    versioninfo->sw_major_version = CAN_SW_MAJOR_VERSION;
    versioninfo->sw_minor_version = CAN_SW_MINOR_VERSION;
    versioninfo->sw_patch_version = CAN_SW_PATCH_VERSION;
}

/* =========================================================================
 * 3. Can_SetControllerMode()  [SWS_Can_00230]  Service ID: 0x03 (ESP32 TWAI)
 * ========================================================================= */
Std_ReturnType Can_SetControllerMode(uint8 Controller, Can_ControllerStateType Transition)
{
    twai_status_info_t status_info;
    uint32             poll_cnt;

#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if ((Can_ModuleState != CAN_STATE_READY) || (Can_CurrentState == CAN_CS_UNINIT)) /* [SWS_Can_00198] */
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_SET_CONTROLLER_MODE, CAN_E_UNINIT);
        return E_NOT_OK;
    }
    if ((Controller >= CAN_CONTROLLER_CNT) || (Controller != Can_ActiveCtrlId)) /* [SWS_Can_00199] */
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_SET_CONTROLLER_MODE, CAN_E_PARAM_CONTROLLER);
        return E_NOT_OK;
    }
#endif

    switch (Transition)
    {
        case CAN_CS_STARTED:
            /* [SWS_Can_00409]: Only STOPPED -> STARTED is valid */
            if (Can_CurrentState != CAN_CS_STOPPED)
            {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
                (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_SET_CONTROLLER_MODE, CAN_E_TRANSITION);
#endif
                return E_NOT_OK;
            }

            if (twai_get_status_info(&status_info) != ESP_OK)
            {
                return E_NOT_OK;
            }

            /* [SWS_Can_00384]: Re-initialize TWAI if recovering from Bus-Off */
            if (status_info.state == TWAI_STATE_BUS_OFF)
            {
                (void)twai_driver_uninstall();
                if ((Can_ConfigPtr == NULL) || (Can_Prv_InstallTwai(Can_ConfigPtr) != E_OK))
                {
                    return E_NOT_OK;
                }
            }

            /* [SWS_Can_00261]: Start TWAI controller to participate on bus */
            if (status_info.state != TWAI_STATE_RUNNING)
            {
                if (twai_start() != ESP_OK)
                {
                    return E_NOT_OK;
                }
            }

            Can_TargetState = CAN_CS_STARTED;
            Can_ModePending = true;

            /* [SWS_Can_00262], [SWS_Can_00398]: Bounded wait for TWAI_STATE_RUNNING */
            for (poll_cnt = 0u; poll_cnt < CAN_MODE_POLL_MAX_ITER; poll_cnt++)
            {
                if ((twai_get_status_info(&status_info) == ESP_OK) &&
                    (status_info.state == TWAI_STATE_RUNNING))
                {
                    Can_CurrentState = CAN_CS_STARTED;
                    Can_ModePending  = false;
                    CanIf_ControllerModeIndication(Controller, CAN_CS_STARTED);
                    return E_OK;
                }
            }
            /* [SWS_Can_00372]: Timeout elapsed -> Can_MainFunction_Mode() polls */
            return E_OK;

        case CAN_CS_STOPPED:
            if (Can_CurrentState == CAN_CS_STARTED)
            {
                if (twai_get_status_info(&status_info) != ESP_OK)
                {
                    return E_NOT_OK;
                }

                /* [SWS_Can_00263]: Stop participating on network */
                if (status_info.state == TWAI_STATE_RUNNING)
                {
                    if (twai_stop() != ESP_OK)
                    {
                        return E_NOT_OK;
                    }
                }

                /* [SWS_Can_00282]: Cancel pending messages */
                (void)twai_clear_transmit_queue();
                (void)twai_clear_receive_queue();

                Can_TargetState = CAN_CS_STOPPED;
                Can_ModePending = true;

                /* [SWS_Can_00264], [SWS_Can_00268]: Bounded wait for TWAI_STATE_STOPPED */
                for (poll_cnt = 0u; poll_cnt < CAN_MODE_POLL_MAX_ITER; poll_cnt++)
                {
                    if ((twai_get_status_info(&status_info) == ESP_OK) &&
                        ((status_info.state == TWAI_STATE_STOPPED) ||
                         (status_info.state == TWAI_STATE_BUS_OFF)))
                    {
                        Can_CurrentState = CAN_CS_STOPPED;
                        Can_ModePending  = false;
                        CanIf_ControllerModeIndication(Controller, CAN_CS_STOPPED);
                        return E_OK;
                    }
                }
                /* [SWS_Can_00372]: Can_MainFunction_Mode() continues polling */
                return E_OK;
            }
            else
            {
                /* [SWS_Can_00267]: SLEEP -> STOPPED or STOPPED -> STOPPED (HW already stopped) */
                Can_CurrentState = CAN_CS_STOPPED;
                Can_TargetState  = CAN_CS_STOPPED;
                Can_ModePending  = false;
                CanIf_ControllerModeIndication(Controller, CAN_CS_STOPPED);
                return E_OK;
            }

        case CAN_CS_SLEEP:
            /* [SWS_Can_00411]: Only STOPPED or SLEEP may transition to SLEEP */
            if ((Can_CurrentState != CAN_CS_STOPPED) && (Can_CurrentState != CAN_CS_SLEEP))
            {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
                (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_SET_CONTROLLER_MODE, CAN_E_TRANSITION);
#endif
                return E_NOT_OK;
            }

            /* [SWS_Can_00258], [SWS_Can_00290], [SWS_Can_00404]: Logical SLEEP */
            Can_CurrentState = CAN_CS_SLEEP;
            Can_TargetState  = CAN_CS_SLEEP;
            Can_ModePending  = false;
            CanIf_ControllerModeIndication(Controller, CAN_CS_SLEEP);
            return E_OK;

        default:
#if (CAN_DEV_ERROR_DETECT == STD_ON)
            (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_SET_CONTROLLER_MODE, CAN_E_TRANSITION); /* [SWS_Can_00200] */
#endif
            return E_NOT_OK;
    }
}

/* =========================================================================
 * 4. Can_GetControllerMode()  [SWS_Can_91014]  Service ID: 0x12
 * ========================================================================= */
Std_ReturnType Can_GetControllerMode(uint8 Controller, Can_ControllerStateType* ControllerModePtr)
{
#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if ((Can_ModuleState != CAN_STATE_READY) || (Can_CurrentState == CAN_CS_UNINIT)) /* [SWS_Can_91016] */
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_GET_CONTROLLER_MODE, CAN_E_UNINIT);
        return E_NOT_OK;
    }
    if ((Controller >= CAN_CONTROLLER_CNT) || (Controller != Can_ActiveCtrlId)) /* [SWS_Can_91017] */
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_GET_CONTROLLER_MODE, CAN_E_PARAM_CONTROLLER);
        return E_NOT_OK;
    }
    if (ControllerModePtr == NULL) /* [SWS_Can_91018] */
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_GET_CONTROLLER_MODE, CAN_E_PARAM_POINTER);
        return E_NOT_OK;
    }
#endif

    *ControllerModePtr = Can_CurrentState; /* [SWS_Can_91015] */
    return E_OK;
}

/* =========================================================================
 * 5. Can_MainFunction_Mode()  [SWS_Can_00368]  Service ID: 0x0C (ESP32 TWAI)
 * ========================================================================= */
void Can_MainFunction_Mode(void)
{
    twai_status_info_t status_info;

    if ((Can_ModuleState != CAN_STATE_READY) || (Can_CurrentState == CAN_CS_UNINIT))
    {
        return;
    }

    if (!Can_ModePending)
    {
        return;
    }

    if (twai_get_status_info(&status_info) != ESP_OK)
    {
        return;
    }

    /* [SWS_Can_00369], [SWS_Can_00370], [SWS_Can_00373] */
    if ((Can_TargetState == CAN_CS_STARTED) && (status_info.state == TWAI_STATE_RUNNING))
    {
        Can_CurrentState = CAN_CS_STARTED;
        Can_ModePending  = false;
        CanIf_ControllerModeIndication(Can_ActiveCtrlId, CAN_CS_STARTED);
    }
    else if ((Can_TargetState == CAN_CS_STOPPED) &&
             ((status_info.state == TWAI_STATE_STOPPED) ||
              (status_info.state == TWAI_STATE_BUS_OFF)))
    {
        Can_CurrentState = CAN_CS_STOPPED;
        Can_ModePending  = false;
        CanIf_ControllerModeIndication(Can_ActiveCtrlId, CAN_CS_STOPPED);
    }
    else if ((Can_TargetState == CAN_CS_SLEEP) && (status_info.state == TWAI_STATE_STOPPED))
    {
        Can_CurrentState = CAN_CS_SLEEP;
        Can_ModePending  = false;
        CanIf_ControllerModeIndication(Can_ActiveCtrlId, CAN_CS_SLEEP);
    }
}

/* =========================================================================
 * 6. Can_DeInit()  [SWS_Can_91002]  Service ID: 0x10  (ESP32 TWAI Hardware)
 * ========================================================================= */
void Can_DeInit(void)
{
    twai_status_info_t status_info;

#if (CAN_DEV_ERROR_DETECT == STD_ON)
    if ((Can_ModuleState != CAN_STATE_READY) || (Can_CurrentState == CAN_CS_UNINIT)) /* [SWS_Can_91011] */
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_DEINIT, CAN_E_TRANSITION);
        return;
    }
    if (Can_CurrentState == CAN_CS_STARTED) /* [SWS_Can_91012] */
    {
        (void)Det_ReportError(CAN_MODULE_ID, 0u, CAN_SID_DEINIT, CAN_E_TRANSITION);
        return;
    }
#endif

    /* [SWS_Can_91009]: Change module state to UNINIT before de-initializing HW */
    Can_ModuleState  = CAN_STATE_UNINIT;
    Can_CurrentState = CAN_CS_UNINIT; /* [SWS_Can_91010] */
    Can_TargetState  = CAN_CS_UNINIT;
    Can_ModePending  = false;
    Can_LastRxMissed = 0u;
    Can_ConfigPtr    = NULL;

    /* Ensure TWAI is stopped before uninstalling */
    if ((twai_get_status_info(&status_info) == ESP_OK) &&
        (status_info.state == TWAI_STATE_RUNNING))
    {
        (void)twai_stop();
    }
    (void)twai_driver_uninstall();
}

/* =========================================================================
 * 7. Can_MainFunction_Read()  [SWS_Can_00226], [SWS_Can_00108]
 * ========================================================================= */
void Can_MainFunction_Read(void)
{
    if (Can_CurrentState != CAN_CS_STARTED)
    {
        return;
    }

    /* [SWS_Can_00395]: Kiểm tra tràn/mất gói trong RX FIFO */
    twai_status_info_t status_info;
    if (twai_get_status_info(&status_info) == ESP_OK)
    {
        if (status_info.rx_missed_count > Can_LastRxMissed)
        {
            Can_LastRxMissed = status_info.rx_missed_count;
            (void)Det_ReportRuntimeError(CAN_MODULE_ID, 0U, CAN_SID_MAIN_FUNCTION_READ, CAN_E_DATALOST);
        }
    }

    twai_message_t rx_msg;
    while (twai_receive(&rx_msg, 0) == ESP_OK)
    {
        /* [SWS_Can_00236]: Bỏ qua Remote Transmission Request (RTR) */
        if (rx_msg.rtr != 0U)
        {
            continue;
        }

        Can_HwType  mailbox;
        PduInfoType pdu_info;

        /* [SWS_Can_00423]: Gán bit 31 = 1 nếu là Extended CAN ID */
        mailbox.CanId        = (rx_msg.extd != 0U) ? (rx_msg.identifier | 0x80000000UL) : rx_msg.identifier;
        mailbox.Hoh          = 0U;
        mailbox.ControllerId = Can_ActiveCtrlId;

        pdu_info.SduDataPtr  = rx_msg.data;
        pdu_info.MetaDataPtr = NULL;
        pdu_info.SduLength   = rx_msg.data_length_code;

        /* [SWS_Can_00279]: Chuyển PDU lên tầng CanIf */
        CanIf_RxIndication(&mailbox, &pdu_info);
    }
}

/* =========================================================================
 * 8. Can_MainFunction_BusOff()  [SWS_Can_00227], [SWS_Can_00109]
 * ========================================================================= */
void Can_MainFunction_BusOff(void)
{
    if (Can_CurrentState == CAN_CS_UNINIT)
    {
        return;
    }

    twai_status_info_t status_info;
    if (twai_get_status_info(&status_info) == ESP_OK)
    {
        if (status_info.state == TWAI_STATE_BUS_OFF)
        {
            if (Can_CurrentState != CAN_CS_STOPPED)
            {
                /* [SWS_Can_00272]: Chuyển sang STOPPED và báo lên CanIf */
                Can_CurrentState = CAN_CS_STOPPED;
                Can_ModePending  = false;
                CanIf_ControllerBusOff(Can_ActiveCtrlId);
            }
        }
    }
}

/* =========================================================================
 * 9. Can_GetControllerErrorState()  [SWS_Can_91004] .. [SWS_Can_91008]
 * ========================================================================= */
Std_ReturnType Can_GetControllerErrorState(uint8_t ControllerId, Can_ErrorStateType* ErrorStatePtr)
{
    if (Can_CurrentState == CAN_CS_UNINIT)
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0U, CAN_SID_GET_ERROR_STATE, CAN_E_UNINIT);
#endif
        return E_NOT_OK;
    }
    if (ControllerId != Can_ActiveCtrlId)
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0U, CAN_SID_GET_ERROR_STATE, CAN_E_PARAM_CONTROLLER);
#endif
        return E_NOT_OK;
    }
    if (ErrorStatePtr == NULL)
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0U, CAN_SID_GET_ERROR_STATE, CAN_E_PARAM_POINTER);
#endif
        return E_NOT_OK;
    }

    twai_status_info_t status_info;
    if (twai_get_status_info(&status_info) != ESP_OK)
    {
        return E_NOT_OK;
    }

    if (status_info.state == TWAI_STATE_BUS_OFF)
    {
        *ErrorStatePtr = CAN_ERRORSTATE_BUSOFF;
    }
    else if ((status_info.tx_error_counter >= 128U) || (status_info.rx_error_counter >= 128U))
    {
        *ErrorStatePtr = CAN_ERRORSTATE_PASSIVE;
    }
    else
    {
        *ErrorStatePtr = CAN_ERRORSTATE_ACTIVE;
    }
    return E_OK;
}

/* =========================================================================
 * 10. Can_GetControllerRxErrorCounter()  [SWS_Can_00511] .. [SWS_Can_00515]
 * ========================================================================= */
Std_ReturnType Can_GetControllerRxErrorCounter(uint8_t ControllerId, uint8_t* RxErrorCounterPtr)
{
    if (Can_CurrentState == CAN_CS_UNINIT)
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0U, CAN_SID_GET_RX_ERR_COUNTER, CAN_E_UNINIT);
#endif
        return E_NOT_OK;
    }
    if (ControllerId != Can_ActiveCtrlId)
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0U, CAN_SID_GET_RX_ERR_COUNTER, CAN_E_PARAM_CONTROLLER);
#endif
        return E_NOT_OK;
    }
    if (RxErrorCounterPtr == NULL)
    {
#if (CAN_DEV_ERROR_DETECT == STD_ON)
        (void)Det_ReportError(CAN_MODULE_ID, 0U, CAN_SID_GET_RX_ERR_COUNTER, CAN_E_PARAM_POINTER);
#endif
        return E_NOT_OK;
    }

    twai_status_info_t status_info;
    if (twai_get_status_info(&status_info) != ESP_OK)
    {
        return E_NOT_OK;
    }

    *RxErrorCounterPtr = (uint8_t)(status_info.rx_error_counter & 0xFFU);
    return E_OK;
}

/* --- Default ESP32 Configuration Set (GPIO21 TX, GPIO22 RX, 500 kbps) --- */
const Can_ConfigType Can_ConfigSet = {
    .ControllerId  = 0u,
    .TxPin         = GPIO_NUM_21,
    .RxPin         = GPIO_NUM_22,
    .OperatingMode = TWAI_MODE_NORMAL,
    .BaudrateKbps  = 500u,
    .TimingConfig  = TWAI_TIMING_CONFIG_500KBITS(),
    .FilterConfig  = TWAI_FILTER_CONFIG_ACCEPT_ALL(),
    .TxQueueLen    = 5u,
    .RxQueueLen    = 16u
};