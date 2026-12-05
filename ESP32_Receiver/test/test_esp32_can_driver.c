/*
 * test_esp32_can_driver.c
 * Unit & Integration Tests for Nghia's 9 ESP32 AUTOSAR Functions
 * combined with Trung's 5 ESP32_Receiver Functions!
 */
#include <stdio.h>
#include <assert.h>
#include <string.h>

#include "Can.h"
#include "CanIf.h"
#include "SchM_Can.h"
#include "Det.h"

/* --- Include Trung's 5 ESP32_Receiver files directly to verify integration --- */

/* --- DET Inspection Symbols from Det.c ---------------------------------- */
extern uint16 Det_LastModuleId;
extern uint8  Det_LastApiId;
extern uint8  Det_LastErrorId;
extern uint32 Det_ErrorCount;
extern uint16 Det_LastRtModuleId;
extern uint8  Det_LastRtApiId;
extern uint8  Det_LastRtErrorId;
extern uint32 Det_RuntimeErrCount;

static void reset_det(void)
{
    Det_LastModuleId    = 0u;
    Det_LastApiId       = 0u;
    Det_LastErrorId     = 0u;
    Det_ErrorCount      = 0u;
    Det_LastRtModuleId  = 0u;
    Det_LastRtApiId     = 0u;
    Det_LastRtErrorId   = 0u;
    Det_RuntimeErrCount = 0u;
}

/* --- Upper-Layer Callback Capture for CanIf_RxIndication ---------------- */
static uint32    s_user_rx_calls = 0u;
static PduIdType s_last_rx_pdu   = 0xFFFFu;
static uint8     s_last_rx_len   = 0u;
static uint8     s_last_rx_data[8];

void User_CanRxIndication(PduIdType RxPduId, const PduInfoType* PduInfoPtr)
{
    s_user_rx_calls++;
    s_last_rx_pdu = RxPduId;
    s_last_rx_len = PduInfoPtr->SduLength;
    memcpy(s_last_rx_data, PduInfoPtr->SduDataPtr, s_last_rx_len);
}

static void test_version_info(void)
{
    Std_VersionInfoType ver;
    reset_det();

    /* NULL pointer -> CAN_E_PARAM_POINTER */
    Can_GetVersionInfo(NULL);
    assert(Det_ErrorCount == 1u);
    assert(Det_LastApiId == CAN_SID_GET_VERSION_INFO);
    assert(Det_LastErrorId == CAN_E_PARAM_POINTER);

    /* Valid pointer (callable even before Can_Init) */
    Can_GetVersionInfo(&ver);
    assert(ver.moduleID == CAN_MODULE_ID);
    assert(ver.sw_major_version == CAN_SW_MAJOR_VERSION);
    assert(ver.sw_minor_version == CAN_SW_MINOR_VERSION);
    assert(ver.sw_patch_version == CAN_SW_PATCH_VERSION);
}

static void test_init_and_deinit_errors(void)
{
    Can_ConfigType bad_cfg;
    Can_ControllerStateType mode = CAN_CS_STARTED;
    reset_det();
    mock_twai_reset();

    /* Uninitialized calls */
    assert(Can_GetControllerMode(0u, &mode) == E_NOT_OK);
    assert(Det_LastErrorId == CAN_E_UNINIT);
    assert(Can_SetControllerMode(0u, CAN_CS_STARTED) == E_NOT_OK);
    assert(Det_LastErrorId == CAN_E_UNINIT);
    Can_DeInit();
    assert(Det_LastErrorId == CAN_E_TRANSITION);

    /* Can_Init(NULL) */
    Can_Init(NULL);
    assert(Det_LastApiId == CAN_SID_INIT);
    assert(Det_LastErrorId == CAN_E_PARAM_POINTER);

    /* Bad controller ID */
    bad_cfg = Can_ConfigSet;
    bad_cfg.ControllerId = 1u;
    Can_Init(&bad_cfg);
    assert(Det_LastErrorId == CAN_E_PARAM_CONTROLLER);

    /* Bad pins */
    bad_cfg = Can_ConfigSet;
    bad_cfg.TxPin = -1;
    Can_Init(&bad_cfg);
    assert(Det_LastErrorId == CAN_E_INIT_FAILED);

    /* TWAI driver install failure */
    mock_twai_set_install_fail(true);
    Can_Init(&Can_ConfigSet);
    assert(Det_LastErrorId == CAN_E_INIT_FAILED);
    assert(!mock_twai_is_installed());
    mock_twai_set_install_fail(false);

    /* Valid Can_Init */
    reset_det();
    Can_Init(&Can_ConfigSet);
    assert(Det_ErrorCount == 0u);
    assert(mock_twai_is_installed());
    assert(mock_twai_get_hw_state() == TWAI_STATE_STOPPED);
    assert(Can_GetControllerMode(0u, &mode) == E_OK);
    assert(mode == CAN_CS_STOPPED);

    /* Double Can_Init -> CAN_E_TRANSITION */
    Can_Init(&Can_ConfigSet);
    assert(Det_LastApiId == CAN_SID_INIT);
    assert(Det_LastErrorId == CAN_E_TRANSITION);
}

static void test_canif_init_and_indications(void)
{
    Can_ControllerStateType if_mode = CAN_CS_UNINIT;
    CanIf_PduModeType       pdu_mode = CANIF_ONLINE;
    CanIf_ConfigType        bad_if_cfg;
    reset_det();

    /* ModeIndication / BusOff before CanIf_Init must be ignored without DET */
    CanIf_ControllerModeIndication(0u, CAN_CS_STARTED);
    CanIf_ControllerBusOff(0u);
    assert(Det_ErrorCount == 0u);

    /* CanIf_Init(NULL) */
    CanIf_Init(NULL);
    assert(Det_LastApiId == CANIF_SID_INIT);
    assert(Det_LastErrorId == CANIF_E_PARAM_POINTER);

    /* Bad ControllerCnt */
    bad_if_cfg = CanIf_ConfigSet;
    bad_if_cfg.ControllerCnt = 2u;
    CanIf_Init(&bad_if_cfg);
    assert(Det_LastErrorId == CANIF_E_INIT_FAILED);

    /* Valid CanIf_Init */
    reset_det();
    CanIf_Init(&CanIf_ConfigSet);
    assert(Det_ErrorCount == 0u);
    assert(CanIf_GetControllerMode(0u, &if_mode) == E_OK);
    assert(if_mode == CAN_CS_STOPPED);
    assert(CanIf_GetPduMode(0u, &pdu_mode) == E_OK);
    assert(pdu_mode == CANIF_OFFLINE);

    /* Invalid controllerId in indications */
    CanIf_ControllerModeIndication(1u, CAN_CS_STARTED);
    assert(Det_LastErrorId == CANIF_E_PARAM_CONTROLLERID);
    CanIf_ControllerBusOff(1u);
    assert(Det_LastErrorId == CANIF_E_PARAM_CONTROLLERID);
}

static void test_mode_transitions_and_async_polling(void)
{
    Can_ControllerStateType mode;
    CanIf_PduModeType       pdu_mode;
    reset_det();

    /* 1. Synchronous fast transition: STOPPED -> STARTED */
    assert(Can_SetControllerMode(0u, CAN_CS_STARTED) == E_OK);
    assert(Can_GetControllerMode(0u, &mode) == E_OK && mode == CAN_CS_STARTED);
    assert(CanIf_GetControllerMode(0u, &mode) == E_OK && mode == CAN_CS_STARTED);
    assert(CanIf_GetPduMode(0u, &pdu_mode) == E_OK && pdu_mode == CANIF_ONLINE);
    assert(mock_twai_get_hw_state() == TWAI_STATE_RUNNING);

    /* Invalid STARTED -> STARTED */
    assert(Can_SetControllerMode(0u, CAN_CS_STARTED) == E_NOT_OK);
    assert(Det_LastErrorId == CAN_E_TRANSITION);

    /* DeInit while STARTED -> CAN_E_TRANSITION */
    Can_DeInit();
    assert(Det_LastErrorId == CAN_E_TRANSITION);

    /* 2. Asynchronous delayed transition: STARTED -> STOPPED via Can_MainFunction_Mode() */
    reset_det();
    mock_twai_set_delay_polls(CAN_MODE_POLL_MAX_ITER + 3u);
    assert(Can_SetControllerMode(0u, CAN_CS_STOPPED) == E_OK);
    /* Still pending after Can_SetControllerMode timeout */
    assert(Can_ModePending == true);
    assert(Can_GetControllerMode(0u, &mode) == E_OK && mode == CAN_CS_STARTED);
    /* Poll Can_MainFunction_Mode() until HW finishes transition */
    Can_MainFunction_Mode();
    Can_MainFunction_Mode();
    assert(Can_ModePending == true);
    Can_MainFunction_Mode();
    assert(Can_ModePending == false);
    assert(Can_GetControllerMode(0u, &mode) == E_OK && mode == CAN_CS_STOPPED);
    assert(CanIf_GetControllerMode(0u, &mode) == E_OK && mode == CAN_CS_STOPPED);
    assert(CanIf_GetPduMode(0u, &pdu_mode) == E_OK && pdu_mode == CANIF_TX_OFFLINE);
    mock_twai_set_delay_polls(0u);

    /* 3. Logical SLEEP: STOPPED -> SLEEP -> STOPPED */
    assert(Can_SetControllerMode(0u, CAN_CS_SLEEP) == E_OK);
    assert(Can_GetControllerMode(0u, &mode) == E_OK && mode == CAN_CS_SLEEP);
    assert(CanIf_GetPduMode(0u, &pdu_mode) == E_OK && pdu_mode == CANIF_OFFLINE);
    /* Cannot go SLEEP -> STARTED directly */
    assert(Can_SetControllerMode(0u, CAN_CS_STARTED) == E_NOT_OK);
    assert(Det_LastErrorId == CAN_E_TRANSITION);
    /* SLEEP -> STOPPED */
    assert(Can_SetControllerMode(0u, CAN_CS_STOPPED) == E_OK);
    assert(Can_GetControllerMode(0u, &mode) == E_OK && mode == CAN_CS_STOPPED);
}

static void test_integration_with_trung_rx_and_busoff(void)
{
    Can_ControllerStateType mode;
    Can_ErrorStateType      err_state;
    uint8                   rx_err_cnt = 0u;
    uint8                   payload[8] = { 0x1Au, 0x2Bu, 0x3Cu, 0x4Du, 1u, 2u, 3u, 4u };

    reset_det();
    s_user_rx_calls = 0u;

    /* Start controller */
    assert(Can_SetControllerMode(0u, CAN_CS_STARTED) == E_OK);

    /* Push Standard CAN frame ID 0x123 (matches CanIf_ConfigSet entry 0) */
    mock_twai_push_rx(0x123u, false, false, 8u, payload);
    Can_MainFunction_Read();
    assert(s_user_rx_calls == 1u);
    assert(s_last_rx_pdu == 0u);
    assert(s_last_rx_len == 8u);
    assert(memcmp(s_last_rx_data, payload, 8u) == 0);

    /* Push Extended CAN frame ID 0x18FF0102 (matches CanIf_ConfigSet entry 1) */
    mock_twai_push_rx(0x18FF0102u, true, false, 8u, payload);
    Can_MainFunction_Read();
    assert(s_user_rx_calls == 2u);
    assert(s_last_rx_pdu == 1u);

    /* Push RTR frame -> must be ignored [SWS_Can_00236] */
    mock_twai_push_rx(0x123u, false, true, 8u, payload);
    Can_MainFunction_Read();
    assert(s_user_rx_calls == 2u);

    /* RX Error Counter & Error State Passive check */
    mock_twai_set_error_counters(10u, 130u);
    assert(Can_GetControllerRxErrorCounter(0u, &rx_err_cnt) == E_OK);
    assert(rx_err_cnt == 130u);
    assert(Can_GetControllerErrorState(0u, &err_state) == E_OK);
    assert(err_state == CAN_ERRORSTATE_PASSIVE);

    /* Bus-Off simulation -> Trung's Can_MainFunction_BusOff -> Nghia's CanIf_ControllerBusOff -> Recovery */
    mock_twai_force_bus_off();
    Can_MainFunction_BusOff();
    assert(Can_GetControllerMode(0u, &mode) == E_OK && mode == CAN_CS_STOPPED);
    assert(CanIf_GetControllerMode(0u, &mode) == E_OK && mode == CAN_CS_STOPPED);

    /* Recover by calling Can_SetControllerMode(0, CAN_CS_STARTED) */
    assert(Can_SetControllerMode(0u, CAN_CS_STARTED) == E_OK);
    assert(mock_twai_get_hw_state() == TWAI_STATE_RUNNING);
    assert(Can_GetControllerMode(0u, &mode) == E_OK && mode == CAN_CS_STARTED);

    /* Stop and DeInit */
    assert(Can_SetControllerMode(0u, CAN_CS_STOPPED) == E_OK);
    Can_DeInit();
    assert(!mock_twai_is_installed());
    assert(Can_GetControllerMode(0u, &mode) == E_NOT_OK);
    assert(Det_LastErrorId == CAN_E_UNINIT);
}

int main(void)
{
    test_version_info();
    test_init_and_deinit_errors();
    test_canif_init_and_indications();
    test_mode_transitions_and_async_polling();
    test_integration_with_trung_rx_and_busoff();
    printf("ALL ESP32 CAN + CanIf AUTOSAR TESTS PASSED!\n");
    return 0;
}
