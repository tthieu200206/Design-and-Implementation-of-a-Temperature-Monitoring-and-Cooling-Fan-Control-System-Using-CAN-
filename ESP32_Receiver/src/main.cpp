#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

extern "C" {
    #define boolean autosar_boolean
    #include "StandardTypes.h"
    #include "Can_GeneralTypes.h"
    #include "Can.h"
    #include "SchM_Can.h"
    #include "CanIf.h"
    #undef boolean
    extern const Can_ConfigType Can_ConfigSet;
    extern const CanIf_ConfigType CanIf_ConfigSet;
}

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_SDA 19
#define OLED_SCL 18

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

/* --- Biến lưu dữ liệu nhận được từ S32K144 ------------------------------- */
volatile uint32_t g_rxFrameCount = 0;
volatile PduIdType g_lastRxPduId = 0xFFFF;
uint8_t g_lastPayload[8] = {0};
unsigned long g_lastDisplayMs = 0;

/* --- Callback được CanIf_RxIndication() gọi lên khi nhận đúng CAN ID ----- */
extern "C" void User_CanRxIndication(PduIdType RxPduId, const PduInfoType* PduInfoPtr) {
    if ((PduInfoPtr == NULL) || (PduInfoPtr->SduDataPtr == NULL)) {
        return;
    }

    g_rxFrameCount++;
    g_lastRxPduId = RxPduId;

    uint8_t len = (PduInfoPtr->SduLength <= 8) ? PduInfoPtr->SduLength : 8;
    for (uint8_t i = 0; i < len; i++) {
        g_lastPayload[i] = PduInfoPtr->SduDataPtr[i];
    }
}

const char* getModeName(Can_ControllerStateType mode) {
    switch (mode) {
        case CAN_CS_UNINIT:  return "UNINIT";
        case CAN_CS_STOPPED: return "STOPPED";
        case CAN_CS_STARTED: return "STARTED";
        case CAN_CS_SLEEP:   return "SLEEP";
        default:             return "UNKNOWN";
    }
}

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("=== ESP32 AUTOSAR CAN RECEIVER ===");

    Wire.begin(OLED_SDA, OLED_SCL);
    if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
        Serial.println("[ERR] Khong tim thay OLED SSD1306 (0x3C)!");
    } else {
        display.clearDisplay();
        display.setTextSize(1);
        display.setTextColor(SSD1306_WHITE);
        display.setCursor(0, 0);
        display.println("AUTOSAR CAN INIT...");
        display.display();
    }

    Can_Init(&Can_ConfigSet);
    CanIf_Init(&CanIf_ConfigSet);
    Std_ReturnType ret = Can_SetControllerMode(0, CAN_CS_STARTED);
    Serial.printf("[CAN] SetControllerMode(STARTED) -> %s\n", (ret == E_OK) ? "E_OK" : "E_NOT_OK");
}

void loop() {
    /* Quét chu kỳ AUTOSAR BSW mỗi 10ms để không tràn bộ đệm nhận TWAI */
    Can_MainFunction_Mode();
    Can_MainFunction_BusOff();
    Can_MainFunction_Read();

    /* Cập nhật Serial & màn hình OLED mỗi 500ms */
    if (millis() - g_lastDisplayMs >= 500) {
        g_lastDisplayMs = millis();

        Can_ControllerStateType currentMode = CAN_CS_UNINIT;
        CanIf_GetControllerMode(0, &currentMode);

        /* Tạm giải mã theo chuẩn phổ biến: Byte 0 = Temp nguyên, Byte 1 = Temp thập phân, Byte 2 = Fan */
        float tempC = g_lastPayload[0] + (g_lastPayload[1] / 100.0f);
        uint8_t fanState = g_lastPayload[2];

        Serial.printf("[CAN:%s] RxCnt:%lu | PDU:%u | Raw: %02X %02X %02X %02X %02X %02X %02X %02X\n",
                      getModeName(currentMode), g_rxFrameCount, g_lastRxPduId,
                      g_lastPayload[0], g_lastPayload[1], g_lastPayload[2], g_lastPayload[3],
                      g_lastPayload[4], g_lastPayload[5], g_lastPayload[6], g_lastPayload[7]);

        display.clearDisplay();
        display.setCursor(0, 0);
        display.println("ESP32 CAN RECEIVER");
        display.println("--------------------");
        display.print("State: ");
        display.print(getModeName(currentMode));
        display.print(" | Rx:");
        display.println(g_rxFrameCount);

        if (g_rxFrameCount == 0) {
            display.println("");
            display.println("Waiting S32K144...");
        } else {
            display.print("Temp:  ");
            display.print(tempC, 1);
            display.println(" C");
            display.print("Fan:   ");
            display.println(fanState ? "ON" : "OFF");
            display.printf("Hex:%02X %02X %02X %02X",
                           g_lastPayload[0], g_lastPayload[1], g_lastPayload[2], g_lastPayload[3]);
        }
        display.display();
    }

    delay(10);
}