#pragma once

#include <Arduino.h>
#include "driver/twai.h"

// ── AKS kartı dahili CAN (TWAI) transceiver pinleri ──
// AKS kartındaki bağlantıya göre gerekirse güncelleyin.
#define CAN_TX_PIN GPIO_NUM_4
#define CAN_RX_PIN GPIO_NUM_5

// ── Lithium Balance c-BMS24 — LiBat CANbus v1.0 ──
// Base ID = 0xE000 (extended CAN, 29-bit)
// Pack Voltage → CAN ID 0xE000, Byte[2:3], Big-Endian, uint16, 0.1V/bit
#define CBMS_BASE_ID      0x0000E000UL
#define CBMS_ID_STATUS    (CBMS_BASE_ID + 0x00)

class CanSniffer {
   public:
    CanSniffer();
    void begin();
    void handle();

   private:
    bool initTWAI();
    void printRawFrame(uint32_t id, bool isExtended, uint8_t dlc, const unsigned char* buf);
    void recordId(uint32_t id);
    void printSummary();

    uint32_t seenIds[64];
    uint32_t seenCounts[64];
    uint8_t seenCount;
    unsigned long lastSummary;

    // Pack voltage
    uint16_t lastPackVoltageDeciV;
    unsigned long lastVoltPrintTime;
};
