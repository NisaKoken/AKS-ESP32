#include "CanSniffer.h"

CanSniffer::CanSniffer()
    : seenIds{0},
      seenCounts{0},
      seenCount(0),
      lastSummary(0),
      lastPackVoltageDeciV(0),
      lastVoltPrintTime(0) {}

void CanSniffer::begin() {
    Serial.println("\n========================================");
    Serial.println("  c-BMS24 CAN Sniffer + Pack Voltage");
    Serial.println("  Lithium Balance — LiBat CANbus v1.0");
    Serial.println("========================================");

    if (!initTWAI()) {
        Serial.println("\n[HATA] Dahili CAN (TWAI) baslatilamadi!");
        Serial.println("Kontrol listesi:");
        Serial.println("  1. CAN transceiver besleme (VCC/GND)");
        Serial.println("  2. CAN_TX -> GPIO4 (TJA1050 TXD)");
        Serial.println("  3. CAN_RX -> GPIO5 (TJA1050 RXD)");
        Serial.println("  4. CANH / CANL hattinin BMS'e baglantisi");
        Serial.println("  5. 120 ohm sonlandirma direnci");
        while (1) {
            delay(1000);
        }
    }

    Serial.println("\n--- Dinleniyor ---");
    Serial.println(
        "TYPE     | ID           | DLC | BYTES (HEX)                     | "
        "BYTES (DEC)");
    Serial.println(
        "---------|--------------|-----|----------------------------------|----"
        "------------");
}

void CanSniffer::handle() {
    printSummary();

    twai_message_t message;
    // Donanim belleginden veriyi cek; frame yoksa ciktan don.
    if (twai_receive(&message, 0) != ESP_OK) {
        return;
    }

    unsigned long rxId = message.identifier;
    unsigned char dlc = message.data_length_code;
    unsigned char buf[8] = {0};
    for (uint8_t i = 0; i < dlc && i < 8; i++) {
        buf[i] = message.data[i];
    }

    bool isExtended = message.extd != 0;

    recordId(rxId);

    // ── Ham veriyi yazdır (orijinal sniffer çıktısı) ──
    printRawFrame(rxId, isExtended, dlc, buf);

    // ── 0xE000 ise pack voltage'ı parse et ve yazdır ──
    if (rxId == CBMS_ID_STATUS && dlc >= 4) {
        uint16_t packVDeciV = ((uint16_t)buf[2] << 8) | buf[3];
        lastPackVoltageDeciV = packVDeciV;

        unsigned long now = millis();
        if (now - lastVoltPrintTime >= 500) {
            lastVoltPrintTime = now;
            float packVoltage = packVDeciV / 10.0f;
            Serial.printf("         >>> Paket Voltaji: %.1f V <<<\n", packVoltage);
        }
    }
}

void CanSniffer::printRawFrame(uint32_t id, bool isExtended, uint8_t dlc,
                                const unsigned char* buf) {
    if (isExtended) {
        Serial.printf("EXT      | 0x%08lX   |  %d  |", id, dlc);
    } else {
        Serial.printf("STD      | 0x%03lX          |  %d  |", id, dlc);
    }

    for (uint8_t i = 0; i < dlc; i++) {
        Serial.printf(" %02X", buf[i]);
    }
    for (uint8_t i = dlc; i < 8; i++) {
        Serial.print("   ");
    }

    Serial.print("  |");
    for (uint8_t i = 0; i < dlc; i++) {
        Serial.printf(" %3d", buf[i]);
    }
    Serial.println();
}

bool CanSniffer::initTWAI() {
    // Baud rate dogrudan 500 kbps olarak sabitlendi (dongusel tarama yok).
    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    Serial.print("TWAI @ 500 kbps baslatiliyor ... ");
    if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
        Serial.println("driver kurulamadi.");
        return false;
    }
    if (twai_start() != ESP_OK) {
        Serial.println("baslatilamadi.");
        return false;
    }
    Serial.println("BASARILI!");
    return true;
}

void CanSniffer::recordId(uint32_t id) {
    for (uint8_t i = 0; i < seenCount; i++) {
        if (seenIds[i] == id) {
            seenCounts[i]++;
            return;
        }
    }
    if (seenCount < 64) {
        seenIds[seenCount] = id;
        seenCounts[seenCount] = 1;
        seenCount++;
    }
}

void CanSniffer::printSummary() {
    if (millis() - lastSummary < 5000) {
        return;
    }
    lastSummary = millis();

    if (seenCount == 0) {
        Serial.println(
            "\n[OZET] Hic frame alinamadi — BMS baglantisini kontrol et veya "
            "baud rate yanlis.");
        return;
    }

    Serial.printf("\n[OZET] Toplam %d farkli ID goruldu:\n", seenCount);
    for (uint8_t i = 0; i < seenCount; i++) {
        Serial.printf("  0x%08lX  ->  %lu frame\n", seenIds[i], seenCounts[i]);
    }

    // Son bilinen pack voltage'ı da özete ekle
    if (lastPackVoltageDeciV > 0) {
        Serial.printf("  *** Paket Voltaji: %.1f V ***\n",
                       lastPackVoltageDeciV / 10.0f);
    }
    Serial.println();
}
