#pragma once
#include <stdint.h>

// EXAMPLE GPIOs: change to match your actual wiring on each ESP32-S3.
constexpr int LORA_RX_PIN = 18; // ESP RX <- RYLR993 TXD (pin 4)
constexpr int LORA_TX_PIN = 17; // ESP TX -> RYLR993 RXD (pin 3)
constexpr uint32_t LORA_BAUD = 9600;

// These radio settings must match on both nodes.
// Example frequency, not a statement of regulatory approval for your setup.
constexpr uint32_t LORA_FREQUENCY_HZ = 866000000;
constexpr char LORA_PARAMETERS[] = "7,7,1,12";
constexpr char LORA_PASSWORD[] = "1234ABCD"; // Shared demo value, not a secret.
constexpr int LORA_TX_POWER_DBM = 10;
constexpr uint16_t TRANSMITTER_ADDRESS = 1;
constexpr uint16_t RECEIVER_ADDRESS = 2;
constexpr uint32_t SAMPLE_INTERVAL_MS = 333; // ESP-NOW: target 1 packet every 333 ms (~3.00 Hz).
constexpr uint32_t LORA_SEND_INTERVAL_MS = 600; // Independent LoRa timer; target 1.67/s.
constexpr uint32_t LORA_RESPONSE_TIMEOUT_MS = 2000;
