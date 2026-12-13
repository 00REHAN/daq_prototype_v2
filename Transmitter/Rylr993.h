#pragma once
#include <Arduino.h>
#include <string.h>
#include "RadioConfig.h"

// One command at a time; all boot waits and reply deadlines use elapsed millis().
class Rylr993 {
public:
    using LineHandler = void (*)(const char *);
    explicit Rylr993(HardwareSerial &uart) : uart_(uart) {}
    void begin(uint16_t ownAddress, uint32_t now, LineHandler handler = nullptr) {
        ownAddress_ = ownAddress;
        handler_ = handler;
        error_[0] = '\0';
        used_ = 0;
        overflow_ = false;
        commandIndex_ = 0;
        sendPending_ = false;
        phase_ = Phase::BootWait;
        phaseAt_ = now;
        uart_.setRxBufferSize(1024);
        if (uart_.setTxBufferSize(512) < 512) {
            fail("UART TX buffer allocation failed");
            return;
        }
        uart_.begin(LORA_BAUD, SERIAL_8N1, LORA_RX_PIN, LORA_TX_PIN);
    }
    bool ready() const { return phase_ == Phase::Ready; }
    bool failed() const { return phase_ == Phase::Failed; }
    bool busy() const { return sendPending_; }
    const char *lastError() const { return error_; }
    uint32_t receivedBytes() const { return receivedBytes_; }
    const char *status() const {
        if (failed()) return "NOT READY";
        if (!ready()) return "INITIALIZING";
        return busy() ? "BUSY" : "READY";
    }
    void poll(uint32_t now) {
        // Read only bytes already available, with a finite per-call budget.
        for (unsigned budget = 0; budget < 256 && uart_.available(); ++budget) {
            int value = uart_.read();
            if (value < 0) break;
            ++receivedBytes_;
            char c = (char)value;
            if (c == '\r' || c == '\n') {
                if (!overflow_ && used_) {
                    line_[used_] = '\0';
                    handleLine(line_, now);
                    if (handler_) handler_(line_);
                }
                used_ = 0;
                overflow_ = false;
            } else if (!overflow_) {
                if (c == '\0' || used_ >= sizeof(line_) - 1) overflow_ = true;
                else line_[used_++] = c;
            }
        }
        if (phase_ == Phase::BootWait && elapsed(now, phaseAt_, 1500)) {
            phase_ = Phase::NeedCommand;
            phaseAt_ = now;
        }
        if (phase_ == Phase::ResetWait && elapsed(now, phaseAt_, 2500)) {
            phase_ = Phase::NeedCommand;
            phaseAt_ = now;
        }
        if (phase_ == Phase::WaitReply && elapsed(now, phaseAt_, 1500)) {
            snprintf(error_, sizeof(error_), "%.70s -> timeout at %lu baud (RX=%d TX=%d)",
                     command_, (unsigned long)LORA_BAUD, LORA_RX_PIN, LORA_TX_PIN);
            phase_ = Phase::Failed;
        }
        if (ready() && sendPending_ && elapsed(now, sendAt_, LORA_RESPONSE_TIMEOUT_MS))
            fail("AT+SEND reply timeout; reset S3 after checking the module");
        if (phase_ == Phase::NeedCommand) {
            if (commandIndex_ >= 12) {
                phase_ = Phase::Ready;
                Serial.println("[LoRa] Configuration complete; READY");
                return;
            }
            makeCommand();
            if (queueLine(command_)) {
                Serial.printf("[AT >] %s\n", command_);
                phaseAt_ = now;
                if (commandIndex_ == 2) {
                    ++commandIndex_;
                    phase_ = Phase::ResetWait; // ATZ returns boot text, not OK.
                } else phase_ = Phase::WaitReply;
            } else if (elapsed(now, phaseAt_, 1500)) fail("UART TX buffer not available");
        }
    }
    bool send(uint16_t destination, const char *payload, size_t length, uint32_t now) {
        if (!ready() || busy() || !payload || length == 0 || length > 240 ||
            strlen(payload) != length) return false;
        char text[280];
        int written = snprintf(text, sizeof(text), "AT+SEND=%u,%u,%s",
                               (unsigned)destination, (unsigned)length, payload);
        if (written <= 0 || written >= (int)sizeof(text) || !queueLine(text)) return false;
        sendPending_ = true;
        sendAt_ = now;
        return true;
    }
private:
    enum class Phase { Off, BootWait, NeedCommand, WaitReply, ResetWait, Ready, Failed };
    HardwareSerial &uart_;
    Phase phase_ = Phase::Off;
    LineHandler handler_ = nullptr;
    uint16_t ownAddress_ = 0;
    uint8_t commandIndex_ = 0;
    uint32_t phaseAt_ = 0;
    uint32_t sendAt_ = 0;
    uint32_t receivedBytes_ = 0;
    bool sendPending_ = false;
    char command_[80] = {};
    char error_[180] = {};
    char line_[320] = {};
    size_t used_ = 0;
    bool overflow_ = false;
    static bool elapsed(uint32_t now, uint32_t start, uint32_t interval) {
        return (uint32_t)(now - start) >= interval;
    }
    static bool isOK(const char *line) {
        return strcmp(line, "OK") == 0 || strcmp(line, "+OK") == 0;
    }
    void fail(const char *reason) {
        snprintf(error_, sizeof(error_), "%s", reason);
        phase_ = Phase::Failed;
        sendPending_ = false;
    }
    void handleLine(const char *line, uint32_t now) {
        if (phase_ != Phase::Ready) Serial.printf("[LoRa module] %s\n", line);
        if (strcmp(line, "+READY") == 0 && ready()) {
            fail("Module restarted; reset S3 to restore configuration");
            return;
        }
        // A payload containing the word ERROR must not look like a command failure.
        if (strncmp(line, "+RCV=", 5) == 0) return;
        bool error = strstr(line, "ERROR") != nullptr || strncmp(line, "+ERR", 4) == 0;
        if (phase_ == Phase::WaitReply) {
            if (error) {
                snprintf(error_, sizeof(error_), "%.70s -> %.90s", command_, line);
                phase_ = Phase::Failed;
            } else if (isOK(line)) {
                ++commandIndex_;
                phase_ = Phase::NeedCommand;
                phaseAt_ = now;
            }
        } else if (ready() && sendPending_ && (isOK(line) || error)) {
            sendPending_ = false;
            if (error) snprintf(error_, sizeof(error_), "AT+SEND -> %.120s", line);
        }
    }
    bool queueLine(const char *text) {
        char wire[284];
        int length = snprintf(wire, sizeof(wire), "%s\r\n", text);
        if (length <= 0 || length >= (int)sizeof(wire) || uart_.availableForWrite() < length)
            return false;
        return uart_.write((const uint8_t *)wire, (size_t)length) == (size_t)length;
    }
    void makeCommand() {
        switch (commandIndex_) {
            case 0: case 3: snprintf(command_, sizeof(command_), "AT"); break;
            case 1: snprintf(command_, sizeof(command_), "AT+OPMODE=1"); break;
            case 2: snprintf(command_, sizeof(command_), "ATZ"); break;
            case 4: snprintf(command_, sizeof(command_), "AT+ADDRESS=%u", (unsigned)ownAddress_); break;
            case 5: snprintf(command_, sizeof(command_), "AT+BAND=%lu", (unsigned long)LORA_FREQUENCY_HZ); break;
            case 6: snprintf(command_, sizeof(command_), "AT+PARAMETER=%s", LORA_PARAMETERS); break;
            case 7: snprintf(command_, sizeof(command_), "AT+CPIN=%s", LORA_PASSWORD); break;
            case 8: snprintf(command_, sizeof(command_), "AT+CRFOP=%d", LORA_TX_POWER_DBM); break;
            case 9: snprintf(command_, sizeof(command_), "AT+ADDRESS=?"); break;
            case 10: snprintf(command_, sizeof(command_), "AT+BAND=?"); break;
            case 11: snprintf(command_, sizeof(command_), "AT+PARAMETER=?"); break;
        }
    }
};
