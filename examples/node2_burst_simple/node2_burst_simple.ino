/*
 * -------------------------------------------------------------------------------------------------
 * 'node2_burst_simple.ino' is a simple burst frame receive example (Node 0x02)
 * -------------------------------------------------------------------------------------------------
 */

#include <SWP2P.h>


SWP2P<PRESET_W4_D4_D7> p2p(0x02); // Slave Node ID: 0x02
SWP2P_BIND_ISRS(PRESET_W4_D4_D7);   // must be same as node's PRESET


void setup() {
    Serial.begin(115200);
    while (!Serial);

    p2p.begin(false); // Slave: External CLK (INT0)
    Serial.println(F("=== SWP2P Node 0x02 (Burst Simple Rx) Initialized ==="));
}

void loop() {
    // 1. 수신 FIFO 버퍼에 최소 1바이트 이상 들어오면 감지
    if (p2p.available()) {
        // [중요] 버스트 프레임의 모든 바이트가 ISR을 통해 FIFO에 완전히 들어올 때까지 미세 대기
        // (100kHz 버스 클럭 기준 4바이트 수신에 약 200~300us 소요됨)
        delayMicroseconds(500);

        uint8_t rxBuffer[SWP2P_MAX_BURST];
        uint8_t rxSrcBuffer[SWP2P_MAX_BURST];

        // FIFO 버퍼에 쌓인 전체 패킷 바이트와 발신자 ID를 한 번에 흡수
        uint8_t receivedLen = p2p.readBytes(rxBuffer, rxSrcBuffer, SWP2P_MAX_BURST);

        if (receivedLen > 0) {
            uint8_t srcId = rxSrcBuffer[0];

            // The library adds bytes to the FIFO only after validating the full-frame CRC-8.
            Serial.print(F("[RX CRC OK - Burst] Received "));
            Serial.print(receivedLen);
            Serial.print(F(" Bytes from Node 0x"));
            if (srcId < 0x10) Serial.print(F("0"));
            Serial.print(srcId, HEX);
            Serial.println(F(":"));

            // 2. 수신받은 바이트 데이터 HEX 출력
            Serial.print(F("  -> Raw Data (HEX): "));
            for (uint8_t i = 0; i < receivedLen; i++) {
                Serial.print(F("0x"));
                if (rxBuffer[i] < 0x10) Serial.print(F("0"));
                Serial.print(rxBuffer[i], HEX);
                Serial.print(F(" "));
            }
            Serial.println();

            // 3. 패킹되어 들어온 8비트 데이터를 1비트 단위로 언패킹 출력
            Serial.print(F("  -> Stream Bit Value: "));
            for (uint8_t i = 0; i < receivedLen; i++) {
                uint8_t currentByte = rxBuffer[i];

                for (int8_t bitIdx = 7; bitIdx >= 0; bitIdx--) {
                    uint8_t bitVal = (currentByte >> bitIdx) & 0x01;
                    Serial.print(bitVal);
                }
                Serial.print(F(" "));
            }
            Serial.println(F("\n--------------------------------------------------"));
        }
    }
}
