/*
 * -------------------------------------------------------------------------------------------------
 * 'node2_burst.ino' is an example sketch for receiving burst data from 'node1_burst.ino'.
 * -------------------------------------------------------------------------------------------------
 */


#include <Arduino.h>
// To print CRC-failed payloads, enable SWP2P_ENABLE_BAD_FIFO in SWP2Pconfig.h.
#include "SWP2P.h"

// 4비트 데이터선 규격(D4~D7) 및 Node ID 0x02 설정
SWP2P<PRESET_W4_D4_D7> p2p(0x02);
SWP2P_BIND_ISRS(PRESET_W4_D4_D7); // must be same as node's PRESET

void setup()
{
    Serial.begin(115200);

    // CLK Slave 노드로 시작
    p2p.begin(false);

    Serial.println(F("[Node 2] SWP2P 4-Bit Burst Receiver Initialized (D4~D7)"));
}

void loop()
{
    uint8_t values[SWP2P_MAX_BURST];
    uint8_t sources[SWP2P_MAX_BURST];
    uint8_t count = p2p.readBytes(values, sources, SWP2P_MAX_BURST);
    for (uint8_t i = 0; i < count; ++i)
    {
        // FIFO 읽기에는 프레임 경계가 없으므로 바이트별 발신자를 표시합니다.
        Serial.print(F("[RX CRC OK] Node 0x"));
        if (sources[i] < 0x10)
        {
            Serial.print(F("0"));
        }
        Serial.print(sources[i], HEX);
        Serial.print(F(" -> 0x"));
        if (values[i] < 0x10)
        {
            Serial.print(F("0"));
        }
        Serial.println(values[i], HEX);
    }

    uint8_t badData, badSource;
    while (p2p.readBad(badData, badSource))
    {
        Serial.print(F("[RX CRC FAIL - ACK NOT SENT] Node 0x"));
        if (badSource < 0x10) Serial.print(F("0"));
        Serial.print(badSource, HEX);
        Serial.print(F(" -> raw 0x"));
        if (badData < 0x10) Serial.print(F("0"));
        Serial.println(badData, HEX);
    }
}
