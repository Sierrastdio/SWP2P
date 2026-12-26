/*
 * -------------------------------------------------------------------------------------------------
 * 'node2_burst_simple.ino' is a simple burst frame receive example (Node 0x02)
 * -------------------------------------------------------------------------------------------------
 */

// To print CRC-failed payloads, enable SWP2P_ENABLE_BAD_FIFO in SWP2Pconfig.h.
#include <SWP2P.h>


SWP2P<PRESET_W4_D4_D7> p2p(0x02); // Slave Node ID: 0x02
SWP2P_BIND_ISRS(PRESET_W4_D4_D7); // must be same as node's PRESET


void setup()
{
    Serial.begin(115200);
    while (!Serial)
        ;

    p2p.begin(false); // Slave: External CLK (INT0)
    Serial.println(F("=== SWP2P Node 0x02 (Burst Simple Rx) Initialized ==="));
}

void loop()
{
    uint8_t value, src;
    while (p2p.read(value, src))
    {
        Serial.print(F("[RX CRC OK] Node 0x"));
        if (src < 0x10)
        {
            Serial.print(F("0"));
        }
        Serial.print(src, HEX);
        Serial.print(F(" -> bits: "));
        for (int8_t bit = 7; bit >= 0; --bit)
        {
            Serial.print((value >> bit) & 1);
        }
        Serial.println();
    }

    while (p2p.readBad(value, src))
    {
        Serial.print(F("[RX CRC FAIL - ACK NOT SENT] Node 0x"));
        if (src < 0x10) Serial.print(F("0"));
        Serial.print(src, HEX);
        Serial.print(F(" -> raw bits: "));
        for (int8_t bit = 7; bit >= 0; --bit)
        {
            Serial.print((value >> bit) & 1);
        }
        Serial.println();
    }
}
