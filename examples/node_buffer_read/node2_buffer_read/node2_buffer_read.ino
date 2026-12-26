#include <Arduino.h>
// To print CRC-failed payloads, enable SWP2P_ENABLE_BAD_FIFO in SWP2Pconfig.h.
#include <SWP2P.h>

SWP2P<PRESET_W4_D4_D7> p2p(0x02);
SWP2P_BIND_ISRS(PRESET_W4_D4_D7);

void printByte(uint8_t value)
{
    if (value < 0x10) Serial.print('0');
    Serial.print(value, HEX);
}

void setup()
{
    Serial.begin(115200);

    // CLK slave. Connect node 1 D9 to this node's D2.
    p2p.begin(false);

    Serial.println(F("Node 2 ready. CRC-valid and CRC-failed data will be shown."));
}

void loop()
{
    uint8_t values[SWP2P_MAX_BURST];
    uint8_t sources[SWP2P_MAX_BURST];
    uint8_t count = p2p.readBytes(values, sources, SWP2P_MAX_BURST);

    if (count > 0)
    {
        Serial.print(F("[RX CRC OK, ACKING] "));
        for (uint8_t i = 0; i < count; i++)
        {
            Serial.print(F("0x"));
            printByte(values[i]);
            Serial.print(' ');
        }
        Serial.print(F("from node 0x"));
        printByte(sources[0]);
        Serial.println();
    }

    uint8_t badValue;
    uint8_t badSource;
    while (p2p.readBad(badValue, badSource))
    {
        Serial.print(F("[RX CRC FAIL, ACK NOT SENT] node 0x"));
        printByte(badSource);
        Serial.print(F(" raw 0x"));
        printByte(badValue);
        Serial.println();
    }
}
