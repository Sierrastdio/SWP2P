/*
 * -------------------------------------------------------------------------------------------------
 * node2.ino is an example sketch for receiving data and CLK from node1.ino.
 * -------------------------------------------------------------------------------------------------
 */

// To print CRC-failed payloads, enable SWP2P_ENABLE_BAD_FIFO in SWP2Pconfig.h.
#include <SWP2P.h>


SWP2P<PRESET_W4_D4_D7> p2p(0x02); // node ID: 0x02
SWP2P_BIND_ISRS(PRESET_W4_D4_D7); // must be same as node's PRESET


void setup()
{

    Serial.begin(115200);
    while (!Serial)
        ;

    p2p.begin(false);
    // 'false' means this node receives CLK from external source (D2). It does not generate CLK.

    Serial.println(F("=== SWP2P Node 0x02 Initialized (Receiver) ==="));
}

void loop()
{

    // check for received data
    if (p2p.available())
    {

        uint8_t rxData = 0;
        uint8_t source_Id = 0;

        if (p2p.read(rxData, source_Id))
        {

            // read() only returns bytes committed after the frame CRC-8 passed.
            Serial.print(F("[RX CRC OK] Got Data from Node 0x"));
            if (source_Id < 0x10)
            {
                Serial.print(F("0"));
            }
            Serial.print(source_Id, HEX);
            Serial.print(F(" -> 0x"));
            Serial.println(rxData, HEX);
        }
    }

    uint8_t badData = 0;
    uint8_t badSource = 0;
    while (p2p.readBad(badData, badSource))
    {
        Serial.print(F("[RX CRC FAIL - ACK NOT SENT] From Node 0x"));
        if (badSource < 0x10) Serial.print(F("0"));
        Serial.print(badSource, HEX);
        Serial.print(F(" -> raw 0x"));
        if (badData < 0x10) Serial.print(F("0"));
        Serial.println(badData, HEX);
    }
}
