#include <Arduino.h>
#include <SWP2P.h>

constexpr uint8_t INPUT_PIN = 10;
constexpr uint8_t PACKET_SIZE = 5;
constexpr uint8_t QUEUE_SIZE = 32;

SWP2P<PRESET_W4_D4_D7> p2p(0x01);
SWP2P_BIND_ISRS(PRESET_W4_D4_D7);

uint8_t queue[QUEUE_SIZE];
uint8_t head = 0;
uint8_t tail = 0;
uint8_t queued = 0;
uint8_t nextValue = 0;

bool previousInput = LOW;
bool waitingForAck = false;
unsigned long retryAt = 0;

void setup()
{
    Serial.begin(115200);
    pinMode(INPUT_PIN, INPUT);

    // CLK master. Connect D9 to node 2 D2.
    p2p.begin(true, 30000UL, 50000UL);

    Serial.println(F("Node 1 ready. D10 input, 5 bytes per burst."));
}

void loop()
{
    bool inputNow = digitalRead(INPUT_PIN);

    // Queue one value on each LOW-to-HIGH transition.
    if (inputNow == HIGH && previousInput == LOW)
    {
        if (queued < QUEUE_SIZE)
        {
            queue[head] = nextValue;
            head = (head + 1) % QUEUE_SIZE;
            queued++;

            Serial.print(F("[BUFFER] added 0x"));
            if (nextValue < 0x10)
            {
                Serial.print('0');
            }
            Serial.println(nextValue, HEX);

            nextValue++;
        }
        else
        {
            Serial.println(F("[BUFFER FULL] input skipped"));
        }
    }
    previousInput = inputNow;

    if (waitingForAck && !p2p.isSending())
    {
        waitingForAck = false;

        if (p2p.isAckFailed())
        {
            retryAt = millis() + 100;
            Serial.println(F("[ACK FAIL] keeping these 5 bytes for retry"));
        }
        else
        {
            for (uint8_t i = 0; i < PACKET_SIZE; i++)
            {
                tail = (tail + 1) % QUEUE_SIZE;
                queued--;
            }
            Serial.println(F("[ACK OK] removed the 5 transmitted bytes"));
        }
    }

    // Send exactly five queued values as one burst.
    if (!waitingForAck &&
        queued >= PACKET_SIZE &&
        !p2p.isSending() &&
        !p2p.isBusy() &&
        (long)(millis() - retryAt) >= 0)
    {
        uint8_t packet[PACKET_SIZE];

        for (uint8_t i = 0; i < PACKET_SIZE; i++)
        {
            packet[i] = queue[(tail + i) % QUEUE_SIZE];
        }

        if (p2p.sendBurst(0x02, packet, PACKET_SIZE))
        {
            waitingForAck = true;

            Serial.print(F("[TX BURST] sending 5 bytes: "));
            for (uint8_t i = 0; i < PACKET_SIZE; i++)
            {
                if (packet[i] < 0x10)
                {
                    Serial.print('0');
                }
                Serial.print(packet[i], HEX);
                Serial.print(' ');
            }
            Serial.println();
        }
    }
}
