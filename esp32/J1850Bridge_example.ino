// Minimal ESP32 example: identify the STM32, stream J1850 frames, poll engine RPM once a second.
// Put J1850Link.h/.cpp and spi_link.c/.h + host_link.h (from ../Core) in the same sketch folder.
#include "J1850Link.h"

J1850Link vpw;

static void printFrame(uint8_t cmd, const uint8_t *d, uint8_t n)
{
    Serial.printf("<- %02X:", cmd);
    for (uint8_t i = 0; i < n; i++) Serial.printf(" %02X", d[i]);
    Serial.println();
}

void setup()
{
    Serial.begin(115200);
    if (!vpw.begin()) Serial.println("SPI init failed");
    vpw.resetCoprocessor();                       // start from a known state
    vpw.sendCommand(0x49);                        // IDENTIFY -> ACK carrying 4A
    const uint8_t gm[] = { 0x02, 0x01 };          // SET_CONFIG NB mode = GM (Class 2)
    vpw.sendCommand(0x04, gm, sizeof gm);
    const uint8_t mode2[] = { 0x02 };             // RX_MODE 2: every frame with time stamp and IFR
    vpw.sendCommand(0x01, mode2, sizeof mode2);
}

void loop()
{
    vpw.poll();

    uint8_t cmd, d[80], n;
    while (vpw.readFrame(cmd, d, n)) printFrame(cmd, d, n);

    static uint32_t last = 0;
    if (millis() - last > 1000) {
        last = millis();
        // REQUEST: 100 ms window, unlimited responses, OBD-II mode 01 PID 0C (RPM)
        const uint8_t req[] = { 0x00, 0x64, 0x00, 0x68, 0x6A, 0xF1, 0x01, 0x0C };
        vpw.sendCommand(0x03, req, sizeof req);
        const SpiLinkStats &s = vpw.stats();
        Serial.printf("link: %lu txns, crc err %lu, resync %lu\n",
                      (unsigned long)vpw.transactions(), (unsigned long)s.crc_err, (unsigned long)s.resync);
    }
}
