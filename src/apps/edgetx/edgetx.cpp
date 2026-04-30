#include "edgetx.h"
#include "keira/mutex.h"
#include "keira/utils/string.h"
#include <Preferences.h>

static const char* PREFS_NS   = "edgetx";
static const char* PREFS_BAUD = "baud_idx";

const uint32_t EdgeTXApp::BAUD_RATES[EDGETX_BAUD_COUNT] = {
    115200, 400000, 420000, 921600, 1870000, 3750000
};
const char* const EdgeTXApp::BAUD_LABELS[EDGETX_BAUD_COUNT] = {
    "115200", "400000", "420000", "921600", "1870000", "3750000"
};

EdgeTXApp::EdgeTXApp() : App("EdgeTX"), uart(1) {
    setktStackSize(6144);
    for (int i = 0; i < EDGETX_CHANNEL_COUNT; i++)
        channels[i] = EDGETX_CH_MID;
}

void EdgeTXApp::loadSettings() {
    NVS_LOCK;
    Preferences prefs;
    prefs.begin(PREFS_NS, true);
    baudIndex = prefs.getInt(PREFS_BAUD, 2);
    prefs.end();
    NVS_UNLOCK;
    if (baudIndex < 0 || baudIndex >= EDGETX_BAUD_COUNT)
        baudIndex = 2;
}

void EdgeTXApp::saveSettings() {
    NVS_LOCK;
    Preferences prefs;
    prefs.begin(PREFS_NS, false);
    prefs.putInt(PREFS_BAUD, baudIndex);
    prefs.end();
    NVS_UNLOCK;
}

void EdgeTXApp::restartUart() {
    uart.end();
    rxLen = 0;
    uart.begin(BAUD_RATES[baudIndex], SERIAL_8N1, LILKA_P4, LILKA_P3);
}

// CRC8/DVB-S2 — used by the CRSF protocol
static uint8_t crsf_crc8(const uint8_t* data, int len) {
    uint8_t crc = 0;
    for (int i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++)
            crc = (crc & 0x80) ? ((crc << 1) ^ 0xD5) : (crc << 1);
    }
    return crc;
}

void EdgeTXApp::pollUart() {
    while (uart.available()) {
        uint8_t b = (uint8_t)uart.read();

        if (rxLen == 0 && b != EDGETX_CRSF_SYNC)
            continue;

        if (rxLen < EDGETX_CRSF_MAX_FRAME) {
            rxBuf[rxLen++] = b;
        } else {
            rxLen = 0;
            continue;
        }

        if (rxLen < 2)
            continue;

        int frameLen = (int)rxBuf[1] + 2;
        if (frameLen < 4 || frameLen > EDGETX_CRSF_MAX_FRAME) {
            rxLen = 0;
            continue;
        }

        if (rxLen >= frameLen) {
            parseCrsfFrame();
            rxLen = 0;
        }
    }
}

bool EdgeTXApp::parseCrsfFrame() {
    int frameLen = (int)rxBuf[1] + 2;
    if (rxBuf[2] != EDGETX_CRSF_RC_TYPE)
        return false;

    // CRC covers type byte through last payload byte, not the CRC byte itself
    if (crsf_crc8(rxBuf + 2, frameLen - 3) != rxBuf[frameLen - 1])
        return false;

    // Unpack 16 channels × 11 bits from 22-byte payload at rxBuf[3]
    const uint8_t* p = rxBuf + 3;
    channels[0]  = ((uint16_t)p[0]        | ((uint16_t)p[1]  << 8))                               & 0x7FF;
    channels[1]  = ((uint16_t)p[1]  >> 3  | ((uint16_t)p[2]  << 5))                               & 0x7FF;
    channels[2]  = ((uint16_t)p[2]  >> 6  | ((uint16_t)p[3]  << 2)  | ((uint16_t)p[4]  << 10))   & 0x7FF;
    channels[3]  = ((uint16_t)p[4]  >> 1  | ((uint16_t)p[5]  << 7))                               & 0x7FF;
    channels[4]  = ((uint16_t)p[5]  >> 4  | ((uint16_t)p[6]  << 4))                               & 0x7FF;
    channels[5]  = ((uint16_t)p[6]  >> 7  | ((uint16_t)p[7]  << 1)  | ((uint16_t)p[8]  << 9))    & 0x7FF;
    channels[6]  = ((uint16_t)p[8]  >> 2  | ((uint16_t)p[9]  << 6))                               & 0x7FF;
    channels[7]  = ((uint16_t)p[9]  >> 5  | ((uint16_t)p[10] << 3))                               & 0x7FF;
    channels[8]  = ((uint16_t)p[11]       | ((uint16_t)p[12] << 8))                               & 0x7FF;
    channels[9]  = ((uint16_t)p[12] >> 3  | ((uint16_t)p[13] << 5))                               & 0x7FF;
    channels[10] = ((uint16_t)p[13] >> 6  | ((uint16_t)p[14] << 2)  | ((uint16_t)p[15] << 10))   & 0x7FF;
    channels[11] = ((uint16_t)p[15] >> 1  | ((uint16_t)p[16] << 7))                               & 0x7FF;
    channels[12] = ((uint16_t)p[16] >> 4  | ((uint16_t)p[17] << 4))                               & 0x7FF;
    channels[13] = ((uint16_t)p[17] >> 7  | ((uint16_t)p[18] << 1)  | ((uint16_t)p[19] << 9))    & 0x7FF;
    channels[14] = ((uint16_t)p[19] >> 2  | ((uint16_t)p[20] << 6))                               & 0x7FF;
    channels[15] = ((uint16_t)p[20] >> 5  | ((uint16_t)p[21] << 3))                               & 0x7FF;
    return true;
}

void EdgeTXApp::drawChannelRow(int idx, int chanIdx, int rowY, int rowH) {
    const int margin = 8;
    const int barH   = 20;
    const int barW   = canvas->width() - margin * 2;
    const int barY   = rowY + rowH - barH - 10;

    uint16_t val = channels[chanIdx];

    if (idx > 0)
        canvas->drawLine(0, rowY, canvas->width(), rowY, 0x2104);

    canvas->setTextColor(lilka::colors::White);
    canvas->setCursor(margin, rowY + 20);
    canvas->print(StringFormat("CH%2d", chanIdx + 1));

    canvas->setTextColor(lilka::colors::Mint);
    canvas->setCursor(52, rowY + 20);
    canvas->print(StringFormat("%4d", val));

    // Bar outline
    canvas->drawRect(margin, barY, barW, barH, 0x39E7);

    // Fill proportional to channel value
    int fillW = (int)((long)(val - EDGETX_CH_MIN) * (barW - 4)) / (EDGETX_CH_MAX - EDGETX_CH_MIN);
    if (fillW < 0) fillW = 0;
    if (fillW > barW - 4) fillW = barW - 4;
    canvas->fillRect(margin + 2, barY + 2, fillW, barH - 4, lilka::colors::Arylide_yellow);

    // Center-position tick
    int midX = margin + (barW - 4) / 2 + 2;
    canvas->drawLine(midX, barY, midX, barY + barH - 1, lilka::colors::Chrome_yellow);
}

void EdgeTXApp::showChannels() {
    const int totalPages = (EDGETX_CHANNEL_COUNT + EDGETX_CHANNELS_PAGE - 1) / EDGETX_CHANNELS_PAGE;
    const int headerH    = 32;
    const int footerH    = 20;
    const int rowH       = (canvas->height() - headerH - footerH) / EDGETX_CHANNELS_PAGE;

    while (true) {
        pollUart();

        lilka::State state = lilka::controller.getState();
        if (state.b.justPressed) {
            viewState = VIEW_CONFIG;
            return;
        }
        if (state.right.justPressed || state.down.justPressed)
            channelPage = (channelPage + 1) % totalPages;
        if (state.left.justPressed || state.up.justPressed)
            channelPage = (channelPage - 1 + totalPages) % totalPages;

        canvas->fillScreen(lilka::colors::Black);

        int firstCh = channelPage * EDGETX_CHANNELS_PAGE + 1;
        int lastCh  = firstCh + EDGETX_CHANNELS_PAGE - 1;
        if (lastCh > EDGETX_CHANNEL_COUNT) lastCh = EDGETX_CHANNEL_COUNT;

        canvas->setTextColor(lilka::colors::Mint);
        canvas->setCursor(8, 18);
        canvas->print(StringFormat(
            "EdgeTX  CH%d-%d  [%d/%d]  %s",
            firstCh, lastCh,
            channelPage + 1, totalPages,
            BAUD_LABELS[baudIndex]
        ));

        for (int i = 0; i < EDGETX_CHANNELS_PAGE; i++) {
            int chanIdx = channelPage * EDGETX_CHANNELS_PAGE + i;
            if (chanIdx >= EDGETX_CHANNEL_COUNT) break;
            drawChannelRow(i, chanIdx, headerH + i * rowH, rowH);
        }

        canvas->setTextColor(0x7BEF);
        canvas->setCursor(8, canvas->height() - 6);
        canvas->print("B:Config   </> Page");

        queueDraw();
    }
}

void EdgeTXApp::showConfig() {
    lilka::Menu menu("EdgeTX Config");
    menu.addActivationButton(K_BTN_BACK);

    for (int i = 0; i < EDGETX_BAUD_COUNT; i++)
        menu.addItem(BAUD_LABELS[i], nullptr, lilka::colors::White, (i == baudIndex) ? "*" : "");

    while (!menu.isFinished()) {
        menu.update();
        menu.draw(canvas);
        queueDraw();
    }

    if (menu.getButton() == K_BTN_BACK)
        return;

    baudIndex = menu.getCursor();
    saveSettings();
    restartUart();
    viewState = VIEW_CHANNELS;
}

void EdgeTXApp::run() {
    loadSettings();
    restartUart();

    while (true) {
        if (viewState == VIEW_CONFIG) {
            showConfig();
            if (viewState == VIEW_CONFIG)
                return;
        } else {
            showChannels();
        }
    }
}
