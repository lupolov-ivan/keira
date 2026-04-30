#pragma once

#include "keira/app.h"
#include "keira/keira.h"
#include <HardwareSerial.h>

#define EDGETX_CHANNEL_COUNT  16
#define EDGETX_CHANNELS_PAGE  4
#define EDGETX_BAUD_COUNT     6
#define EDGETX_CRSF_SYNC      0xC8
#define EDGETX_CRSF_RC_TYPE   0x16
#define EDGETX_CRSF_MAX_FRAME 64
#define EDGETX_CH_MIN         172
#define EDGETX_CH_MID         992
#define EDGETX_CH_MAX         1811

class EdgeTXApp : public App {
public:
    EdgeTXApp();

private:
    enum ViewState { VIEW_CONFIG, VIEW_CHANNELS };

    static const uint32_t BAUD_RATES[EDGETX_BAUD_COUNT];
    static const char* const BAUD_LABELS[EDGETX_BAUD_COUNT];

    ViewState viewState = VIEW_CONFIG;
    int baudIndex = 2;
    int channelPage = 0;
    uint16_t channels[EDGETX_CHANNEL_COUNT];

    HardwareSerial uart;
    uint8_t rxBuf[EDGETX_CRSF_MAX_FRAME];
    int rxLen = 0;

    void loadSettings();
    void saveSettings();
    void restartUart();
    void showConfig();
    void showChannels();
    void pollUart();
    bool parseCrsfFrame();
    void drawChannelRow(int idx, int chanIdx, int rowY, int rowH);

    void run() override;
};
