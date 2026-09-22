// Stock Seeed_GFX ePaper HelloWorld reference, used ONLY to confirm the panel
// can refresh at all (isolates our firmware from a hardware/setup problem).
// Built via `pio run -e hello`.
#ifdef SIM_HELLO

#include "TFT_eSPI.h"

#ifdef EPAPER_ENABLE
EPaper epaper;
#endif

void setup()
{
    Serial0.begin(115200);
    Serial0.println("[hello] stock reference starting");
#ifdef EPAPER_ENABLE
    epaper.begin();
    epaper.fillScreen(TFT_WHITE);

    epaper.fillCircle(25, 25, 15, TFT_BLACK);
    epaper.fillRect(epaper.width() - 40, 10, 30, 30, TFT_RED);

    for (int i = 0; i < epaper.height() / 80; i++) {
        epaper.setTextSize(i + 1);
        epaper.drawLine(10, 70 + 60 * i, epaper.width() - 10, 70 + 60 * i, TFT_BLACK);
        epaper.drawString("Hello ePaper", 10, 80 + 60 * i);
    }

    uint32_t t = millis();
    epaper.update();
    Serial0.printf("[hello] update() returned in %lu ms\n",
                   (unsigned long)(millis() - t));
#endif
    Serial0.println("[hello] done");
}

void loop() {}

#endif // SIM_HELLO
