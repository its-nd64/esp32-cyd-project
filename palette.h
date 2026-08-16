#pragma once
#include <cstdint>

// 4bpp sprite palette: 16 slots max. At 4bpp, TFT_eSPI sprites don't
// auto-quantize RGB565 like 8bpp does -- every color argument passed to a
// drawing/log call is a palette INDEX, looked up through this table.
// Consolidated from the old project's color legend + this project's newer
// colors per explicit merge decisions (see chat).
enum PaletteColor : uint8_t {
	PAL_BLACK = 0,      // background
	PAL_WHITE,          // text/borders, selected highlight, PCAP saved/handshake captured
	PAL_DARKGREY,       // ignored/unselected UI, verbose debug lines
	PAL_RED,            // no-SD/init-fail, deauth/dropped, hop-paused border
	PAL_ORANGE,         // auth/assoc/reassoc, M3-without-M2 warning
	PAL_GOLD,           // EAPOL exchange, stat bar
	PAL_CYAN,           // open AP, probe request
	PAL_MUTED,          // probe response
	PAL_OLIVE,          // AP mixed WPA2+3 beacons
	PAL_YELLOW,         // AP WPA3-only beacon, EP: label
	PAL_BLUEGREY,       // AP WPA2
	PAL_GREEN,          // SD found/inserted
	PAL_GREENYELLOW,    // good RSSI/score, whitelisted, STA added, Da: label
	PAL_LABEL_PKT,      // Pkt: stat label
	PAL_LABEL_BE,       // Be: stat label
	PAL_LABEL_BA,       // Ba:/De: stat label
	PAL_COUNT
};

uint16_t paletteRGB565[PAL_COUNT] = {
	0x0000, // PAL_BLACK
	0xFFFF, // PAL_WHITE
	0x7BEF, // PAL_DARKGREY
	0xF800, // PAL_RED
	0xFDA0, // PAL_ORANGE
	0xFEA0, // PAL_GOLD
	0x07FF, // PAL_CYAN
	0x867D, // PAL_MUTED
	0x87E0, // PAL_OLIVE
	0xFFE0, // PAL_YELLOW
	0xCF7B, // PAL_BLUEGREY
	0x07E0, // PAL_GREEN
	0xAFE5, // PAL_GREENYELLOW
	0xD69A, // PAL_LABEL_PKT
	0xA7FF, // PAL_LABEL_BE
	0xF410, // PAL_LABEL_BA
};

// Precomputed: which slots need white text on top of them vs black, for
// contrastColor(). Computed once from the canonical RGB565 above (luminance
// formula matching the project's original contrastColor()) rather than at
// runtime, since the palette is fixed.
inline bool palIsDarkBg(PaletteColor c) {
	switch (c) {
		case PAL_BLACK: case PAL_DARKGREY: case PAL_RED: return true;
		default: return false;
	}
}
