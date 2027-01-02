#pragma once
#include "display_core.h"
#include "display_screens.h"
#include "tech.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "lan_clients.h"

extern uint8_t apTargetCount;
bool isApTarget(const Mac &mac);

bool extrasApsOpen = false;

bool extrasApScanComplete = false;
int extrasApScroll = 0;
int extrasApTotal = 0;
int extrasConnectBoxX = 0, extrasConnectBoxY = 0, extrasConnectBoxW = 0, extrasConnectBoxH = 0;
int extrasListX = 0, extrasListY = 0, extrasListW = 0, extrasListH = 0;
#define EXTRAS_LIST_ROW_H 14
#define EXTRAS_AP_ROW_H 21
int extrasListVisibleRows = 1;

bool findExtrasConnectBoxAt(int x, int y) {
	return extrasConnectBoxW > 0 && x >= extrasConnectBoxX && x < extrasConnectBoxX + extrasConnectBoxW &&
	       y >= extrasConnectBoxY && y < extrasConnectBoxY + extrasConnectBoxH;
}

bool findExtrasListAt(int x, int y) {
	return extrasApsOpen && extrasListW > 0 && x >= extrasListX && x < extrasListX + extrasListW &&
	       y >= extrasListY && y < extrasListY + extrasListH;
}

bool findExtrasListRowAt(int x, int y, int &outIdx) {
	if (!findExtrasListAt(x, y)) return false;
	int row = (y - (extrasListY + 2)) / EXTRAS_AP_ROW_H;
	if (row < 0 || row >= extrasListVisibleRows) return false;
	int idx = extrasApScroll + row;
	if (idx < 0 || idx >= extrasApTotal) return false;
	outIdx = idx;
	return true;
}

bool extrasTargetsOpen = false;
int extrasTargetScroll = 0;
int extrasTargetTotal = 0;
int extrasTargetBoxX = 0, extrasTargetBoxY = 0, extrasTargetBoxW = 0, extrasTargetBoxH = 0;
int extrasTargetListX = 0, extrasTargetListY = 0, extrasTargetListW = 0, extrasTargetListH = 0;
int extrasTargetListVisibleRows = 1;

bool findExtrasTargetBoxAt(int x, int y) {
	return extrasTargetBoxW > 0 && x >= extrasTargetBoxX && x < extrasTargetBoxX + extrasTargetBoxW &&
	       y >= extrasTargetBoxY && y < extrasTargetBoxY + extrasTargetBoxH;
}

bool findExtrasTargetListAt(int x, int y) {
	return extrasTargetsOpen && extrasTargetListW > 0 && x >= extrasTargetListX && x < extrasTargetListX + extrasTargetListW &&
	       y >= extrasTargetListY && y < extrasTargetListY + extrasTargetListH;
}

bool findExtrasTargetListRowAt(int x, int y, int &outIdx) {
	if (!findExtrasTargetListAt(x, y)) return false;
	int row = (y - (extrasTargetListY + 2)) / EXTRAS_AP_ROW_H;
	if (row < 0 || row >= extrasTargetListVisibleRows) return false;
	int idx = extrasTargetScroll + row;
	if (idx < 0 || idx >= extrasTargetTotal) return false;
	outIdx = idx;
	return true;
}

enum ExtrasConnState { EXTRAS_CONN_IDLE, EXTRAS_CONN_CONNECTING, EXTRAS_CONN_CONNECTED };
ExtrasConnState extrasConnState = EXTRAS_CONN_IDLE;
Mac extrasConnMac;
char extrasConnSsid[10] = "";
char extrasConnIp[16] = "";
uint8_t extrasConnChannel = 0;
char extrasApPassword[65] = "";

extern uint8_t gateway_ip[4];
extern bool got_gateway;

bool extrasKeyboardOpen = false;
bool extrasKbShift = false;
bool extrasKbSymbols = false;
Mac extrasKbTargetMac;
char extrasKbTargetSsid[33] = {0};
uint8_t extrasKbTargetChannel = 0;
char extrasKbBuffer[65] = "";
int extrasKbLen = 0;

enum KbPurpose { KB_PURPOSE_PASSWORD, KB_PURPOSE_LOOP1OPT, KB_PURPOSE_LOOP2OPT };
KbPurpose kbPurpose = KB_PURPOSE_PASSWORD;
int loop1option = 0;
int loop2option = 0;

#define KB_LOG_MAX 4
#define KB_LOG_LINE_MAX 48
char kbLogLines[KB_LOG_MAX][KB_LOG_LINE_MAX];
int kbLogCount = 0;

void kbLogClear() {
	kbLogCount = 0;
}

void kbLogAdd(const char *msg) {
	if (kbLogCount < KB_LOG_MAX) {
		strncpy(kbLogLines[kbLogCount], msg, KB_LOG_LINE_MAX - 1);
		kbLogLines[kbLogCount][KB_LOG_LINE_MAX - 1] = 0;
		kbLogCount++;
	} else {
		for (int i = 1; i < KB_LOG_MAX; i++) strncpy(kbLogLines[i - 1], kbLogLines[i], KB_LOG_LINE_MAX);
		strncpy(kbLogLines[KB_LOG_MAX - 1], msg, KB_LOG_LINE_MAX - 1);
		kbLogLines[KB_LOG_MAX - 1][KB_LOG_LINE_MAX - 1] = 0;
	}
}

struct KbKey { const char *label; char ch; int8_t special; };

static const KbKey kbLowerRow0[] = {{"1",'1',0},{"2",'2',0},{"3",'3',0},{"4",'4',0},{"5",'5',0},{"6",'6',0},{"7",'7',0},{"8",'8',0},{"9",'9',0},{"0",'0',0}};
static const KbKey kbLowerRow1[] = {{"q",'q',0},{"w",'w',0},{"e",'e',0},{"r",'r',0},{"t",'t',0},{"y",'y',0},{"u",'u',0},{"i",'i',0},{"o",'o',0},{"p",'p',0}};
static const KbKey kbLowerRow2[] = {{"a",'a',0},{"s",'s',0},{"d",'d',0},{"f",'f',0},{"g",'g',0},{"h",'h',0},{"j",'j',0},{"k",'k',0},{"l",'l',0}};
static const KbKey kbLowerRow3[] = {{"Shift",0,1},{"z",'z',0},{"x",'x',0},{"c",'c',0},{"v",'v',0},{"b",'b',0},{"n",'n',0},{"m",'m',0},{"Bksp",0,2}};
static const KbKey kbLowerRow4[] = {{"Sym",0,3},{"Cancel",0,6},{"Space",' ',4},{"Connect",0,5}};

static const KbKey kbSymRow0[] = {{"!",'!',0},{"@",'@',0},{"#",'#',0},{"$",'$',0},{"%",'%',0},{"^",'^',0},{"&",'&',0},{"*",'*',0},{"(",'(',0},{")",')',0}};
static const KbKey kbSymRow1[] = {{"-",'-',0},{"_",'_',0},{"=",'=',0},{"+",'+',0},{"[",'[',0},{"]",']',0},{"{",'{',0},{"}",'}',0}};
static const KbKey kbSymRow2[] = {{";",';',0},{":",':',0},{"'",'\'',0},{"\"",'"',0},{",",',',0},{".",'.',0},{"/",'/',0},{"\\",'\\',0}};
static const KbKey kbSymRow3[] = {{"~",'~',0},{"`",'`',0},{"<",'<',0},{">",'>',0},{"?",'?',0},{"Bksp",0,2}};
static const KbKey kbSymRow4[] = {{"ABC",0,3},{"Cancel",0,6},{"Space",' ',4},{"Connect",0,5}};

struct KbRow { const KbKey *keys; int count; };
#define KB_ROW(a) { a, (int)(sizeof(a) / sizeof(a[0])) }
#define KB_LAYOUT_ROWS 5

static const KbRow kbLayoutLower[KB_LAYOUT_ROWS] = {
	KB_ROW(kbLowerRow0), KB_ROW(kbLowerRow1), KB_ROW(kbLowerRow2), KB_ROW(kbLowerRow3), KB_ROW(kbLowerRow4),
};

static const KbRow kbLayoutSymbols[KB_LAYOUT_ROWS] = {
	KB_ROW(kbSymRow0), KB_ROW(kbSymRow1), KB_ROW(kbSymRow2), KB_ROW(kbSymRow3), KB_ROW(kbSymRow4),
};

static const KbKey kbNumRow0[] = {{"1",'1',0},{"2",'2',0},{"3",'3',0}};
static const KbKey kbNumRow1[] = {{"4",'4',0},{"5",'5',0},{"6",'6',0}};
static const KbKey kbNumRow2[] = {{"7",'7',0},{"8",'8',0},{"9",'9',0}};
static const KbKey kbNumRow3[] = {{"Bksp",0,2},{"0",'0',0},{"Cancel",0,6}};
static const KbKey kbNumRow4[] = {{"Set",0,5}};

static const KbRow kbLayoutNumeric[KB_LAYOUT_ROWS] = {
	KB_ROW(kbNumRow0), KB_ROW(kbNumRow1), KB_ROW(kbNumRow2), KB_ROW(kbNumRow3), KB_ROW(kbNumRow4),
};

#define KB_MAX_ROWS 5
#define KB_MAX_COLS 11
int kbKeyX[KB_MAX_ROWS][KB_MAX_COLS], kbKeyY[KB_MAX_ROWS][KB_MAX_COLS], kbKeyW[KB_MAX_ROWS][KB_MAX_COLS], kbKeyH[KB_MAX_ROWS][KB_MAX_COLS];
int kbRowCount = 0, kbColCount[KB_MAX_ROWS] = {0};
int kbFieldX = 0, kbFieldY = 0, kbFieldW = 0, kbFieldH = 0;

bool findKbFieldAt(int x, int y) {
	return x >= kbFieldX && x < kbFieldX + kbFieldW && y >= kbFieldY && y < kbFieldY + kbFieldH;
}

char kbShiftedChar(char ch) {
	if (ch >= 'a' && ch <= 'z') return ch - 'a' + 'A';
	static const char numShiftMap[10] = {')', '!', '@', '#', '$', '%', '^', '&', '*', '('};
	if (ch >= '0' && ch <= '9') return numShiftMap[ch - '0'];
	return ch;
}

bool findKbKeyAt(int x, int y, int &outRow, int &outCol) {
	for (int r = 0; r < kbRowCount; r++) {
		for (int c = 0; c < kbColCount[r]; c++) {
			if (kbKeyW[r][c] <= 0) continue;
			if (x >= kbKeyX[r][c] && x < kbKeyX[r][c] + kbKeyW[r][c] &&
				y >= kbKeyY[r][c] && y < kbKeyY[r][c] + kbKeyH[r][c]) {
				outRow = r; outCol = c;
				return true;
			}
		}
	}
	return false;
}

void drawKbField() {
	sprite.fillRect(kbFieldX, kbFieldY, kbFieldW, kbFieldH, TFT_BLACK);
	sprite.drawRoundRect(kbFieldX, kbFieldY, kbFieldW, kbFieldH, 3, TFT_DARKGREY);
	sprite.setTextSize(1);
	sprite.setTextDatum(TL_DATUM);
	sprite.setTextColor(TFT_WHITE);
	sprite.setCursor(kbFieldX + 4, kbFieldY + 4);
	const char *shown = extrasKbBuffer;
	while (sprite.textWidth(shown) > kbFieldW - 12) shown++;
	sprite.print(shown);
	int curX = kbFieldX + 4 + sprite.textWidth(shown);
	sprite.fillRect(curX, kbFieldY + 3, 2, kbFieldH - 6, TFT_WHITE);
}

void kbFieldRefresh() {
	if (!xSemaphoreTake(drawSemaphore, 5000)) return;
	drawKbField();
	sprite.pushSprite(kbFieldX, kbFieldY, kbFieldX, kbFieldY, kbFieldW, kbFieldH);
	xSemaphoreGive(drawSemaphore);
}

void drawExtrasKeyboard() {
	const KbRow *layout = kbPurpose != KB_PURPOSE_PASSWORD ? kbLayoutNumeric : (extrasKbSymbols ? kbLayoutSymbols : kbLayoutLower);
	const uint16_t ACCENT = TFT_ORANGE;

	sprite.setTextSize(1);
	sprite.setTextDatum(TL_DATUM);
	sprite.setTextColor(TFT_WHITE);
	sprite.setCursor(4, 4);
	if (kbPurpose == KB_PURPOSE_LOOP1OPT) sprite.print(loop1r_option_text);
	else if (kbPurpose == KB_PURPOSE_LOOP2OPT) sprite.print(loop2r_option_text);
	else sprite.printf("Password: %s", extrasKbTargetSsid);

	int fieldX = 4, fieldY = 16, fieldW = tft.width() - 8, fieldH = 16;
	kbFieldX = fieldX; kbFieldY = fieldY; kbFieldW = fieldW; kbFieldH = fieldH;
	drawKbField();

	int logX = fieldX, logY = fieldY + fieldH + 3, logW = fieldW, logH = 36;
	sprite.drawRoundRect(logX, logY, logW, logH, 3, TFT_DARKGREY);
	int logLineH = 8;
	int logMaxLines = (logH - 4) / logLineH;
	int logShown = min(kbLogCount, logMaxLines);
	for (int i = 0; i < logShown; i++) {
		const char *line = kbLogLines[kbLogCount - logShown + i];
		sprite.setTextColor(i == logShown - 1 ? TFT_WHITE : TFT_LIGHTGREY);
		sprite.setCursor(logX + 3, logY + 2 + i * logLineH);
		sprite.print(line);
	}

	int top = logY + logH + 4;
	int rows = KB_LAYOUT_ROWS;
	int rowH = (tft.height() - top) / rows;
	kbRowCount = rows;

	for (int r = 0; r < rows; r++) {
		const KbRow &row = layout[r];
		int cols = row.count;
		kbColCount[r] = cols;
		int slots = 0;
		for (int i = 0; i < cols; i++) slots += (row.keys[i].special != 0) ? 2 : 1;
		int usableW = tft.width() - 4;
		int slotW = usableW / slots;
		int y = top + r * rowH;
		int x = 2;
		for (int c = 0; c < cols; c++) {
			const KbKey &k = row.keys[c];
			int mySlots = (k.special != 0) ? 2 : 1;
			int w = (c == cols - 1) ? (usableW + 2 - x) : slotW * mySlots;
			kbKeyX[r][c] = x; kbKeyY[r][c] = y; kbKeyW[r][c] = w; kbKeyH[r][c] = rowH;
			bool active = (k.special == 1 && extrasKbShift);
			sprite.drawRoundRect(x, y, w, rowH - 2, 2, active ? ACCENT : TFT_DARKGREY);
			sprite.setTextDatum(MC_DATUM);
			sprite.setTextColor(k.special == 5 ? TFT_GREENYELLOW : k.special == 6 ? TFT_RED : TFT_WHITE);
			if (k.special == 0) {
				char disp[2];
				char ch = extrasKbShift ? kbShiftedChar(k.ch) : k.ch;
				disp[0] = ch; disp[1] = 0;
				sprite.drawString(disp, x + w / 2, y + (rowH - 2) / 2 + 1);
			} else {
				sprite.drawString(k.label, x + w / 2, y + (rowH - 2) / 2 + 1);
			}
			sprite.setTextDatum(TL_DATUM);
			x += w;
		}
	}
}

#define LAN_ROW_H 12

int lanScroll = 0;
int lanVisibleRows = 1;
bool extrasClientsOpen = false;
UiRect extrasLeftSection, extrasRightSection, clientListBtnRect, loopBtnRect, lanScanRect;
UiRect loop2lBtnRect, loop3lBtnRect, loop4lBtnRect, loop5lBtnRect, loop6lBtnRect, loop7lBtnRect;

volatile bool loop1lActive = false;
volatile bool loop2lActive = false;
volatile bool loop3lActive = false;
volatile bool loop4lActive = false;
volatile bool loop5lActive = false;
volatile bool loop6lActive = false;
volatile bool loop7lActive = false;
volatile bool loop1rActive = false;
UiRect offlineLoopBtnRect;
volatile bool e1_enable = false;
UiRect e1BtnRect;
volatile bool loop2_active = false;
UiRect loop2BtnRect;

#define LOOPCFG_SAVE_DELAY_MS 3000
volatile bool loopCfgDirty = false;
unsigned long loopCfgChangedAt = 0;

inline void saveLoopConfig() {
	nvs_handle_t h;
	if (nvs_open("loopcfg", NVS_READWRITE, &h) != ESP_OK) return;
	nvs_set_i32(h, "loop1opt", loop1option);
	nvs_set_i32(h, "loop2opt", loop2option);
	nvs_set_u8(h, "offLoop", loop1rActive ? 1 : 0);
	nvs_set_u8(h, "e1en", e1_enable ? 1 : 0);
	nvs_set_u8(h, "loop2act", loop2_active ? 1 : 0);
	nvs_commit(h);
	nvs_close(h);
}

inline void loadLoopConfig() {
	nvs_handle_t h;
	if (nvs_open("loopcfg", NVS_READONLY, &h) != ESP_OK) return;
	int32_t iv;
	uint8_t v;
	if (nvs_get_i32(h, "loop1opt", &iv) == ESP_OK) loop1option = iv;
	if (nvs_get_i32(h, "loop2opt", &iv) == ESP_OK) loop2option = iv;
	if (nvs_get_u8(h, "offLoop", &v) == ESP_OK) loop1rActive = v;
	if (nvs_get_u8(h, "e1en", &v) == ESP_OK) e1_enable = v;
	if (nvs_get_u8(h, "loop2act", &v) == ESP_OK) loop2_active = v;
	nvs_close(h);
}

inline void loopCfgMarkDirty() {
	loopCfgChangedAt = millis();
	loopCfgDirty = true;
}

inline void loopCfgFlushTick() {
	if (!loopCfgDirty) return;
	if (millis() - loopCfgChangedAt < LOOPCFG_SAVE_DELAY_MS) return;
	loopCfgDirty = false;
	saveLoopConfig();
}

void drawCenteredLines(const char *label, int cx, int cy) {
	const int lineH = 8;
	int lines = 1;
	for (const char *p = label; *p; p++) if (*p == '\n') lines++;
	int y = cy - (lines - 1) * lineH / 2;
	char buf[32];
	const char *start = label;
	while (true) {
		const char *nl = strchr(start, '\n');
		size_t len = nl ? (size_t)(nl - start) : strlen(start);
		if (len > sizeof(buf) - 1) len = sizeof(buf) - 1;
		memcpy(buf, start, len);
		buf[len] = 0;
		sprite.drawString(buf, cx, y);
		if (!nl) break;
		start = nl + 1;
		y += lineH;
	}
}

void drawTextButton(const UiRect &r, const char *label, uint16_t color) {
	const int rad = 5;
	sprite.fillRoundRect(r.x, r.y, r.w, r.h, rad, TFT_BLACK);
	sprite.drawRoundRect(r.x, r.y, r.w, r.h, rad, color);
	sprite.setTextDatum(MC_DATUM);
	sprite.setTextColor(color);
	drawCenteredLines(label, r.x + r.w / 2, r.y + r.h / 2 + 1);
	sprite.setTextDatum(TL_DATUM);
}

const char* lookupVendor(const Mac &mac);

const char* lanMacLabel(const uint8_t raw[6]) {
	Mac mac; memcpy(mac.data(), raw, 6);
	const char *vendor = lookupVendor(mac);
	if (!vendor) return formatMac(mac);
	static char out[24];
	snprintf(out, sizeof(out), "%s:%02X:%02X:%02X", vendor, mac[3], mac[4], mac[5]);
	return out;
}

void drawClientList() {
	sprite.setTextSize(1);
	sprite.setTextDatum(TL_DATUM);
	lanScanRect = { tft.width() - 48, 4, 44, 16 };
	drawTextButton(lanScanRect, lanScanning ? "..." : "Scan", lanScanning ? TFT_YELLOW : TFT_GREENYELLOW);
	sprite.setTextColor(TFT_WHITE);
	sprite.setCursor(6, 8);
	if (lanMutex) xSemaphoreTake(lanMutex, portMAX_DELAY);
	int shownCount = lanClientCount;
	if (lanMutex) xSemaphoreGive(lanMutex);
	if (lanScanning) sprite.printf("Scanning... %d", shownCount);
	else sprite.printf("Clients: %d", shownCount);

	const int top = 24, height = tft.height() - top - (EXTRAS_BTN_H + 4);
	sprite.drawRoundRect(4, top, tft.width() - 8, height, 4, TFT_DARKGREY);

	int innerTop = top + 4;
	if (lanSelfKnown) {
		sprite.setTextColor(TFT_GREEN);
		sprite.setCursor(10, innerTop);
		sprite.printf("%u.%u.%u.%3u  %s",
			lanSelfIp[0], lanSelfIp[1], lanSelfIp[2], lanSelfIp[3], lanMacLabel(lanSelfMac));
		innerTop += LAN_ROW_H;
	}

	lanVisibleRows = max(1, (top + height - 4 - innerTop) / LAN_ROW_H);

	if (lanMutex) xSemaphoreTake(lanMutex, portMAX_DELAY);
	lanScroll = constrain(lanScroll, 0, max(0, lanClientCount - lanVisibleRows));
	if (!lanClientCount) {
		if (lanMutex) xSemaphoreGive(lanMutex);
		sprite.setTextColor(TFT_DARKGREY);
		sprite.setCursor(10, innerTop);
		sprite.print(lanScanning ? "(scanning)" : "(no scan yet)");
		return;
	}
	for (int i = 0; i < lanVisibleRows && lanScroll + i < lanClientCount; i++) {
		const LanClient &c = lanClients[lanScroll + i];
		bool isGateway = lanGatewayKnown && !memcmp(c.ip, lanGatewayIp, 4);
		sprite.setTextColor(isGateway ? TFT_GOLD : TFT_WHITE);
		sprite.setCursor(10, innerTop + i * LAN_ROW_H);
		sprite.printf("%u.%u.%u.%3u  %s", c.ip[0], c.ip[1], c.ip[2], c.ip[3], lanMacLabel(c.mac));
		if (c.os) sprite.printf("  %s", osGuessName(c.os));
		if (c.hostname[0]) sprite.printf("  %s", c.hostname);
	}
	int totalForScrollbar = lanClientCount;
	if (lanMutex) xSemaphoreGive(lanMutex);
	drawScrollbar(innerTop - 1, top + height - 4 - innerTop, totalForScrollbar, lanVisibleRows, lanScroll);
}

#define EXTRAS_ROW_H 14
#define EXTRAS_CONNECT_H 25
#define EXTRAS_ROW_RAD 5
#define EXTRAS_PAD 4
#define EXTRAS_TILE_H 42
#define EXTRAS_TILE_GAP 4

void drawExtrasSectionLabel(int x, int y, const char *label) {
	sprite.setTextDatum(TL_DATUM);
	sprite.setTextColor(COLOR_BLUEGREY);
	sprite.setCursor(x, y);
	sprite.print(label);
}

void drawExtrasHeaderRow(const UiRect &r, const char *label, const char *tail, bool active) {
	const uint16_t ACCENT = TFT_ORANGE;
	const uint16_t TRACK_OFF = TFT_DARKGREY;
	sprite.drawRoundRect(r.x, r.y, r.w, r.h, 4, active ? ACCENT : TRACK_OFF);
	sprite.setTextDatum(TL_DATUM);
	sprite.setTextColor(TFT_WHITE);
	sprite.setCursor(r.x + 8, r.y + (r.h - 8) / 2);
	sprite.print(label);
	sprite.setTextDatum(TR_DATUM);
	sprite.setTextColor(active ? ACCENT : TRACK_OFF);
	sprite.drawString(tail, r.x + r.w - 8, r.y + (r.h - 8) / 2);
	sprite.setTextDatum(TL_DATUM);
}

void drawExtrasHatch(const UiRect &r) {
	const int left = r.x + 1, right = r.x + r.w - 2, top = r.y + 1, bottom = r.y + r.h - 2;
	const int h = bottom - top;
	for (int k = -h; k <= right - left; k += 6) {
		int x0 = left + k, y0 = bottom, x1 = left + k + h, y1 = top;
		if (x0 < left) { y0 -= left - x0; x0 = left; }
		if (x1 > right) { y1 += x1 - right; x1 = right; }
		if (x0 <= x1) sprite.drawLine(x0, y0, x1, y1, TFT_RED);
	}
}

void drawExtrasTile(const UiRect &r, const char *label, bool isToggle, bool value, bool blocked) {
	const uint16_t TRACK_OFF = TFT_DARKGREY;
	const bool lit = isToggle && value;
	if (blocked) drawExtrasHatch(r);
	sprite.drawRoundRect(r.x, r.y, r.w, r.h, EXTRAS_ROW_RAD, lit ? TFT_GOLD : TRACK_OFF);
	sprite.setTextDatum(MC_DATUM);
	sprite.setTextColor(TFT_WHITE);
	if (isToggle) {
		drawCenteredLines(label, r.x + r.w / 2, r.y + r.h / 2);
	} else {
		drawCenteredLines(label, r.x + r.w / 2, r.y + r.h / 2 - 8);
		sprite.setTextColor(TRACK_OFF);
		sprite.drawString(">", r.x + r.w / 2, r.y + r.h - 15);
	}
	sprite.setTextDatum(TL_DATUM);
}

void drawExtrasConnectUI() {
	const uint16_t ACCENT = TFT_ORANGE;
	const uint16_t TRACK_OFF = TFT_DARKGREY;
	const bool connected = extrasConnState == EXTRAS_CONN_CONNECTED;
	if (!connected) extrasClientsOpen = false;
	extrasLeftSection.w = extrasRightSection.w = clientListBtnRect.w = loopBtnRect.w = lanScanRect.w = 0;
	if (extrasClientsOpen) {
		extrasConnectBoxW = 0;
		extrasListW = 0;
		drawClientList();
		return;
	}

	sprite.setTextSize(1);
	sprite.setTextDatum(TL_DATUM);

	const int gap = 6;
	const int halfW = (tft.width() - gap) / 2;
	const int labelY = 4;
	const int boxY = 14;
	const int boxH = tft.height() - (EXTRAS_BTN_H + 4) - boxY;
	const int leftX = 0;
	const int rightX = tft.width() - halfW;
	extrasLeftSection = { leftX, boxY, halfW, boxH };
	extrasRightSection = { rightX, boxY, halfW, boxH };

	drawExtrasSectionLabel(leftX, labelY, "NETWORK");
	drawExtrasSectionLabel(rightX, labelY, "OFFLINE");

	sprite.drawRoundRect(leftX, boxY, halfW, boxH, EXTRAS_ROW_RAD, (connected || extrasApsOpen) ? ACCENT : TRACK_OFF);
	sprite.drawRoundRect(rightX, boxY, halfW, boxH, EXTRAS_ROW_RAD, extrasTargetsOpen ? ACCENT : TRACK_OFF);

	extrasTargetBoxX = rightX + EXTRAS_PAD;
	extrasTargetBoxY = boxY + EXTRAS_PAD;
	extrasTargetBoxW = halfW - EXTRAS_PAD * 2;
	extrasTargetBoxH = EXTRAS_CONNECT_H;
	{
		char label[20];
		snprintf(label, sizeof(label), "Target APs: %u", (unsigned)apTargetCount);
		const char *tail = extrasTargetsOpen ? "v" : ">";
		UiRect thdr = { extrasTargetBoxX, extrasTargetBoxY, extrasTargetBoxW, extrasTargetBoxH };
		drawExtrasHeaderRow(thdr, label, tail, extrasTargetsOpen);
	}

	const int targetContentY = extrasTargetBoxY + extrasTargetBoxH + 4;
	if (extrasTargetsOpen) {
		offlineLoopBtnRect.w = 0;
		e1BtnRect.w = 0;
		loop2BtnRect.w = 0;
		extrasTargetListX = rightX + EXTRAS_PAD;
		extrasTargetListW = halfW - EXTRAS_PAD * 2;
		extrasTargetListY = targetContentY;
		extrasTargetListH = boxY + boxH - EXTRAS_PAD - extrasTargetListY;
		if (extrasTargetListH < EXTRAS_AP_ROW_H) {
			extrasTargetListH = 0;
			extrasTargetListW = 0;
		} else {
			sprite.drawRoundRect(extrasTargetListX, extrasTargetListY, extrasTargetListW, extrasTargetListH, 4, TRACK_OFF);
			extrasTargetListVisibleRows = max(1, (extrasTargetListH - 4) / EXTRAS_AP_ROW_H);
			const int targetMaxChars = max(4, (extrasTargetListW - 20) / 6);

			xSemaphoreTake(apsMutex, portMAX_DELAY);
			extrasTargetTotal = (int)APs.size();
			extrasTargetScroll = constrain(extrasTargetScroll, 0, max(0, extrasTargetTotal - extrasTargetListVisibleRows));
			int ti = 0, tshown = 0;
			for (auto &ap : APs) {
				if (ti++ < extrasTargetScroll) continue;
				if (tshown >= extrasTargetListVisibleRows) break;
				int rowY = extrasTargetListY + 2 + tshown * EXTRAS_AP_ROW_H;
				if (tshown > 0) {
					sprite.drawFastHLine(extrasTargetListX + 6, rowY, extrasTargetListW - 12, TFT_WHITE);
				}
				bool wanted = isApTarget(ap.bssid);
				sprite.setTextColor(wanted ? TFT_GOLD : (!ap.ssid[0] ? TRACK_OFF : TFT_WHITE));
				sprite.setCursor(extrasTargetListX + 6, rowY + 6);
				if (ap.ssid[0]) sprite.printf("%.*s", targetMaxChars, ap.ssid);
				else sprite.print("<hidden>");
				tshown++;
			}
			xSemaphoreGive(apsMutex);

			drawScrollbar(extrasTargetListY, extrasTargetListVisibleRows * EXTRAS_AP_ROW_H, extrasTargetTotal, extrasTargetListVisibleRows, extrasTargetScroll);
		}
	} else {
		extrasTargetListW = 0;

		const int targetTileW = (extrasTargetBoxW - EXTRAS_TILE_GAP) / 2;
		offlineLoopBtnRect = { rightX + EXTRAS_PAD, targetContentY, targetTileW, EXTRAS_TILE_H };
		e1BtnRect = { rightX + EXTRAS_PAD + targetTileW + EXTRAS_TILE_GAP, targetContentY, targetTileW, EXTRAS_TILE_H };
		drawExtrasTile(offlineLoopBtnRect, loop1r_name, true, loop1rActive, apTargetCount == 0);
		drawExtrasTile(e1BtnRect, e1r_name, true, e1_enable, false);

		loop2BtnRect = { rightX + EXTRAS_PAD, targetContentY + EXTRAS_TILE_H + EXTRAS_TILE_GAP, targetTileW, EXTRAS_TILE_H };
		drawExtrasTile(loop2BtnRect, loop2r_name, true, loop2_active, false);
	}

	extrasListW = 0;
	extrasConnectBoxX = leftX + EXTRAS_PAD;
	extrasConnectBoxY = boxY + EXTRAS_PAD;
	extrasConnectBoxW = halfW - EXTRAS_PAD * 2;

	if (connected) {
		extrasApsOpen = false;
		char gwIp[16];
		if (extrasConnIp[0]) snprintf(gwIp, sizeof(gwIp), "%u.%u.%u.%u", gateway_ip[0], gateway_ip[1], gateway_ip[2], gateway_ip[3]);
		else snprintf(gwIp, sizeof(gwIp), "getting IP");
		wifi_ap_record_t info;
		const bool haveInfo = esp_wifi_sta_get_ap_info(&info) == ESP_OK;
		unsigned stations = 0;
		xSemaphoreTake(apsMutex, portMAX_DELAY);
		for (auto &ap : APs) {
			if (ap.bssid == extrasConnMac) { stations = ap.STAs.size(); break; }
		}
		xSemaphoreGive(apsMutex);
		char stats[24];
		if (haveInfo) snprintf(stats, sizeof(stats), "%d dBm  %u STA", info.rssi, stations);
		else snprintf(stats, sizeof(stats), "?  %u STA", stations);

		extrasConnectBoxH = 34;
		sprite.drawRoundRect(extrasConnectBoxX, extrasConnectBoxY, extrasConnectBoxW, extrasConnectBoxH, 4, ACCENT);
		const int tx = extrasConnectBoxX + 8;
		sprite.setTextColor(ACCENT);
		sprite.setCursor(tx, extrasConnectBoxY + 4);
		sprite.print(extrasConnSsid);
		sprite.setTextColor(TFT_WHITE);
		sprite.setCursor(tx, extrasConnectBoxY + 14);
		sprite.print(gwIp);
		sprite.setTextColor(got_gateway ? TFT_GREEN : TRACK_OFF);
		sprite.setCursor(tx + sprite.textWidth(gwIp) + 8, extrasConnectBoxY + 14);
		sprite.print(got_gateway ? "IPv6 OK" : "IPv6 ??");
		sprite.setTextColor(haveInfo ? colorizeRSSI(info.rssi) : TRACK_OFF);
		sprite.setCursor(tx, extrasConnectBoxY + 24);
		sprite.print(stats);
	} else {
		extrasConnectBoxH = EXTRAS_CONNECT_H;
		UiRect hdr = { extrasConnectBoxX, extrasConnectBoxY, extrasConnectBoxW, extrasConnectBoxH };
		drawExtrasHeaderRow(hdr, "Connect to", extrasApsOpen ? "v" : ">", extrasApsOpen);
	}

	const int contentY = extrasConnectBoxY + extrasConnectBoxH + 4;

	if (extrasApsOpen) {
		extrasListX = leftX + EXTRAS_PAD;
		extrasListW = halfW - EXTRAS_PAD * 2;
		extrasListY = contentY;
		extrasListH = boxY + boxH - EXTRAS_PAD - extrasListY;
		if (extrasListH < EXTRAS_AP_ROW_H) {
			extrasListH = 0;
			extrasListW = 0;
			return;
		}
		sprite.drawRoundRect(extrasListX, extrasListY, extrasListW, extrasListH, 4, TRACK_OFF);
		extrasListVisibleRows = max(1, (extrasListH - 4) / EXTRAS_AP_ROW_H);
		const int maxChars = max(4, (extrasListW - 20) / 6);

		if (!extrasApScanComplete) {
			sprite.setTextDatum(BR_DATUM);
			sprite.setTextColor(TFT_YELLOW);
			sprite.drawString("scanning...", extrasListX + extrasListW - 6, extrasListY + extrasListH - 3);
			sprite.setTextDatum(TL_DATUM);
		}

		xSemaphoreTake(apsMutex, portMAX_DELAY);
		extrasApTotal = (int)APs.size();
		extrasApScroll = constrain(extrasApScroll, 0, max(0, extrasApTotal - extrasListVisibleRows));
		int i = 0, shown = 0;
		for (auto &ap : APs) {
			if (i++ < extrasApScroll) continue;
			if (shown >= extrasListVisibleRows) break;
			int rowY = extrasListY + 2 + shown * EXTRAS_AP_ROW_H;
			if (shown > 0) {
				sprite.drawFastHLine(extrasListX + 6, rowY, extrasListW - 12, TFT_WHITE);
			}
			bool isConnTarget = extrasConnState != EXTRAS_CONN_IDLE && ap.bssid == extrasConnMac;
			uint16_t color = !ap.ssid[0] ? TRACK_OFF : isConnTarget ? TFT_YELLOW : TFT_WHITE;
			sprite.setTextColor(color);
			sprite.setCursor(extrasListX + 6, rowY + 6);
			if (ap.ssid[0]) sprite.printf("%.*s", maxChars, ap.ssid);
			else sprite.print("<hidden>");
			shown++;
		}
		xSemaphoreGive(apsMutex);

		drawScrollbar(extrasListY, extrasListVisibleRows * EXTRAS_AP_ROW_H, extrasApTotal, extrasListVisibleRows, extrasApScroll);
		return;
	}

	const int tileW = (halfW - EXTRAS_PAD * 2 - EXTRAS_TILE_GAP) / 2;
	const int col0 = leftX + EXTRAS_PAD;
	const int col1 = col0 + tileW + EXTRAS_TILE_GAP;
	const int leftRows = 4;
	const int leftAvail = (boxY + boxH) - EXTRAS_PAD - contentY;
	const int leftTileH = max(20, (leftAvail - (leftRows - 1) * EXTRAS_TILE_GAP) / leftRows);
	const int row0 = contentY;
	const int row1 = row0 + leftTileH + EXTRAS_TILE_GAP;
	const int row2 = row1 + leftTileH + EXTRAS_TILE_GAP;
	const int row3 = row2 + leftTileH + EXTRAS_TILE_GAP;

	if (lanMutex) xSemaphoreTake(lanMutex, portMAX_DELAY);
	int panelClientCount = lanClientCount;
	if (lanMutex) xSemaphoreGive(lanMutex);

	char clientsLabel[16];
	snprintf(clientsLabel, sizeof(clientsLabel), "STAs: %d", panelClientCount);

	clientListBtnRect = { col0, row0, tileW, leftTileH };
	loopBtnRect = { col1, row0, tileW, leftTileH };
	loop2lBtnRect = { col0, row1, tileW, leftTileH };
	loop3lBtnRect = { col1, row1, tileW, leftTileH };
	loop4lBtnRect = { col0, row2, tileW, leftTileH };
	loop5lBtnRect = { col1, row2, tileW, leftTileH };
	loop6lBtnRect = { col0, row3, tileW, leftTileH };
	loop7lBtnRect = { col1, row3, tileW, leftTileH };
	drawExtrasTile(clientListBtnRect, clientsLabel, true, false, !connected);
	drawExtrasTile(loopBtnRect, loop1l_name, true, loop1lActive, !connected);
	drawExtrasTile(loop2lBtnRect, loop2l_name, true, loop2lActive, !connected);
	char loop3Label[24];
	snprintf(loop3Label, sizeof(loop3Label), "%s %d", loop3l_name, (int)dhcn);
	drawExtrasTile(loop3lBtnRect, loop3Label, true, loop3lActive, !connected);
	drawExtrasTile(loop4lBtnRect, loop4l_name, true, loop4lActive, !connected);
	drawExtrasTile(loop5lBtnRect, loop5l_name, true, loop5lActive, !connected);
	drawExtrasTile(loop6lBtnRect, loop6l_name, true, loop6lActive, !connected);
	drawExtrasTile(loop7lBtnRect, loop7l_name, true, loop7lActive, !connected);
	if (!connected) clientListBtnRect.w = loopBtnRect.w = loop2lBtnRect.w = loop3lBtnRect.w = loop4lBtnRect.w = loop5lBtnRect.w = loop6lBtnRect.w = loop7lBtnRect.w = 0;
}