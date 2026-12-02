#pragma once

#include <imgui.h>

#include <string>

// PanPilot design language for the IMU viewer.
//
// Token values and rules follow the PanPilot design system, but this module is
// self-contained: the viewer does not link to, read from or depend on PanPilot.
// The rules it keeps:
//   - colour carries state and nothing else: panels stay neutral, and green,
//     amber and red mean running, busy and failed wherever they appear
//   - state is always a dot plus a word, never colour alone
//   - Archivo for display, Inter for running text, IBM Plex Mono for readings
//     and identifiers; weight comes from loading the right cut, never a fake bold
//   - light and dark are two complete token sets
namespace theme {

enum class Mode  { Dark, Light };
enum class State { Idle, Running, Waiting, Error };

struct Palette {
    ImVec4 canvas, surface, surface2, border, border2;
    ImVec4 text, text2, text3, text4;
    ImVec4 accent, accentSoft, onAccent;
    ImVec4 barBg, barText, barText2, barText3, barAccent;
    ImVec4 running, waiting, error, idle;
    ImVec4 viewport;   // 3D view background
};

struct Fonts {
    ImFont* body       = nullptr;  // Inter 400
    ImFont* bodyMedium = nullptr;  // Inter 500: buttons
    ImFont* small      = nullptr;  // Inter 400, small: captions
    ImFont* title      = nullptr;  // Archivo 600: card titles
    ImFont* wordmark   = nullptr;  // Archivo 700: header band
    ImFont* mono       = nullptr;  // IBM Plex Mono 400: readings
    ImFont* monoSmall  = nullptr;  // IBM Plex Mono 500, small: keys, chips
    ImFont* monoValue  = nullptr;  // IBM Plex Mono 600, large: tile values
};

// Loads the embedded fonts at `uiScale` and applies sizes and colours.
// Call once after ImGui::CreateContext() and before the first NewFrame().
// On failure ImGui keeps its default font and `err` says why.
bool init(Mode mode, float uiScale, std::string& err);

void  setMode(Mode mode);   // live switch: colours only
Mode  mode();
float scale();
float px(float v);          // v scaled for the display

const Palette& pal();
const Fonts&   fonts();

ImU32  u32(const ImVec4& c, float alphaMul = 1.0f);
ImVec4 mix(const ImVec4& a, const ImVec4& b, float t);
ImVec4 stateColor(State s);

// Uppercase, letter-spaced label (keys, table heads). ASCII text only.
void  label(const char* text, const ImVec4& color, ImFont* font = nullptr, float trackingEm = 0.08f);
void  labelAt(ImDrawList* dl, ImVec2 pos, const char* text, const ImVec4& color,
              ImFont* font = nullptr, float trackingEm = 0.08f);
float labelWidth(const char* text, ImFont* font = nullptr, float trackingEm = 0.08f);

// Neutral card: optional mono number, Archivo title, and on the right either
// a state chip or a mono note. Always pair with endCard(). height <= 0 sizes
// the card to its content.
void beginCard(const char* id, const char* number, const char* title,
               const State* state = nullptr, const char* stateWord = nullptr,
               float height = 0.0f, const char* note = nullptr);
void endCard();

// Pill: coloured dot plus an uppercase word. `onBand` picks colours that read
// on the dark header band in both themes.
void  chip(State s, const char* word, bool onBand = false);
float chipWidth(const char* word);
float chipHeight();

bool primaryButton(const char* label, const ImVec2& size = ImVec2(-FLT_MIN, 0.0f));

// Key/value reading: small mono key, mono value.
void pair(const char* key, const char* fmt, ...) IM_FMTARGS(2);

// Small label above a form control.
void fieldLabel(const char* text);

// Stat tile: key, large mono value, optional caption.
void tile(const char* key, const char* value, const char* caption, float width);

}  // namespace theme
