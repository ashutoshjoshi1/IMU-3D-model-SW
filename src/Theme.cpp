#include "Theme.h"

#include "EmbeddedFonts.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>

namespace theme {
namespace {

ImVec4 hex(unsigned rgb, float a = 1.0f) {
    return ImVec4(static_cast<float>((rgb >> 16) & 0xFF) / 255.0f,
                  static_cast<float>((rgb >>  8) & 0xFF) / 255.0f,
                  static_cast<float>( rgb        & 0xFF) / 255.0f, a);
}

ImVec4 withAlpha(ImVec4 c, float a) { c.w = a; return c; }

// PanPilot tokens, dark set.
Palette darkPalette() {
    Palette p;
    p.canvas     = hex(0x0E1621);
    p.surface    = hex(0x162130);
    p.surface2   = hex(0x1E2B3B);
    p.border     = hex(0x26364A);
    p.border2    = hex(0x33475E);
    p.text       = hex(0xE8EEF5);
    p.text2      = hex(0xB7C4D2);
    p.text3      = hex(0x8797A8);
    p.text4      = hex(0x5F6F80);
    p.accent     = hex(0x68B4EC);
    p.accentSoft = hex(0x14263D);
    p.onAccent   = hex(0x0B1724);
    p.barBg      = hex(0x0B1724);
    p.barText    = hex(0xFFFFFF);
    p.barText2   = hex(0xC4D2DF);
    p.barText3   = hex(0x8AA6C0);
    p.barAccent  = hex(0x8FD0F0);
    p.running    = hex(0x4ADE80);
    p.waiting    = hex(0xFBBF24);
    p.error      = hex(0xF87171);
    p.idle       = hex(0x5F6F80);
    p.viewport   = hex(0x0E1621);
    return p;
}

// PanPilot tokens, light set.
Palette lightPalette() {
    Palette p;
    p.canvas     = hex(0xE6EBF1);
    p.surface    = hex(0xFFFFFF);
    p.surface2   = hex(0xF1F5F9);
    p.border     = hex(0xCFD8E3);
    p.border2    = hex(0xB9C5D3);
    p.text       = hex(0x1B1D21);
    p.text2      = hex(0x4B5259);
    p.text3      = hex(0x6B7280);
    p.text4      = hex(0x9AA1A9);
    p.accent     = hex(0x0B5AA6);
    p.accentSoft = hex(0xE2EBF4);
    p.onAccent   = hex(0xFFFFFF);
    p.barBg      = hex(0x143D68);
    p.barText    = hex(0xFFFFFF);
    p.barText2   = hex(0xD5DDE5);
    p.barText3   = hex(0xA9BFD4);
    p.barAccent  = hex(0x8FD0F0);
    p.running    = hex(0x2E7D4F);
    p.waiting    = hex(0xB8770E);
    p.error      = hex(0xC23B3B);
    p.idle       = hex(0xB4B9BF);
    p.viewport   = hex(0xE6EBF1);
    return p;
}

// The header band is dark in both themes, so its pill always uses the
// dark-theme state colours.
ImVec4 bandStateColor(State s) {
    switch (s) {
        case State::Running: return hex(0x4ADE80);
        case State::Waiting: return hex(0xFBBF24);
        case State::Error:   return hex(0xF87171);
        case State::Idle:    break;
    }
    return hex(0x8AA6C0);
}

Palette g_pal   = darkPalette();
Fonts   g_fonts;
Mode    g_mode  = Mode::Dark;
float   g_scale = 1.0f;

void applySizes(float s) {
    ImGuiStyle& st = ImGui::GetStyle();
    st = ImGuiStyle();
    st.WindowRounding    = 0.0f;
    st.ChildRounding     = 7.0f;
    st.FrameRounding     = 5.0f;
    st.PopupRounding     = 6.0f;
    st.GrabRounding      = 4.0f;
    st.ScrollbarRounding = 6.0f;
    st.TabRounding       = 4.0f;
    st.WindowBorderSize  = 0.0f;
    st.ChildBorderSize   = 1.0f;
    st.FrameBorderSize   = 1.0f;
    st.PopupBorderSize   = 1.0f;
    st.WindowPadding     = ImVec2(14, 12);
    st.FramePadding      = ImVec2(10, 6);
    st.ItemSpacing       = ImVec2(8, 9);
    st.ItemInnerSpacing  = ImVec2(6, 6);
    st.CellPadding       = ImVec2(6, 5);
    st.ScrollbarSize     = 10.0f;
    st.GrabMinSize       = 12.0f;
    st.DisabledAlpha     = 0.45f;
    st.ScaleAllSizes(s);
}

void applyColors(const Palette& p) {
    ImVec4* c = ImGui::GetStyle().Colors;
    const ImVec4 none(0, 0, 0, 0);

    c[ImGuiCol_Text]                  = p.text;
    c[ImGuiCol_TextDisabled]          = p.text3;
    c[ImGuiCol_WindowBg]              = p.canvas;
    c[ImGuiCol_ChildBg]               = p.surface;
    c[ImGuiCol_PopupBg]               = p.surface;
    c[ImGuiCol_Border]                = p.border;
    c[ImGuiCol_BorderShadow]          = none;
    c[ImGuiCol_FrameBg]               = p.surface2;
    c[ImGuiCol_FrameBgHovered]        = mix(p.surface2, p.accent, 0.10f);
    c[ImGuiCol_FrameBgActive]         = mix(p.surface2, p.accent, 0.18f);
    c[ImGuiCol_TitleBg]               = p.barBg;
    c[ImGuiCol_TitleBgActive]         = p.barBg;
    c[ImGuiCol_TitleBgCollapsed]      = p.barBg;
    c[ImGuiCol_MenuBarBg]             = p.surface;
    c[ImGuiCol_ScrollbarBg]           = none;
    c[ImGuiCol_ScrollbarGrab]         = p.border2;
    c[ImGuiCol_ScrollbarGrabHovered]  = mix(p.border2, p.text3, 0.4f);
    c[ImGuiCol_ScrollbarGrabActive]   = p.text3;
    c[ImGuiCol_CheckMark]             = p.accent;
    c[ImGuiCol_SliderGrab]            = p.accent;
    c[ImGuiCol_SliderGrabActive]      = mix(p.accent, p.text, 0.25f);
    c[ImGuiCol_Button]                = p.surface2;
    c[ImGuiCol_ButtonHovered]         = mix(p.surface2, p.accent, 0.14f);
    c[ImGuiCol_ButtonActive]          = mix(p.surface2, p.accent, 0.26f);
    c[ImGuiCol_Header]                = mix(p.surface, p.accent, 0.16f);
    c[ImGuiCol_HeaderHovered]         = mix(p.surface, p.accent, 0.22f);
    c[ImGuiCol_HeaderActive]          = mix(p.surface, p.accent, 0.30f);
    c[ImGuiCol_Separator]             = p.border;
    c[ImGuiCol_SeparatorHovered]      = p.border2;
    c[ImGuiCol_SeparatorActive]       = p.accent;
    c[ImGuiCol_ResizeGrip]            = none;
    c[ImGuiCol_ResizeGripHovered]     = none;
    c[ImGuiCol_ResizeGripActive]      = none;
    c[ImGuiCol_TableHeaderBg]         = p.surface2;
    c[ImGuiCol_TableBorderStrong]     = p.border;
    c[ImGuiCol_TableBorderLight]      = p.border;
    c[ImGuiCol_TableRowBg]            = none;
    c[ImGuiCol_TableRowBgAlt]         = withAlpha(p.surface2, 0.5f);
    c[ImGuiCol_TextSelectedBg]        = withAlpha(p.accent, 0.30f);
    c[ImGuiCol_DragDropTarget]        = p.accent;
    c[ImGuiCol_ModalWindowDimBg]      = withAlpha(p.canvas, 0.6f);
}

bool loadFonts(float s, std::string& err) {
    ImGuiIO& io = ImGui::GetIO();
    // Basic Latin + Latin-1 (degree, plus-minus, micro) + general punctuation
    // (dashes, bullet, ellipsis) + minus sign. Must outlive the atlas build.
    static const ImWchar kRanges[] = {
        0x0020, 0x00FF,
        0x2010, 0x2027,
        0x2030, 0x203A,
        0x2212, 0x2212,
        0,
    };
    auto add = [&](const char* file, float sizePx) -> ImFont* {
        const EmbeddedFont* f = findEmbeddedFont(file);
        if (!f) {
            err = std::string("embedded font missing: ") + file;
            return nullptr;
        }
        ImFontConfig cfg;
        cfg.FontDataOwnedByAtlas = false;   // static data, never freed
        cfg.OversampleH = 2;
        cfg.OversampleV = 1;
        std::snprintf(cfg.Name, sizeof(cfg.Name), "%s %.0fpx", file, sizePx * s);
        return io.Fonts->AddFontFromMemoryTTF(
            const_cast<unsigned char*>(f->data), static_cast<int>(f->size),
            std::round(sizePx * s), &cfg, kRanges);
    };

    Fonts f;
    f.body       = add("Inter-Regular.ttf",        14.5f);  // first = default
    f.bodyMedium = add("Inter-Medium.ttf",         14.5f);
    f.small      = add("Inter-Regular.ttf",        12.5f);
    f.title      = add("Archivo-SemiBold.ttf",     16.0f);
    f.wordmark   = add("Archivo-Bold.ttf",         22.0f);
    f.mono       = add("IBMPlexMono-Regular.ttf",  13.5f);
    f.monoSmall  = add("IBMPlexMono-Medium.ttf",   11.0f);
    f.monoValue  = add("IBMPlexMono-SemiBold.ttf", 20.0f);

    if (!f.body || !f.bodyMedium || !f.small || !f.title || !f.wordmark ||
        !f.mono || !f.monoSmall || !f.monoValue) {
        io.Fonts->Clear();
        io.Fonts->AddFontDefault();
        ImFont* d = io.Fonts->Fonts[0];
        g_fonts = Fonts{d, d, d, d, d, d, d, d};
        return false;
    }
    g_fonts = f;
    return true;
}

}  // namespace

// ------------------------------------------------------------------ setup

bool init(Mode m, float uiScale, std::string& err) {
    g_scale = std::clamp(uiScale, 1.0f, 3.0f);
    const bool ok = loadFonts(g_scale, err);
    applySizes(g_scale);
    setMode(m);
    return ok;
}

void setMode(Mode m) {
    g_mode = m;
    g_pal  = (m == Mode::Dark) ? darkPalette() : lightPalette();
    applyColors(g_pal);
}

Mode  mode()  { return g_mode; }
float scale() { return g_scale; }
float px(float v) { return v * g_scale; }

const Palette& pal()   { return g_pal; }
const Fonts&   fonts() { return g_fonts; }

ImU32 u32(const ImVec4& c, float alphaMul) {
    return ImGui::ColorConvertFloat4ToU32(ImVec4(c.x, c.y, c.z, c.w * alphaMul));
}

ImVec4 mix(const ImVec4& a, const ImVec4& b, float t) {
    return ImVec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t,
                  a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t);
}

ImVec4 stateColor(State s) {
    switch (s) {
        case State::Running: return g_pal.running;
        case State::Waiting: return g_pal.waiting;
        case State::Error:   return g_pal.error;
        case State::Idle:    break;
    }
    return g_pal.idle;
}

// ----------------------------------------------------------------- labels

float labelWidth(const char* text, ImFont* font, float trackingEm) {
    if (!font) font = g_fonts.monoSmall;
    const float tracking = font->FontSize * trackingEm;
    float w = 0.0f;
    int   n = 0;
    for (const unsigned char* c = reinterpret_cast<const unsigned char*>(text); *c; ++c, ++n) {
        const ImFontGlyph* g = font->FindGlyph(static_cast<ImWchar>(std::toupper(*c)));
        if (g) w += g->AdvanceX;
    }
    return n > 0 ? w + tracking * static_cast<float>(n - 1) : 0.0f;
}

void labelAt(ImDrawList* dl, ImVec2 pos, const char* text, const ImVec4& color,
             ImFont* font, float trackingEm) {
    if (!font) font = g_fonts.monoSmall;
    const float tracking = font->FontSize * trackingEm;
    const ImU32 col = u32(color);
    float x = pos.x;
    for (const unsigned char* c = reinterpret_cast<const unsigned char*>(text); *c; ++c) {
        const char ch = static_cast<char>(std::toupper(*c));
        dl->AddText(font, font->FontSize, ImVec2(std::floor(x + 0.5f), pos.y), col, &ch, &ch + 1);
        const ImFontGlyph* g = font->FindGlyph(static_cast<ImWchar>(static_cast<unsigned char>(ch)));
        x += (g ? g->AdvanceX : 0.0f) + tracking;
    }
}

void label(const char* text, const ImVec4& color, ImFont* font, float trackingEm) {
    if (!font) font = g_fonts.monoSmall;
    labelAt(ImGui::GetWindowDrawList(), ImGui::GetCursorScreenPos(), text, color, font, trackingEm);
    ImGui::Dummy(ImVec2(labelWidth(text, font, trackingEm), font->FontSize));
}

// ------------------------------------------------------------------ chips

float chipHeight() { return g_fonts.monoSmall->FontSize + px(7); }

float chipWidth(const char* word) {
    return px(7) + px(7) + px(6) + labelWidth(word, g_fonts.monoSmall, 0.04f) + px(9);
}

void chip(State s, const char* word, bool onBand) {
    ImVec4 dot, text, border, bg;
    if (onBand) {
        dot    = bandStateColor(s);
        text   = (s == State::Idle) ? g_pal.barText2 : dot;
        border = (s == State::Idle) ? withAlpha(g_pal.barText3, 0.6f) : withAlpha(dot, 0.85f);
        bg     = ImVec4(1, 1, 1, 0.04f);
    } else {
        dot    = stateColor(s);
        text   = (s == State::Idle) ? g_pal.text2 : dot;
        border = (s == State::Idle) ? g_pal.border2 : dot;
        bg     = g_pal.surface;
    }
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float  w = chipWidth(word);
    const float  h = chipHeight();
    const ImVec2 q(p.x + w, p.y + h);
    dl->AddRectFilled(p, q, u32(bg), h * 0.5f);
    dl->AddRect(p, q, u32(border), h * 0.5f, 0, 1.0f);
    const float r = px(3.5f);
    dl->AddCircleFilled(ImVec2(p.x + px(7) + r, p.y + h * 0.5f), r, u32(dot), 16);
    ImFont* f = g_fonts.monoSmall;
    labelAt(dl, ImVec2(p.x + px(7) + px(7) + px(6), p.y + (h - f->FontSize) * 0.5f),
            word, text, f, 0.04f);
    ImGui::Dummy(ImVec2(w, h));
}

// ------------------------------------------------------------------ cards

void beginCard(const char* id, const char* number, const char* title,
               const State* state, const char* stateWord, float height, const char* note) {
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(14), px(12)));
    ImGuiChildFlags flags = ImGuiChildFlags_Borders | ImGuiChildFlags_AlwaysUseWindowPadding;
    if (height <= 0.0f) flags |= ImGuiChildFlags_AutoResizeY;
    ImGui::BeginChild(id, ImVec2(0.0f, height > 0.0f ? height : 0.0f), flags,
                      ImGuiWindowFlags_NoScrollbar);
    ImGui::PopStyleVar();

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p      = ImGui::GetCursorScreenPos();
    const float  availW = ImGui::GetContentRegionAvail().x;
    ImFont* tf = g_fonts.title;
    ImFont* nf = g_fonts.monoSmall;
    const float lineH = std::max(tf->FontSize, chipHeight());

    float x = p.x;
    if (number && *number) {
        dl->AddText(nf, nf->FontSize,
                    ImVec2(x, p.y + (lineH - nf->FontSize) * 0.5f + px(1)),
                    u32(g_pal.accent), number);
        x += nf->CalcTextSizeA(nf->FontSize, FLT_MAX, 0.0f, number).x + px(8);
    }
    dl->AddText(tf, tf->FontSize, ImVec2(x, p.y + (lineH - tf->FontSize) * 0.5f),
                u32(g_pal.text), title);
    const float titleEnd = x + tf->CalcTextSizeA(tf->FontSize, FLT_MAX, 0.0f, title).x;

    if (state && stateWord) {
        const float w = chipWidth(stateWord);
        ImGui::SetCursorScreenPos(ImVec2(p.x + availW - w, p.y + (lineH - chipHeight()) * 0.5f));
        chip(*state, stateWord);
    } else if (note && *note) {
        ImFont* mf = g_fonts.monoSmall;
        const float maxW = (p.x + availW) - titleEnd - px(16);
        std::string shown = note;
        float w = mf->CalcTextSizeA(mf->FontSize, FLT_MAX, 0.0f, shown.c_str()).x;
        while (w > maxW && shown.size() > 4) {   // trim with an ellipsis
            shown.erase(shown.size() - 4);
            shown += "\xE2\x80\xA6";
            w = mf->CalcTextSizeA(mf->FontSize, FLT_MAX, 0.0f, shown.c_str()).x;
        }
        if (w <= maxW) {
            dl->AddText(mf, mf->FontSize,
                        ImVec2(p.x + availW - w, p.y + (lineH - mf->FontSize) * 0.5f),
                        u32(g_pal.text3), shown.c_str());
        }
    }

    ImGui::SetCursorScreenPos(p);
    ImGui::Dummy(ImVec2(availW, lineH));
    const ImVec2 q = ImGui::GetCursorScreenPos();
    dl->AddLine(ImVec2(q.x, q.y), ImVec2(q.x + availW, q.y), u32(g_pal.border), 1.0f);
    ImGui::Dummy(ImVec2(availW, 1.0f));
}

void endCard() { ImGui::EndChild(); }

// ---------------------------------------------------------------- widgets

bool primaryButton(const char* text, const ImVec2& size) {
    ImGui::PushStyleColor(ImGuiCol_Button,        g_pal.accent);
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, mix(g_pal.accent, g_pal.text, 0.15f));
    ImGui::PushStyleColor(ImGuiCol_ButtonActive,  mix(g_pal.accent, g_pal.text, 0.28f));
    ImGui::PushStyleColor(ImGuiCol_Text,          g_pal.onAccent);
    ImGui::PushStyleColor(ImGuiCol_Border,        g_pal.accent);
    ImGui::PushFont(g_fonts.bodyMedium);
    const bool pressed = ImGui::Button(text, size);
    ImGui::PopFont();
    ImGui::PopStyleColor(5);
    return pressed;
}

void pair(const char* key, const char* fmt, ...) {
    ImFont* kf = g_fonts.monoSmall;
    ImFont* vf = g_fonts.mono;
    const ImVec2 p = ImGui::GetCursorScreenPos();
    labelAt(ImGui::GetWindowDrawList(),
            ImVec2(p.x, p.y + (vf->FontSize - kf->FontSize) * 0.72f),
            key, g_pal.text3, kf, 0.08f);
    ImGui::SetCursorScreenPos(ImVec2(p.x + px(92), p.y));
    ImGui::PushFont(vf);
    va_list args;
    va_start(args, fmt);
    ImGui::TextV(fmt, args);
    va_end(args);
    ImGui::PopFont();
}

void fieldLabel(const char* text) {
    label(text, g_pal.text3);
    ImGui::SetCursorPosY(ImGui::GetCursorPosY() - ImGui::GetStyle().ItemSpacing.y + px(4));
}

void tile(const char* key, const char* value, const char* caption, float width) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    ImFont* kf = g_fonts.monoSmall;
    ImFont* vf = g_fonts.monoValue;
    ImFont* cf = g_fonts.small;
    const float pad = px(10);
    float h = pad + kf->FontSize + px(5) + vf->FontSize + pad;
    if (caption) h += px(2) + cf->FontSize;
    const ImVec2 q(p.x + width, p.y + h);
    dl->AddRectFilled(p, q, u32(g_pal.surface2), px(6));
    dl->AddRect(p, q, u32(g_pal.border), px(6));
    float y = p.y + pad;
    labelAt(dl, ImVec2(p.x + pad, y), key, g_pal.text3, kf, 0.08f);
    y += kf->FontSize + px(5);
    dl->AddText(vf, vf->FontSize, ImVec2(p.x + pad, y), u32(g_pal.text), value);
    y += vf->FontSize + px(2);
    if (caption) dl->AddText(cf, cf->FontSize, ImVec2(p.x + pad, y), u32(g_pal.text3), caption);
    ImGui::Dummy(ImVec2(width, h));
}

}  // namespace theme
