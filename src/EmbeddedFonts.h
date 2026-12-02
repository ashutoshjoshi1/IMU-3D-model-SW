#pragma once

// Font files compiled into the executable by cmake/EmbedFonts.cmake.
struct EmbeddedFont {
    const char*          name;   // file name, e.g. "Inter-Regular.ttf"
    const unsigned char* data;
    unsigned int         size;
};

// Returns nullptr when no embedded font has that file name.
const EmbeddedFont* findEmbeddedFont(const char* name);
