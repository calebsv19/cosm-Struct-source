#include "document_internal.h"
#include <ctype.h>

/* Validate strict UTF-8 and tokens that cJSON's permissive reader accepts.
 * Syntax/escape/surrogate pairing is then checked by cJSON. */
static bool utf8(const unsigned char *s, size_t n) {
    for (size_t i = 0; i < n;) {
        unsigned char c = s[i++];
        if (c < 0x80) { if (!c) return false; continue; }
        unsigned need; unsigned value; unsigned minimum;
        if (c >= 0xc2 && c <= 0xdf) { need = 1; value = c & 31u; minimum = 0x80; }
        else if (c >= 0xe0 && c <= 0xef) { need = 2; value = c & 15u; minimum = 0x800; }
        else if (c >= 0xf0 && c <= 0xf4) { need = 3; value = c & 7u; minimum = 0x10000; }
        else return false;
        if (i + need > n) return false;
        for (unsigned k = 0; k < need; ++k) {
            if ((s[i] & 0xc0u) != 0x80u) return false;
            value = (value << 6) | (s[i++] & 63u);
        }
        if (value < minimum || value > 0x10ffff || (value >= 0xd800 && value <= 0xdfff)) return false;
    }
    return true;
}
static bool digit(unsigned char c) { return c >= '0' && c <= '9'; }
bool ss_json_lexical(const unsigned char *s, size_t n) {
    if (!utf8(s, n)) return false;
    unsigned depth = 0;
    for (size_t i = 0; i < n; ++i) {
        if (s[i] < 0x20 && s[i] != '\n' && s[i] != '\r' && s[i] != '\t') return false;
        if (s[i] == '"') {
            bool closed = false;
            for (++i; i < n; ++i) {
                if (s[i] < 0x20) return false;
                if (s[i] == '"') { closed = true; break; }
                if (s[i] == '\\') {
                    if (++i >= n) return false;
                    if (s[i] == 'u' && i + 4 < n && s[i+1] == '0' && s[i+2] == '0' && s[i+3] == '0' && s[i+4] == '0') return false;
                }
            }
            if (!closed) return false;
        } else if (s[i] == '{' || s[i] == '[') {
            if (++depth > 16) return false;
        } else if (s[i] == '}' || s[i] == ']') {
            if (!depth) return false;
            --depth;
        } else if (s[i] == '-' || digit(s[i])) {
            if (s[i] == '-' && (++i >= n || !digit(s[i]))) return false;
            if (s[i] == '0') { if (i + 1 < n && digit(s[i+1])) return false; }
            else while (i + 1 < n && digit(s[i+1])) ++i;
            if (i + 1 < n && s[i+1] == '.') {
                i += 2; if (i >= n || !digit(s[i])) return false;
                while (i + 1 < n && digit(s[i+1])) ++i;
            }
            if (i + 1 < n && (s[i+1] == 'e' || s[i+1] == 'E')) {
                i += 2; if (i < n && (s[i] == '+' || s[i] == '-')) ++i;
                if (i >= n || !digit(s[i])) return false;
                while (i + 1 < n && digit(s[i+1])) ++i;
            }
            if (i + 1 < n && s[i+1] != ',' && s[i+1] != '}' && s[i+1] != ']' &&
                s[i+1] != ' ' && s[i+1] != '\n' && s[i+1] != '\r' && s[i+1] != '\t') return false;
        } else if (s[i] == '+' || s[i] == '.' || s[i] == '\v' || s[i] == '\f') return false;
    }
    return depth == 0;
}
