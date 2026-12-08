// SPDX-License-Identifier: Apache-2.0
// Copyright 2026 michaelkrauty

/* Boundary and invalid-scalar regressions for nxjson's UTF-8 encoder, plus its nesting limit
 * and locale handling. */
#include <locale.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "../third_party/openhmd/src/ext_deps/nxjson.c"

static int check(unsigned int cp, const unsigned char *expected, size_t len)
{
    unsigned char bytes[8];
    memset(bytes, 0xa5, sizeof bytes);
    char *end = NULL;
    int ok = unicode_to_utf8(cp, (char *)bytes, &end);
    if (!ok || end != (char *)bytes + len || memcmp(bytes, expected, len) || bytes[len] != 0xa5) {
        fprintf(stderr, "UTF-8 mismatch at U+%04X\n", cp);
        return 1;
    }
    return 0;
}

int main(void)
{
    int errors = 0;
    errors += check(0, (const unsigned char *)"\x00", 1);
    errors += check(0x7f, (const unsigned char *)"\x7f", 1);
    errors += check(0x80, (const unsigned char *)"\xc2\x80", 2);
    errors += check(0x7ff, (const unsigned char *)"\xdf\xbf", 2);
    errors += check(0x800, (const unsigned char *)"\xe0\xa0\x80", 3);
    errors += check(0xd7ff, (const unsigned char *)"\xed\x9f\xbf", 3);
    errors += check(0xe000, (const unsigned char *)"\xee\x80\x80", 3);
    errors += check(0xffff, (const unsigned char *)"\xef\xbf\xbf", 3);
    errors += check(0x10000, (const unsigned char *)"\xf0\x90\x80\x80", 4);
    errors += check(0x10ffff, (const unsigned char *)"\xf4\x8f\xbf\xbf", 4);
    const unsigned int invalid[] = {0xd800, 0xdbff, 0xdc00, 0xdfff, 0x110000, UINT32_MAX};
    for (size_t i = 0; i < sizeof invalid / sizeof invalid[0]; ++i) {
        unsigned char bytes[8];
        memset(bytes, 0xa5, sizeof bytes);
        char *end = (char *)bytes + 7;
        if (unicode_to_utf8(invalid[i], (char *)bytes, &end) || end != (char *)bytes + 7 || bytes[0] != 0xa5)
            ++errors;
    }
    char text[] = "\"\\ud800\\udc00\"";
    const nx_json *json = nx_json_parse_utf8(text);
    if (!json || strcmp(json->text_value, "\xf0\x90\x80\x80")) ++errors;
    nx_json_free(json);

    /* Nesting at the limit parses; one level deeper is rejected without recursing further. */
    char nested[2 * (NX_JSON_MAX_DEPTH + 2) + 1];
    for (int depth = NX_JSON_MAX_DEPTH; depth <= NX_JSON_MAX_DEPTH + 1; ++depth) {
        memset(nested, '[', depth);
        memset(nested + depth, ']', depth);
        nested[2 * depth] = 0;
        int err = 0;
        json = nx_json_parse_silent(nested, unicode_to_utf8, &err);
        if ((json != NULL) != (depth == NX_JSON_MAX_DEPTH)) ++errors;
        if (json) nx_json_free(json);
    }

    /* Numbers parse with '.' under any numeric locale, which a parse never changes. */
    if (setlocale(LC_NUMERIC, "de_DE.UTF-8") || setlocale(LC_NUMERIC, "fr_FR.UTF-8")
        || setlocale(LC_NUMERIC, "C.UTF-8") || setlocale(LC_NUMERIC, "en_US.UTF-8")) {
        char before[64];
        snprintf(before, sizeof before, "%s", setlocale(LC_NUMERIC, NULL));
        char number[] = "[1.5]";
        json = nx_json_parse_utf8(number);
        if (!json || nx_json_item(json, 0)->dbl_value != 1.5) ++errors;
        nx_json_free(json);
        if (strcmp(before, setlocale(LC_NUMERIC, NULL))) ++errors;
        char exponent[] = "[-2.5e1, 3E-1, 7]";
        json = nx_json_parse_utf8(exponent);
        if (!json || nx_json_item(json, 0)->dbl_value != -25.0
            || nx_json_item(json, 1)->dbl_value != 0.3 || nx_json_item(json, 2)->int_value != 7)
            ++errors;
        nx_json_free(json);
        setlocale(LC_NUMERIC, "C");
    }
    return errors != 0;
}
