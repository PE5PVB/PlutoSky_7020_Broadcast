// SPDX-License-Identifier: Apache-2.0
// Short labels: the flag field of the FIG 1 (dab_label.h) and the layout line (mux_conf.c) with its short field.
#include "../src/dab_label.h"
#include "../src/mux_conf.h"
#include <stdio.h>
#include <string.h>

static int fails = 0;
static void check(int ok, const char *what){
    printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok) fails++;
}

int main(void){
    // flag field: bit 15 = the label's first character
    check(dab_short_flags("PE5PVB Radio", "") == 0xFF00, "empty short label: the first 8 characters");
    check(dab_short_flags("PE5PVB Radio", "PE5PVB") == 0xFC00, "a prefix: PE5PVB");
    check(dab_short_flags("PE5PVB Radio", "Radio") == 0x01F0, "a word inside the label: Radio -> characters 7..11");
    check(dab_short_flags("PE5PVB Radio", "PERadio") == 0xC1F0, "characters 0, 1 and 7..11 (not contiguous): PERadio");
    check(dab_short_flags("PE5PVB Radio", "PE5PVBR") == 0xFD00, "PE5PVB and the R of Radio");
    check(dab_short_flags("MPB RADIO 1", "MPB 1") == 0xF020, "characters in order across the label: MPB 1");
    check(dab_short_flags("PE5PVB Radio", "RadioPE") == -1, "wrong order is refused");
    check(dab_short_flags("PE5PVB Radio", "radio") == -1, "case counts");
    check(dab_short_flags("PE5PVB Radio", "PE5PVB Ra") == -1, "longer than 8 characters is refused");
    check(dab_short_flags("PlutoSky", "Zed") == -1, "characters that are not in the label are refused");
    check(dab_short_flags("AB", "ABC") == -1, "longer than the label is refused");

    // the number of flagged characters equals the length of the short label
    const char *lab = "Hits Radio One!!", *sh[] = { "Hits", "Radio", "HRO", "One!!", "Hits R", "", NULL };
    for (int i = 0; sh[i]; i++){
        int f = dab_short_flags(lab, sh[i]), n = 0;
        for (int b = 0; b < 16; b++) n += (f >> b) & 1;
        size_t want = sh[i][0] ? strlen(sh[i]) : 8;
        check(f >= 0 && (size_t)n == want, "number of flagged characters = length of the short label");
    }

    // the layout line
    mux_conf c;
    char err[160], out[1024];
    const char *ok1 = "eid=8FED\nlabel=Test\necc=E3\nlto=2\nsvc=i2s;8F01;PE5PVB Radio;192;2A;1;aac;10;PE5PVB\n"
                      "svc=zmq:2491;8F02;MPB RADIO 1;128;1A;1;aac;0;MPB\n";
    check(mux_parse(ok1, &c, err, sizeof err) == 0, "layout with short labels is accepted");
    check(!strcmp(c.s[0].sname, "PE5PVB") && c.s[0].pty == 10 && !strcmp(c.s[1].sname, "MPB") && c.s[1].pty == 0,
          "short labels and programme types are read");
    check(mux_format(&c, out, sizeof out) > 0 && strstr(out, ";aac;10;PE5PVB\n") && strstr(out, ";aac;0;MPB\n"),
          "and written back (codec;pty;short)");
    mux_conf c2;
    check(mux_parse(out, &c2, err, sizeof err) == 0 && !memcmp(&c, &c2, sizeof c), "write and read again give the same layout");

    const char *old = "eid=8FED\nlabel=Test\nsvc=i2s;8F01;PE5PVB Radio;192;2A;1;aac;10\n";
    check(mux_parse(old, &c, err, sizeof err) == 0 && !c.s[0].sname[0], "a layout without a short label stays valid (automatic)");
    check(mux_parse("eid=8FED\nlabel=Test\nsvc=i2s;8F01;PE5PVB Radio;192;2A;1;aac;0;-\n", &c, err, sizeof err) == 0 &&
              !c.s[0].sname[0], "'-' means automatic");
    check(mux_parse("eid=8FED\nlabel=Test\nsvc=i2s;8F01;PE5PVB Radio;192;2A;1;aac;0;Radio\n", &c, err, sizeof err) == 0 &&
              !strcmp(c.s[0].sname, "Radio"), "a short label inside the label");
    check(mux_parse("eid=8FED\nlabel=Test\nsvc=i2s;8F01;PE5PVB Radio;192;2A;1;aac;0;Xyz\n", &c, err, sizeof err) == -1 &&
              strstr(err, "short label"), "a short label that is not in the label is refused with a reason");
    check(mux_parse("eid=8FED\nlabel=Test\nsvc=i2s;8F01;PE5PVB Radio;192;2A;1;aac;0;PE5PVB Ra\n", &c, err, sizeof err) == -1,
          "a short label of 9 characters is refused");
    check(mux_parse("eid=8FED\nlabel=Test\nsvc=i2s;8F01;PE5PVB Radio;192;2A;1;mp2;0;PE5\n", &c, err, sizeof err) == 0 && c.s[0].mp2,
          "the codec stays in front of the short label");

    printf("%s\n", fails ? "FAILED" : "all ok");
    return fails != 0;
}
