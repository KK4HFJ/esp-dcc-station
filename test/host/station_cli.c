// station_cli: the station's protocol on stdin/stdout, for comparing with dccex_sim.py
// (compare_with_sim.py). Every reply and broadcast is printed, as a single client sees them.
#include <stdio.h>
#include <string.h>
#include "station.h"

static void out(void *ctx, int c, const char *t) { (void)ctx; (void)c; fputs(t, stdout); }
static void all(void *ctx, const char *t) { (void)ctx; fputs(t, stdout); }

int main(void) {
  static scheduler_t s;
  static station_t st;
  station_parser_t p = {0};
  scheduler_init(&s);
  station_io_t io = {out, all, NULL, NULL, NULL, NULL, NULL};
  station_init(&st, &s, &io, "HOST");
  char line[256];
  while (fgets(line, sizeof line, stdin)) {
    station_feed(&st, &p, 1, line, (int)strlen(line));
    fputs("--\n", stdout);                       // end of this command's output
    fflush(stdout);
  }
  return 0;
}
