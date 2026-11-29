// lm_cli: layout_mqtt on stdin/stdout, for compare_with_bridge.py.
//   S <station text>        -> PUB <topic> <payload> <retain>
//   M <topic> <payload>     -> CMD <<command>>   (or nothing)
#include <stdio.h>
#include <string.h>
#include "layout_mqtt.h"

static void pub(void *ctx, const char *t, const char *p, bool r) { (void)ctx; printf("PUB %s %s %d\n", t, p, r); }

int main(void) {
  static layout_mqtt_t lm;
  lm_init(&lm, "layout", pub, NULL);
  char line[512], out[64];
  while (fgets(line, sizeof line, stdin)) {
    line[strcspn(line, "\n")] = 0;
    if (line[0] == 'S') lm_station_text(&lm, line + 2);
    else if (line[0] == 'M') {
      char topic[128];
      const char *sp = strchr(line + 2, ' ');
      if (!sp) continue;
      snprintf(topic, sizeof topic, "%.*s", (int)(sp - line - 2), line + 2);
      if (lm_command(&lm, topic, sp + 1, out, sizeof out)) printf("CMD <%s>\n", out);
    } else if (line[0] == 'R') lm_reset_published(&lm);
    puts("--");
    fflush(stdout);
  }
  return 0;
}
