#ifndef SPEAKER_H
#define SPEAKER_H

#include <stdbool.h>
#include "esp_err.h"

/** Initierar ljudutgången på GPIO25, med larmet avstängt. */
esp_err_t speaker_init(void);

/** Startar eller stoppar upprepade pip. Kan anropas från en vanlig task. */
void speaker_set_alarm(bool active);

#endif
