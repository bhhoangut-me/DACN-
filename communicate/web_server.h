#pragma once

#include <stdbool.h>
#include "esp_err.h"

extern volatile bool isOtaInProgress;

esp_err_t web_server_init(void);
