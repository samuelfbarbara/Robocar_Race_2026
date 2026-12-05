#pragma once

#include "esp_err.h"

class I2cTargetNode;

// A instância do barramento deve continuar disponível durante toda a execução.
esp_err_t start_actuator_task(I2cTargetNode& link);
