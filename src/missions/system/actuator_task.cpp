#include "missions/system/actuator_task.h"

bool ActuatorTask::start(BaseType_t core) {
  return xTaskCreatePinnedToCore(entry, "actuator", 4096, this, 6, nullptr,
                                 core) == pdPASS;
}

void ActuatorTask::entry(void* context) {
  static_cast<ActuatorTask*>(context)->run();
}

void ActuatorTask::run() {
  output_.allOff();
  ActuatorCommand command;
  for (;;) {
    const bool armed = output_.armed();
    const TickType_t wait = armed ? pdMS_TO_TICKS(10) : portMAX_DELAY;
    const bool received = xQueueReceive(channels_.actuator, &command, wait) == pdTRUE;
    const PyroPermission permission = stats_.pyroPermission;
    if (permission == PyroPermission::Locked) {
      if (received || armed) output_.allOff();
    } else if (received && (!command.enabled || canEnablePyro(permission, command.channel))) {
      output_.apply(command);
    }
  }
}
