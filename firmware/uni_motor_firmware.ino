#include "common.h"


void setup(){
    Serial.begin(115200);
    setupMotor();
    setupAngleSensor();
    loadSettings();

    delay(1000);
    
    seq_actions_queue = xQueueCreate(32, sizeof(ExecuterAction));
    urgent_actions_queue = xQueueCreate(16, sizeof(ExecuterUrgentAction));
    actions_queue_set = xQueueCreateSet(48);
    xQueueAddToSet(actions_queue_set, seq_actions_queue);
    xQueueAddToSet(actions_queue_set, urgent_actions_queue);

    response_queue = xQueueCreate(8, sizeof(ExecuterResponse));
    xTaskCreatePinnedToCore(dispatchTaskLoop, "dispatcher", 4096, nullptr, 1, nullptr, 0);
    xTaskCreatePinnedToCore(executeTaskLoop, "executer", 4096, nullptr, 1, nullptr, 1);
}

void loop(){ vTaskDelay(portMAX_DELAY); }