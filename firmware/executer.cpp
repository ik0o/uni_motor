#include <algorithm>
#include <HardwareSerial.h>
#include <TMCStepper.h>
#include <Wire.h>
#include "common.h"


TMC2209Stepper driver(&Serial2, TMC2209_R_SENSE, TMC2209_ADDR);
 
void setupMotor(){
    pinMode(TMC2209_EN_PIN, OUTPUT);
    pinMode(TMC2209_DIR_PIN, OUTPUT);
    digitalWrite(TMC2209_EN_PIN, LOW);
    
    Serial2.begin(115200, SERIAL_8N1, TMC2209_RX_PIN, TMC2209_TX_PIN);
    driver.begin();
    driver.toff(5);                 // Enable driver (0 = off, 1-15)
    driver.rms_current(1200, 0.5);  // Run current in mA
    driver.microsteps(16);          // Set microsteps
    driver.en_spreadCycle(false);   // StealthChop (true = SpreadCycle)
    driver.pwm_autoscale(true);     // Enable automatic current scaling
    
    delay(100);
}
void setupAngleSensor(){
    pinMode(AS5600_DIR_PIN, OUTPUT);
    digitalWrite(AS5600_DIR_PIN, LOW);
    Wire.begin(AS5600_SDA_PIN, AS5600_SCL_PIN);
    Wire.setClock(400000);

    // set fast filter threshold to 9 LBS and set slow filter to max smooth
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(AS5600_CONF_REG);
    Wire.endTransmission(false);
    Wire.requestFrom(AS5600_ADDR, 2);
    uint16_t conf = (Wire.read() << 8) | Wire.read();
    conf &= ~0x001F;
    conf |= (0b011 << 2) | 0b00;
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(AS5600_CONF_REG);
    Wire.write((conf >> 8) & 0xFF);
    Wire.write(conf & 0xFF);
    Wire.endTransmission();

    resetAngleSensorPointer();
}
void resetAngleSensorPointer(){
    Wire.beginTransmission(AS5600_ADDR);
    Wire.write(AS5600_RAW_ANGLE_H);
    Wire.endTransmission(false);
}

static const int      SENSOR_READ_PERIOD_MS  = 1; // 1.5 Deg on CONF_MAX_SPEED
static unsigned long  last_angle_read_ms     = 0;
StatRawAngle readActualAngle(){
    // around 110 us
    Wire.requestFrom(AS5600_ADDR, (uint8_t)2);
    if(Wire.available() < 2) return 0;
    
    // raw angle (0-4095 over full 360 degrees)
    StatRawAngle high = Wire.read();
    StatRawAngle low  = Wire.read();
    StatRawAngle raw = ((high << 8) | low) & 0x0FFF;
    last_angle_read_ms = millis();
    return raw;
}
void changeAngleSensorDir(ConfDir new_dir){
    digitalWrite(AS5600_DIR_PIN, (bool)new_dir ? HIGH : LOW);
}
void updateCurrentAngle(StatRawAngle *raw, ActAngle *angle, ConfHomeAngle home, bool is_multiturn, bool force_update){
    static bool           is_initialized  = false;
    static StatRawAngle   prev_raw        = 0;
    static LargeRawAngle  total_ticks     = 0;

    if(!force_update && !(millis() - last_angle_read_ms >= SENSOR_READ_PERIOD_MS)) return;
    StatRawAngle curr_raw = readActualAngle();
    *raw = curr_raw;

    LargeRawAngle raw_home = (LargeRawAngle)(((uint64_t)(home % ACT_ANGLE_FULL_CIRCLE) * AS5600_RESOLUTION) / ACT_ANGLE_FULL_CIRCLE);
    LargeRawAngle home_offset_ticks = (LargeRawAngle)curr_raw - (LargeRawAngle)raw_home;
    if(home_offset_ticks > AS5600_RESOLUTION / 2){
        home_offset_ticks -= AS5600_RESOLUTION;
    }else if(home_offset_ticks < -(AS5600_RESOLUTION / 2)){
        home_offset_ticks += AS5600_RESOLUTION;
    }

    if(!is_multiturn || !is_initialized){
        total_ticks = home_offset_ticks;
        prev_raw = curr_raw;
        is_initialized = true;
    }else{
        LargeRawAngle delta_ticks = (LargeRawAngle)curr_raw - (LargeRawAngle)prev_raw;
        
        if(delta_ticks > AS5600_RESOLUTION / 2){
            delta_ticks -= AS5600_RESOLUTION;
        }else if(delta_ticks < -(AS5600_RESOLUTION / 2)){
            delta_ticks += AS5600_RESOLUTION;
        }

        total_ticks += delta_ticks;
        prev_raw = curr_raw;
    }

    *angle = (ActAngle)(((int64_t)total_ticks * ACT_ANGLE_FULL_CIRCLE) / AS5600_RESOLUTION);
}

static const uint32_t  LEDC_CLK_HZ   = 80000000UL;  
static bool            pwm_attached  = false;
static uint32_t        curr_freq     = 0;
bool setStepFreq(uint32_t freq){
    static unsigned long last_freq_upd_us = 0;

    if(pwm_attached && curr_freq != 0){
        uint32_t period_us = 1000000UL / curr_freq;
        uint32_t now_us = micros();
        if((uint32_t)(now_us - last_freq_upd_us) < period_us) {
            return false;
        }
    }
    
    uint8_t res = 20;
    while(res > 1 && (LEDC_CLK_HZ >> res) < freq) res--;
    
    if(!pwm_attached){
        if(!ledcAttach(TMC2209_STEP_PIN, freq, res)) return false;
        pwm_attached = true;
    }else if(freq != curr_freq){
        if(!ledcChangeFrequency(TMC2209_STEP_PIN, freq, res)) return false;
    }
    ledcWrite(TMC2209_STEP_PIN, 1UL << (res - 1));
    curr_freq = freq;
    last_freq_upd_us = micros();
    return true;
}
void pauseStep(){
    if(!pwm_attached) return;
    ledcWrite(TMC2209_STEP_PIN, 0);
    curr_freq = 0;
}
void stopStep(){
    if(!pwm_attached) return;
    ledcDetach(TMC2209_STEP_PIN);
    pwm_attached = false;
    curr_freq = 0;
}
void changeMotorDir(ActDir new_dir){
    delayMicroseconds(200);
    digitalWrite(TMC2209_DIR_PIN, new_dir < 0 ? LOW : HIGH);
    delayMicroseconds(200);
}


static const ActAngle MIN_PULSE_US         = 3;
static const ActAngle ANGLE_TOLERANCE      = 100;  // mDeg
static const ActAngle FINE_TUNE_THRESHOLD  = 2000; // mDeg
static inline int GET_MAX_MICROSTEP_EXP_FOR_SPEED(ConfSpeed speed){
    // 4 is the baseline cause because 1..16 all share CONF_MAX_SPEED
    int shift = 4 + (speed <= 843750) +  // 32
                    (speed <= 421875) +  // 64
                    (speed <= 210937) +  // 128
                    (speed <= 105468);   // 256
    return shift;
}

void executeTaskLoop(void *arg){
    Settings settings_snap = current_settings;
    ExecuterAction curr_act;
    ExecuterAction curr_urgent_act;
    ExecuterResponse response_inst = ExecuterResponse();
    Status status_inst = Status();

    bool curr_act_valid = false;     // show whether some action executing right now (even if it paused)
    bool curr_act_paused = false;    // to pause exectuion of current act
    bool speed_wont_change = false;  // to not calculate new speed each iteration if accel != 0
    bool fine_tune_mode = false;
    ActAngle fine_tune_angle = 0;
    auto resetCurrActValues = [&]() {
        curr_act_valid = false;
        curr_act_paused = false;
        speed_wont_change = false;
        fine_tune_mode = false;
        fine_tune_angle = 0;
    };

    unsigned long action_start = millis();
    unsigned long pause_start = millis();
    StatRawAngle raw_angle = 0;
    ActAngle curr_angle = 0;
    ActSpeed curr_speed = 0;
    uint32_t curr_step_freq = 0;
    int curr_microstep_exp = 4; // 16 microsteps

    QueueSetMemberHandle_t active_queue = NULL;
    while(1){
        // if current act ended -> endlessly wait for message on any queue
        // if current act is paused -> endlessly wait for message on urgent_action_queue
        // otherwise -> check if there messages on urgent_action_queue and keep execution curr action
        if(curr_act_paused){
            if(xQueuePeek(urgent_actions_queue, &curr_urgent_act, portMAX_DELAY) == pdTRUE){
                active_queue = urgent_actions_queue;
            }
        }else if(!curr_act_valid){
            active_queue = xQueueSelectFromSet(actions_queue_set, portMAX_DELAY);
        }else{
            if(xQueuePeek(urgent_actions_queue, &curr_urgent_act, 0) == pdTRUE){
                active_queue = urgent_actions_queue;
            }else{
                active_queue = NULL;
            }
        }

        // init values for simple action
        if(active_queue == seq_actions_queue){
            if(xQueueReceive(seq_actions_queue, &curr_act, 0) != pdTRUE) goto iter_end;

            curr_act_valid = true;
            curr_act_paused = false;
            speed_wont_change = false;
            settings_snap = current_settings;
            
            // init and dumb check action description
            updateCurrentAngle(&raw_angle, &curr_angle, settings_snap.home_position, false, true);                
            switch(curr_act.opcode){
                case OpCodeEnum::OP_MOVE_ABS:    break;
                case OpCodeEnum::OP_MOVE_REL:    curr_act.angle = curr_angle + curr_act.angle; break;
                case OpCodeEnum::OP_MOVE_SPEED:  curr_act.angle = 0; break;
                case OpCodeEnum::OP_MOVE_HOME:   curr_act.angle = 0; break;
                default: goto iter_end;
            }
            if(curr_act.speed > settings_snap.max_speed)   { curr_act.speed = settings_snap.max_speed; }
            if(curr_act.accel > settings_snap.max_accel)   { curr_act.accel = settings_snap.max_accel; }
            if(curr_act.accel < -settings_snap.max_accel)  { curr_act.accel = -settings_snap.max_accel; }
            if(curr_act.opcode != OpCodeEnum::OP_MOVE_SPEED){
                curr_act.dir = 0;
                if(curr_angle < curr_act.angle) curr_act.dir = +1;
                if(curr_angle > curr_act.angle) curr_act.dir = -1;
            }

            // check if this action can be ended properly (see table in docs)
            bool is_endless_act = false;
            if(curr_act.opcode != OpCodeEnum::OP_MOVE_SPEED){
                if(curr_act.speed == 0 && curr_act.accel == 0) is_endless_act = true;
                else if(curr_act.speed == 0 && (curr_act.accel < 0) != (curr_act.dir < 0)) is_endless_act = true;
                else if(curr_act.speed != 0 && (curr_act.accel < 0) != (curr_act.dir < 0)){
                    ActAngle d = (ActAngle)abs(curr_act.angle - curr_angle);
                    uint32_t lhs = (curr_act.speed / 100U) * (curr_act.speed / 10U);
                    uint32_t rhs = 2U * (uint32_t)abs(curr_act.accel) * d;
                    if(d == 0) is_endless_act = true;
                    else is_endless_act = (lhs >= rhs);
                }
            }

            // reconfigure motor and angle sensor
            curr_speed = curr_act.speed;
            changeMotorDir(curr_act.dir);
            changeAngleSensorDir(settings_snap.basic_direction);
            resetAngleSensorPointer();

            // compose and post response (acknowledgment about action start or error that indicate that action values are incorrect)
            response_inst.req_id = curr_act.req_id;
            response_inst.req_opcode = curr_act.opcode;
            response_inst.res_code = is_endless_act ? ResCodeEnum::RES_ENDLESS_ACT : ResCodeEnum::RES_STARTED;
            xQueueSend(response_queue, &response_inst, 0);

            if(is_endless_act) resetCurrActValues();
            action_start = millis();
        }
        // change meta action values or get status
        if(active_queue == urgent_actions_queue){
            if(xQueueReceive(urgent_actions_queue, &curr_urgent_act, 0) != pdTRUE) goto iter_end;

            response_inst.req_id = curr_urgent_act.req_id;
            response_inst.req_opcode = curr_urgent_act.opcode;
            response_inst.res_code = ResCodeEnum::RES_COMPLETED;
            if(curr_urgent_act.opcode == OpCodeEnum::OP_PAUSE){
                curr_act_paused = !curr_act_paused;
                if(curr_act_paused){
                    pauseStep();
                    pause_start = millis();
                }else{
                    setStepFreq(curr_step_freq);
                    action_start += millis() - pause_start;
                }
            }else if(curr_urgent_act.opcode == OpCodeEnum::OP_SKIP){
                resetCurrActValues();
                curr_step_freq = 1;
                pauseStep();
            }else if(curr_urgent_act.opcode >= MIN_STAT_OPCODE && curr_urgent_act.opcode <= MAX_STAT_OPCODE){
                if(curr_act_valid){
                    status_inst.curr_request  = curr_act.req_id;
                    status_inst.is_paused      = (StatState)curr_act_paused;
                    status_inst.target_angle  = curr_act.angle;
                    status_inst.target_speed  = curr_act.speed;
                    status_inst.target_accel  = curr_act.accel;
                    updateCurrentAngle(&raw_angle, &curr_angle, settings_snap.home_position, true, true);
                    status_inst.curr_angle    = curr_angle;
                    status_inst.curr_speed    = curr_speed;
                    status_inst.raw_angle     = raw_angle;
                }else{
                    status_inst = {};
                    updateCurrentAngle(&raw_angle, &curr_angle, settings_snap.home_position, false, true);
                    status_inst.curr_angle  = curr_angle;
                    status_inst.curr_speed  = 0;
                    status_inst.raw_angle   = raw_angle;
                }
                std::memcpy(response_inst.payload, &status_inst, sizeof(Status));
            }else goto iter_end;
            xQueueSend(response_queue, &response_inst, 0);
        }


        updateCurrentAngle(&raw_angle, &curr_angle, settings_snap.home_position, curr_act_valid, false);
        
        // if action is now paused or if action is eneded -> move to the next loop iteration
        if(curr_act_paused || !curr_act_valid) goto iter_end;

        // activate fine tune mode and end action checks
        if(curr_act_valid && curr_act.opcode != OpCodeEnum::OP_MOVE_SPEED){
            // check and setup fine tune mode
            if(!fine_tune_mode){
                ActAngle lim_dist = INT32_MAX;
                if(settings_snap.min_angle != 0 && settings_snap.max_angle != 0){
                    lim_dist = min(
                        abs(settings_snap.max_angle - curr_angle),
                        abs(curr_angle - settings_snap.min_angle)
                    );
                }
                ActAngle tar_dist = abs(curr_act.angle - curr_angle);
                ActAngle tune_dist = min(lim_dist, tar_dist);

                if(tune_dist < FINE_TUNE_THRESHOLD){
                    fine_tune_mode = true;
                    if(tune_dist == tar_dist) fine_tune_angle = curr_act.angle;
                    else if(tune_dist == abs(settings_snap.max_angle - curr_angle)) fine_tune_angle = settings_snap.max_angle;
                    else fine_tune_angle = settings_snap.min_angle;
                    // fine tune will be done on 32 microsteps where step distance is around 56 mDeg
                    stopStep();
                    curr_microstep_exp = 5; 
                    driver.microsteps(1 << curr_microstep_exp);
                }
            }

            // run fine tune iteration
            if(fine_tune_mode){
                ActAngle tmp_dist = curr_angle - fine_tune_angle;
                ActDir dist_dir = (tmp_dist < 0) ? -1 : +1;
                ActAngle dist = abs(tmp_dist);

                if(dist < ANGLE_TOLERANCE){
                    response_inst.req_id = curr_act.req_id;
                    response_inst.req_opcode = curr_act.opcode;
                    if(fine_tune_angle == curr_act.angle)  response_inst.res_code = ResCodeEnum::RES_COMPLETED;
                    else                                   response_inst.res_code = ResCodeEnum::RES_HIT_LIMITS;
                    xQueueSend(response_queue, &response_inst, 0);
                    resetCurrActValues();
                    goto iter_end;
                }

                if(dist_dir != curr_act.dir){
                    changeMotorDir(dist_dir);
                    curr_act.dir = dist_dir;
                }
                digitalWrite(TMC2209_STEP_PIN, HIGH);
                delayMicroseconds(MIN_PULSE_US);
                digitalWrite(TMC2209_STEP_PIN, LOW);
                goto iter_end;
            }
        }

        // if speed is currently need updates -> calculate new pwm freq and set it
        // (also change direction and microstep if needed)
        if(!speed_wont_change){
            unsigned long millis_from_start = millis() - action_start;
            int64_t signed_speed = (int64_t)curr_act.speed + 
                (((int64_t)curr_act.accel * millis_from_start) / 1000);
            ActDir new_dir = (signed_speed < 0) ? -1 : +1;
            curr_speed = (uint32_t)((signed_speed < 0) ? -signed_speed : signed_speed);
            if(curr_speed >= settings_snap.max_speed){
                curr_speed = settings_snap.max_speed;
                speed_wont_change = true;
            }
            if(curr_act.accel == 0)  speed_wont_change = true;
            if(curr_speed == 0)      goto iter_end;
        
            int new_microstep_exp = GET_MAX_MICROSTEP_EXP_FOR_SPEED(curr_speed);
            uint32_t new_freq = ((curr_speed << new_microstep_exp) + \
                (NEMA_FREQ_DIVISOR >> 1)) / NEMA_FREQ_DIVISOR;
            if(new_freq == 0) new_freq = 1;
            
            if(new_dir != curr_act.dir || curr_microstep_exp != curr_microstep_exp){
                pauseStep();
                driver.microsteps(1 << new_microstep_exp);
                curr_microstep_exp = new_microstep_exp;
                changeMotorDir(new_dir);
                curr_act.dir = new_dir;
            }
            setStepFreq(new_freq);
            curr_step_freq = new_freq;
        }

    iter_end:
        vTaskDelay(0);
    }
}