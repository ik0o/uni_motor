#include <algorithm>
#include "common.h"


#define CRC16_INIT 0xFFFF
#define CRC16_POLY 0xA001
static CRC16Code crc16_13b_syndromes[112] = {
    33026, 16903, 33806, 18463, 36926, 24703, 49406, 49663, 50173, 51193, 53233, 57313, 65473,
    49025, 16129, 32258, 64516, 47115, 12309, 24618, 49236, 49323, 49493, 49833, 50513, 51873,
    54593, 60033, 38145, 27137, 54274, 59399, 36877, 24601, 49202, 49255, 49357, 49561, 49969,
    50785, 52417, 55681, 62209, 42497, 3073,  6146,  12292, 24584, 49168, 49187, 49221, 49289,
    49425, 49697, 50241, 51329, 53505, 57857, 33793, 18433, 36866, 24583, 49166, 49183, 49213,
    49273, 49393, 49633, 50113, 51073, 52993, 56833, 64513, 47105, 12289, 24578, 49156, 49163,
    49173, 49193, 49233, 49313, 49473, 49793, 50433, 51713, 54273, 59393, 36865, 24577, 49154,
    49159, 49165, 49177, 49201, 49249, 49345, 49537, 49921, 50689, 52225, 55297, 61441, 40961
};

CRC16Code crc16Generate(const uint8_t* data, DataSize len){
    CRC16Code poly = CRC16_POLY;
    CRC16Code crc = CRC16_INIT;
    for(DataSize i=0; i<len; ++i){
        crc ^= data[i];
        for(int b=0; b<8; ++b){
            crc = (crc & 1) ? (CRC16Code)((crc >> 1) ^ poly) : (CRC16Code)(crc >> 1);
        }
    }
    return crc;
}
bool crc16CheckAndCorrect(uint8_t* data, DataSize len, CRC16Code expected_crc){
    if(len == 0 || len > 13) return false;
    CRC16Code actual = crc16Generate(data, len);
    if(actual == expected_crc) return true;
    CRC16Code delta = (CRC16Code)(actual ^ expected_crc);

    const CRC16Code* row = &crc16_13b_syndromes[8 * (13 - len)];
    for(DataSize p=0; p<(DataSize)(len * 8); ++p){
        if(row[p] == delta){
            data[p >> 3] ^= (uint8_t)(1u << (p & 7));
            return true;
        }
    }
    return false;
}


static uint8_t request_buffer[REQ_BUFFER_MAX_B_SIZE];
static uint8_t request_buffer_index = 0;
static DataSize current_data_size = 0;

bool feedByte(uint8_t byte){
    if(request_buffer_index < SIGNATURE_B_SIZE){
        if(byte == REQ_SIGNATURE[request_buffer_index]){
            request_buffer[request_buffer_index] = byte;
            request_buffer_index++;
        }else{
            request_buffer_index = 0;
            current_data_size = 0;
        }
        return false;
    }
    
    if(request_buffer_index-DATA_SIZE_B_OFFSET < DATA_SIZE_B_SIZE){
        request_buffer[request_buffer_index] = byte;
        request_buffer_index++;
    }
    if(request_buffer_index == DATA_B_OFFSET){
        DataSize data_size;
        std::memcpy(&data_size, request_buffer+DATA_SIZE_B_OFFSET, sizeof(DataSize));
        if(data_size > REQUEST_ID_B_SIZE+STAT_OPCODE_B_SIZE+REQ_MAX_PAYLOAD_B_SIZE){
            request_buffer_index = 0;
        }else current_data_size = data_size;
        return false;
    }
    if(request_buffer_index >= DATA_B_OFFSET){
        if(request_buffer_index-DATA_B_OFFSET >= current_data_size+CRC_B_SIZE){
            request_buffer_index = 0;
            current_data_size = 0;
            return false;
        }
        request_buffer[request_buffer_index] = byte;
        request_buffer_index++;
        if(request_buffer_index-DATA_B_OFFSET == current_data_size+CRC_B_SIZE){
            DataSize data_size = current_data_size;
            CRC16Code crc_code; std::memcpy(&crc_code, request_buffer+DATA_B_OFFSET+data_size, sizeof(CRC16Code));
            request_buffer_index = 0;
            current_data_size = 0;
            return crc16CheckAndCorrect(request_buffer+DATA_B_OFFSET, data_size, crc_code);
        }
    }
}
void dispatchRequest(){
    DispatcherRequest cmd;
    std::memcpy(&cmd.req_id, request_buffer+REQUEST_ID_B_OFFSET, sizeof(RequestId)); 
    std::memcpy(&cmd.opcode, request_buffer+STAT_OPCODE_B_OFFSET, sizeof(ReqOpCode)); 
    std::memcpy(&cmd.payload, request_buffer+DATA_B_OFFSET, REQ_MAX_PAYLOAD_B_SIZE); 

    ReqOpCode opcode_category = cmd.opcode & OpCodeCategMask;
    if(opcode_category == OpCodeCategories::OP_SET_CONF){
        switch(cmd.opcode){
        case OpCodeEnum::OP_RESET_CONF:
            current_settings = Settings();
            break;
        case OpCodeEnum::OP_SET_ID:
            std::memcpy(&current_settings.motor_id, cmd.payload, sizeof(ConfMotorId));
            break;
        case OpCodeEnum::OP_SET_HOME:
            std::memcpy(&current_settings.home_position, cmd.payload, sizeof(ConfHomeAngle));
            if(current_settings.home_position > CONF_MAX_HOME_ANGLE) current_settings.home_position = CONF_MAX_HOME_ANGLE;
            break;
        case OpCodeEnum::OP_SET_ANG_LIM:
            std::memcpy(&current_settings.min_angle, cmd.payload, sizeof(ConfAngle));
            std::memcpy(&current_settings.max_angle, cmd.payload+CONF_ANGLE_B_SIZE, sizeof(ConfAngle));
            if(current_settings.min_angle > current_settings.max_angle){
                ConfAngle tmp = current_settings.max_angle;
                current_settings.max_angle = current_settings.min_angle;
                current_settings.min_angle = tmp;
            }else if(current_settings.max_angle != 0 && current_settings.min_angle == current_settings.max_angle){
                current_settings.min_angle = current_settings.max_angle - 1000;
            }
            break;
        case OpCodeEnum::OP_SET_MAX_SPEED:
            std::memcpy(&current_settings.max_speed, cmd.payload, sizeof(ConfSpeed));
            if(current_settings.max_speed > CONF_MAX_SPEED) current_settings.max_speed = CONF_MAX_SPEED;
            if(current_settings.max_speed == 0) current_settings.max_speed = CONF_MIN_SPEED;
            break;
        case OpCodeEnum::OP_SET_MAX_ACCEL:
            std::memcpy(&current_settings.max_accel, cmd.payload, sizeof(ConfAccel));
            current_settings.max_accel = abs(current_settings.max_accel);
            if(current_settings.max_accel > CONF_MAX_ACCEL) current_settings.max_accel = CONF_MAX_ACCEL;
            break;
        case OpCodeEnum::OP_INV_DIR:
            current_settings.basic_direction = (ConfDir)(!current_settings.basic_direction);
            break;
        default: return;
        }
        updateSettings();
        ExecuterResponse response = ExecuterResponse();
        response.req_id = cmd.req_id; response.req_opcode = cmd.opcode;
        response.res_code = ResCodeEnum::RES_COMPLETED;
        dispatchResponse(response);
    }else if(opcode_category == OpCodeCategories::OP_ACTION){
        if(cmd.opcode == OpCodeEnum::OP_PAUSE || cmd.opcode == OpCodeEnum::OP_SKIP){
            ExecuterUrgentAction action = ExecuterUrgentAction();
            action.req_id = cmd.req_id; action.opcode = cmd.opcode;
            if(xQueueSend(urgent_actions_queue, &action, 0) == errQUEUE_FULL){
                ExecuterResponse response = ExecuterResponse();
                response.req_id = cmd.req_id; response.req_opcode = cmd.opcode;
                response.res_code = ResCodeEnum::RES_QUEUE_FULL;
                dispatchResponse(response);
            }
        }else{
            ExecuterAction action = ExecuterAction();
            action.req_id = cmd.req_id; action.opcode = cmd.opcode;
            switch(cmd.opcode){
            case OpCodeEnum::OP_MOVE_ABS:
                std::memcpy(&action.angle, cmd.payload, sizeof(ActAngle));
                std::memcpy(&action.speed, cmd.payload+ACT_ANGLE_B_SIZE, sizeof(ActSpeed));
                std::memcpy(&action.accel, cmd.payload+ACT_ANGLE_B_SIZE+ACT_SPEED_B_SIZE, sizeof(ActAccel));
                break;
            case OpCodeEnum::OP_MOVE_REL:
                std::memcpy(&action.angle, cmd.payload, sizeof(ActAngle));
                std::memcpy(&action.speed, cmd.payload+ACT_ANGLE_B_SIZE, sizeof(ActSpeed));
                std::memcpy(&action.accel, cmd.payload+ACT_ANGLE_B_SIZE+ACT_SPEED_B_SIZE, sizeof(ActAccel));
                break;
            case OpCodeEnum::OP_MOVE_SPEED:
                std::memcpy(&action.dir, cmd.payload, sizeof(ActDir));
                std::memcpy(&action.speed, cmd.payload+ACT_DIR_B_SIZE, sizeof(ActSpeed));
                std::memcpy(&action.accel, cmd.payload+ACT_DIR_B_SIZE+ACT_SPEED_B_SIZE, sizeof(ActAccel));
                break;
            case OpCodeEnum::OP_MOVE_HOME:
                action.angle = 0;
                std::memcpy(&action.speed, cmd.payload, sizeof(ActSpeed));
                std::memcpy(&action.accel, cmd.payload+ACT_SPEED_B_SIZE, sizeof(ActAccel));
                break;
            default: return;
            }
            if(xQueueSend(seq_actions_queue, &action, 0) == errQUEUE_FULL){
                ExecuterResponse response = ExecuterResponse();
                response.req_id = cmd.req_id; response.req_opcode = cmd.opcode;
                response.res_code = ResCodeEnum::RES_QUEUE_FULL;
                dispatchResponse(response);
            }
        }
    }else if(opcode_category == OpCodeCategories::OP_GET_DATA){
        if(cmd.opcode == OpCodeEnum::OP_GET_ID || cmd.opcode == OpCodeEnum::OP_GET_CONF){
            ExecuterResponse response = ExecuterResponse();
            response.req_id = cmd.req_id; response.req_opcode = cmd.opcode;
            response.res_code = ResCodeEnum::RES_COMPLETED;
            std::memcpy(response.payload, &current_settings, sizeof(Settings));
            dispatchResponse(response);
        }else if(cmd.opcode >= MIN_STAT_OPCODE && cmd.opcode <= MAX_STAT_OPCODE){
            ExecuterUrgentAction action = ExecuterUrgentAction();
            action.req_id = cmd.req_id; action.opcode = cmd.opcode;
            if(xQueueSend(urgent_actions_queue, &action, 0) == errQUEUE_FULL){
                ExecuterResponse response = ExecuterResponse();
                response.req_id = cmd.req_id; response.req_opcode = cmd.opcode;
                response.res_code = ResCodeEnum::RES_QUEUE_FULL;
                dispatchResponse(response);
            }
        }
    }
}
void dispatchResponse(ExecuterResponse response){
    ReqOpCode opcode_category = response.req_opcode & OpCodeCategMask;
    if(opcode_category == OpCodeCategories::OP_SET_CONF) return;

    uint8_t response_buffer[RES_BUFFER_MAX_B_SIZE];
    DataSize response_size = PAYLOAD_B_OFFSET;

    if(opcode_category == OpCodeCategories::OP_GET_DATA){
        Status status;
        Settings settings;    
        std::memcpy(&status, response.payload, sizeof(Status));
        std::memcpy(&settings, response.payload, sizeof(Settings));

        switch(response.req_opcode){
        case OpCodeEnum::OP_GET_STATUS:
            std::memcpy(response_buffer+response_size, &status.curr_request, REQUEST_ID_B_SIZE);
            response_size += REQUEST_ID_B_SIZE;
            std::memcpy(response_buffer+response_size, &status.is_paused, ACT_RES_STATE_B_SIZE);
            response_size += ACT_RES_STATE_B_SIZE;
            std::memcpy(response_buffer+response_size, &status.curr_angle, CONF_ANGLE_B_SIZE);
            response_size += CONF_ANGLE_B_SIZE;
            std::memcpy(response_buffer+response_size, &status.curr_speed, CONF_SPEED_B_SIZE);
            response_size += CONF_SPEED_B_SIZE;
            std::memcpy(response_buffer+response_size, &status.raw_angle, ACT_RES_RAW_ANGLE_B_SIZE);
            response_size += ACT_RES_RAW_ANGLE_B_SIZE;
            std::memcpy(response_buffer+response_size, &status.target_angle, CONF_ANGLE_B_SIZE);
            response_size += CONF_ANGLE_B_SIZE;
            std::memcpy(response_buffer+response_size, &status.target_speed, CONF_SPEED_B_SIZE);
            response_size += CONF_SPEED_B_SIZE;
            std::memcpy(response_buffer+response_size, &status.target_accel, CONF_ACCEL_B_SIZE);
            response_size += CONF_ACCEL_B_SIZE;
            break;
        case OpCodeEnum::OP_GET_CURR_REQ:
            std::memcpy(response_buffer+response_size, &status.curr_request, REQUEST_ID_B_SIZE);
            response_size += REQUEST_ID_B_SIZE;
            break;
        case OpCodeEnum::OP_IS_PAUSED:
            std::memcpy(response_buffer+response_size, &status.is_paused, ACT_RES_STATE_B_SIZE);
            response_size += ACT_RES_STATE_B_SIZE;
            break;
        case OpCodeEnum::OP_GET_ANGLE:
            std::memcpy(response_buffer+response_size, &status.curr_angle, CONF_ANGLE_B_SIZE);
            response_size += CONF_ANGLE_B_SIZE;
            break;
        case OpCodeEnum::OP_GET_SPEED:
            std::memcpy(response_buffer+response_size, &status.curr_speed, CONF_SPEED_B_SIZE);
            response_size += CONF_SPEED_B_SIZE;
            break;
        case OpCodeEnum::OP_GET_RAW:
            std::memcpy(response_buffer+response_size, &status.raw_angle, ACT_RES_RAW_ANGLE_B_SIZE);
            response_size += ACT_RES_RAW_ANGLE_B_SIZE;
            break;
        case OpCodeEnum::OP_GET_TAR_ANGLE:
            std::memcpy(response_buffer+response_size, &status.target_angle, CONF_ANGLE_B_SIZE);
            response_size += CONF_ANGLE_B_SIZE;
            break;
        case OpCodeEnum::OP_GET_TAR_SPEED:
            std::memcpy(response_buffer+response_size, &status.target_speed, CONF_SPEED_B_SIZE);
            response_size += CONF_SPEED_B_SIZE;
            break;
        case OpCodeEnum::OP_GET_TAR_ACCEL:
            std::memcpy(response_buffer+response_size, &status.target_accel, CONF_ACCEL_B_SIZE);
            response_size += CONF_ACCEL_B_SIZE;
            break;
        case OpCodeEnum::OP_GET_ID:
            std::memcpy(response_buffer+response_size, &settings.motor_id, CONF_MOTOR_ID_B_SIZE);
            response_size += CONF_MOTOR_ID_B_SIZE;
            break;
        case OpCodeEnum::OP_GET_CONF:
            std::memcpy(response_buffer+response_size, &settings.motor_id, CONF_MOTOR_ID_B_SIZE);
            response_size += CONF_MOTOR_ID_B_SIZE;
            std::memcpy(response_buffer+response_size, &settings.home_position, CONF_HOME_ANGLE_B_SIZE);
            response_size += CONF_HOME_ANGLE_B_SIZE;
            std::memcpy(response_buffer+response_size, &settings.min_angle, CONF_ANGLE_B_SIZE);
            response_size += CONF_ANGLE_B_SIZE;
            std::memcpy(response_buffer+response_size, &settings.max_angle, CONF_ANGLE_B_SIZE);
            response_size += CONF_ANGLE_B_SIZE;
            std::memcpy(response_buffer+response_size, &settings.max_speed, CONF_SPEED_B_SIZE);
            response_size += CONF_SPEED_B_SIZE;
            std::memcpy(response_buffer+response_size, &settings.max_accel, CONF_ACCEL_B_SIZE);
            response_size += CONF_ACCEL_B_SIZE;
            std::memcpy(response_buffer+response_size, &settings.basic_direction, CONF_DIR_B_SIZE);
            response_size += CONF_DIR_B_SIZE;
            break;
        default: break;
        }
    }
    DataSize data_size = response_size - DATA_B_OFFSET;
    response_size += CRC_B_SIZE;

    std::memcpy(response_buffer, RES_SIGNATURE, SIGNATURE_B_SIZE);
    std::memcpy(response_buffer+DATA_SIZE_B_OFFSET, &data_size, DATA_SIZE_B_SIZE);
    std::memcpy(response_buffer+REQUEST_ID_B_OFFSET, &response.req_id, REQUEST_ID_B_SIZE);
    std::memcpy(response_buffer+STAT_OPCODE_B_OFFSET, &response.res_code, STAT_OPCODE_B_SIZE);
    CRC16Code crc_code = crc16Generate(response_buffer+DATA_SIZE_B_OFFSET, data_size);
    std::memcpy(response_buffer+DATA_SIZE_B_OFFSET+data_size, &crc_code, CRC_B_SIZE);
    
    Serial.write(response_buffer, response_size);
}

void dispatchTaskLoop(void *arg){
    while(true){
        while(Serial.available()){
            if(feedByte((uint8_t)Serial.read())){
                dispatchRequest();
            }
        }

        while(uxQueueMessagesWaiting(response_queue) > 0){
            ExecuterResponse executer_response;
            if(xQueueReceive(response_queue, &executer_response, 0) != pdTRUE) break;
            dispatchResponse(executer_response);
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}