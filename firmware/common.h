#ifndef COMMON_H
#define COMMON_H


#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <cstdint>
#include <cstring>


#define AS5600_SDA_PIN      21
#define AS5600_SCL_PIN      22
#define AS5600_DIR_PIN      19
#define TMC2209_EN_PIN      13
#define TMC2209_STEP_PIN    27
#define TMC2209_DIR_PIN     26
#define TMC2209_RX_PIN      16
#define TMC2209_TX_PIN      17

#define AS5600_ADDR          0x36
#define AS5600_CONF_REG      0x07
#define AS5600_RAW_ANGLE_H   0x0C
#define AS5600_RAW_ANGLE_L   0x0D
#define AS5600_RESOLUTION    4096
#define TMC2209_ADDR         0x00
#define TMC2209_R_SENSE      0.11f
#define NEMA_STEPS_PER_REV   200
#define NEMA_FREQ_DIVISOR    (360000UL / NEMA_STEPS_PER_REV)

#define CONF_MAX_HOME_ANGLE  360000   // mDeg
#define CONF_MIN_HOME_ANGLE  0        // mDeg
#define CONF_MAX_ANGLE_LIM   180000   // mDeg
#define CONF_MIN_ANGLE_LIM   -180000  // mDeg
#define CONF_MAX_SPEED       1500000  // mDeg/s
#define CONF_MIN_SPEED       7        // mDeg/s
#define CONF_MAX_ACCEL       8000     // Deg/(s^2)

const uint32_t REQ_SIGNATURE[4] = {0x75, 0x09, 0x6D, 0x69};
const uint32_t RES_SIGNATURE[4] = {0x75, 0x09, 0x6D, 0x6F};

#define SIGNATURE_B_SIZE        4
#define DATA_SIZE_B_SIZE        1
#define REQUEST_ID_B_SIZE       2
#define STAT_OPCODE_B_SIZE      1
#define STATUS_B_SIZE           1
#define REQ_MAX_PAYLOAD_B_SIZE  10
#define RES_MAX_PAYLOAD_B_SIZE  23
#define CRC_B_SIZE              2
#define DATA_SIZE_B_OFFSET      (SIGNATURE_B_SIZE)
#define DATA_B_OFFSET           (DATA_SIZE_B_OFFSET+DATA_SIZE_B_SIZE)
#define REQUEST_ID_B_OFFSET     (DATA_B_OFFSET)
#define STAT_OPCODE_B_OFFSET    (REQUEST_ID_B_OFFSET+REQUEST_ID_B_SIZE)
#define PAYLOAD_B_OFFSET        (STAT_OPCODE_B_OFFSET+STAT_OPCODE_B_SIZE)
#define REQ_BUFFER_MAX_B_SIZE   (PAYLOAD_B_OFFSET+REQ_MAX_PAYLOAD_B_SIZE+CRC_B_SIZE)
#define RES_BUFFER_MAX_B_SIZE   (PAYLOAD_B_OFFSET+RES_MAX_PAYLOAD_B_SIZE+CRC_B_SIZE)

#define CONF_MOTOR_ID_B_SIZE    4
#define CONF_ANGLE_B_SIZE       4
#define CONF_SPEED_B_SIZE       4
#define CONF_ACCEL_B_SIZE       2
#define CONF_DIR_B_SIZE         1
#define CONF_HOME_ANGLE_B_SIZE  4

#define ACT_ANGLE_RESOLUTION      1000
#define ACT_ANGLE_FULL_CIRCLE     (360*ACT_ANGLE_RESOLUTION)
#define ACT_DIR_B_SIZE            1
#define ACT_ANGLE_B_SIZE          (CONF_ANGLE_B_SIZE)
#define ACT_SPEED_B_SIZE          (CONF_SPEED_B_SIZE)
#define ACT_ACCEL_B_SIZE          (CONF_ACCEL_B_SIZE)
#define ACT_RES_PAYLOAD_B_SIZE    28
#define ACT_RES_RAW_ANGLE_B_SIZE  2
#define ACT_RES_STATE_B_SIZE      1

typedef uint16_t   CRC16Code;  // from CRC_B_SIZE
typedef uint16_t   RequestId;  // from REQUEST_ID_B_SIZE
typedef uint8_t    ReqOpCode;  // from OPCODE_B_SIZE
typedef uint8_t    ResStatus;  // from STATUS_B_SIZE
typedef uint8_t    DataSize;   // from CRC_B_SIZE

typedef uint32_t  ConfMotorId;    // from CONF_MOTOR_ID_B_SIZE
typedef int32_t   ConfAngle;      // from CONF_ANGLE_B_SIZE
typedef uint32_t  ConfSpeed;      // from CONF_SPEED_B_SIZE
typedef int16_t   ConfAccel;      // from CONF_ACCEL_B_SIZE
typedef uint8_t   ConfDir;        // from CONF_DIR_B_SIZE
typedef uint32_t  ConfHomeAngle;  // from CONF_HOME_ANGLE_B_SIZE 

typedef int8_t     ActDir; // from ACT_DIR_B_SIZE
typedef ConfAngle  ActAngle;
typedef ConfSpeed  ActSpeed;
typedef ConfAccel  ActAccel;

typedef uint8_t    StatState;      // from ACT_RES_STATE_B_SIZE 
typedef ConfAngle  StatCurrAngle;
typedef ConfSpeed  StatCurrSpeed;
typedef uint16_t   StatRawAngle;   // FROM ACT_RES_RAW_ANGLE_B_SIZE
typedef ConfAngle  StatTargAngle;
typedef ConfSpeed  StatTarSpeed;
typedef ConfAccel  StatTarAccel;

typedef int32_t LargeRawAngle;


// --- settings -----------------------------------------------------------------------------------
struct Settings{ // packed size: 23
    ConfMotorId    motor_id = 0; 
    ConfHomeAngle  home_position = 0;           // in mDeg
    ConfAngle      min_angle = 0;               // in mDeg
    ConfAngle      max_angle = 0;               // in mDeg
    ConfSpeed      max_speed = CONF_MAX_SPEED;  // absolute value in mDeg/s
    ConfAccel      max_accel = CONF_MAX_ACCEL;  // in Deg/(s^2)
    ConfDir        basic_direction = 0;
};
Settings current_settings;

void loadSettings();
void updateSettings();


// --- inter core communication -------------------------------------------------------------------
QueueHandle_t seq_actions_queue;
QueueHandle_t urgent_actions_queue;
QueueSetHandle_t actions_queue_set;
QueueHandle_t response_queue;
struct ExecuterAction{
    RequestId  req_id;
    ReqOpCode  opcode;
    ActDir     dir = +1;    // +1: clockwise, -1: counterclockwise (only for OpCodeEnum::OP_MOVE_SPEED)
    ActAngle   angle = 0;   // in mDeg
    ActSpeed   speed = 0;   // absolute value in mDeg/s
    ActAccel   accel = 0;   // in Deg/(s^2)
};
struct ExecuterUrgentAction{
    RequestId     req_id;
    ReqOpCode     opcode;
};
struct ExecuterResponse{
    RequestId  req_id;
    ReqOpCode  req_opcode;
    ResStatus  res_code;
    uint8_t    payload[ACT_RES_PAYLOAD_B_SIZE];
};

struct Status{ // packed size: 23
    RequestId      curr_request;
    StatState      is_paused;
    StatCurrAngle  curr_angle;    // in mDeg (from home, counting from start of motion)
    StatCurrSpeed  curr_speed;    // in mDeg/s
    StatRawAngle   raw_angle;     // between 0 and AS5600_RESOLUTION
    StatTargAngle  target_angle;  // in mDeg
    StatTarSpeed   target_speed;  // absolute value in mDeg/s
    StatTarAccel   target_accel;  // in Deg/(s^2)
};

void dispatchTaskLoop(void *arg);
void executeTaskLoop(void *arg);
void setupMotor();
void setupAngleSensor();


// --- dispatcher ---------------------------------------------------------------------------------
struct DispatcherRequest{
    RequestId req_id;
    ReqOpCode opcode;
    uint8_t payload[REQ_MAX_PAYLOAD_B_SIZE];
};

#define OpCodeCategMask 0xF0
enum OpCodeCategories: ReqOpCode{
    OP_SET_CONF  = 0x00,
    OP_ACTION    = 0x10,
    OP_GET_DATA  = 0x20,
};
enum OpCodeEnum: ReqOpCode{
    OP_RESET_CONF     = 0x00,  // payload: -
    OP_SET_ID         = 0x01,  // payload: unit32 id 
    OP_SET_HOME       = 0x02,  // payload: uint32 angle (between 0 and 360000 mDeg)
    OP_SET_ANG_LIM    = 0x03,  // payload: int32 min, int32 max (between -180000 and 180000 mDeg)
    OP_SET_MAX_SPEED  = 0x04,  // payload: uint32 max_speed (between 7 and 1500000 mDeg/s)
    OP_SET_MAX_ACCEL  = 0x05,  // payload: int16 max absolute value of accel (between 0 and 8000 Deg/(s^2))
    OP_INV_DIR        = 0x06,  // payload: -
    
    OP_MOVE_ABS       = 0x10,  // payload: int32 angle, uint32 speed, int16 accel
    OP_MOVE_REL       = 0x11,  // payload: int32 delta, uint32 speed, int16 accel
    OP_MOVE_SPEED     = 0x12,  // payload: int8 dir, uint32 speed, int16 accel (ignores angle limits, dir: +1 - clockwise, -1 - counterclockwise)
    OP_MOVE_HOME      = 0x13,  // payload: uint32 speed, int16 accel
    OP_PAUSE          = 0x14,  // payload: -
    OP_SKIP           = 0x15,  // payload: -

    OP_GET_STATUS     = 0x20,  // return: status structure
    OP_GET_CURR_REQ   = 0x21,  // return: uint16 current req_id
    OP_IS_PAUSED      = 0x22,  // return: uint8 isPaused: 0 - no, 1 - yes
    OP_GET_ANGLE      = 0x23,  // return: int32 angle relative to home (from start of motion)
    OP_GET_SPEED      = 0x24,  // return: uint32 absolute current speed in mDeg/s
    OP_GET_RAW        = 0x25,  // return: uint16 raw as5600 angle
    OP_GET_TAR_ANGLE  = 0x26,  // return: int32 target angle relative to home
    OP_GET_TAR_SPEED  = 0x27,  // return: uint32 target absolute speed in mDeg/s
    OP_GET_TAR_ACCEL  = 0x28,  // return: int16 target absolute accel in Deg/(s^2)
    OP_GET_ID         = 0x29,  // return: uint32 id of this motor block
    OP_GET_CONF       = 0x2A,  // return: config structure
};
#define MIN_STAT_OPCODE 0x20
#define MAX_STAT_OPCODE 0x28


enum ResCodeEnum: ResStatus{
    RES_STARTED      = 0x00,  // 
    RES_COMPLETED    = 0x01,  // payload: return data
    RES_HIT_LIMITS   = 0x02,  // angle limits reached
    RES_QUEUE_FULL   = 0x03,  //   
    RES_ENDLESS_ACT  = 0x04,  // action never get to target
};


#endif