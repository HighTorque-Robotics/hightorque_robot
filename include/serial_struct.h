#ifndef HIGHTORQUE_SERIAL_STRUCT_H
#define HIGHTORQUE_SERIAL_STRUCT_H


#include <stdint.h>


#define  PROT_DATA_LEN          506
#define  PROT_HEAD              0xF7
#define  PROT_FDCAN_STATE_LEN   3


#define  MODE_NULL              0  // 未定义
#define  MODE_COMM_VERSION      1  // 通信板版本号
#define  MODE_COMM_INIT         2  // 通信板初始化
#define  MODE_FDCAN_PARAM       3  // 自定义 fdcan 的波特率
#define  MODE_CACHE_NUM         4  // 设置缓存的数量

#define  MODE_FDCAN_PASS        10  // fdcan 透传
#define  MODE_MOTOR_STATE       20  // 查询电机状态
#define  MODE_MOTOR_VERSION     21  // 电机版本号
#define  MODE_MOTOR_MODEL       22  // 电机型号
#define  MODE_MOTOR_POS_RESET   23  // 重置电机零位

#define  MODE_POSITION              0X80
#define  MODE_VELOCITY              0X81
#define  MODE_TORQUE                0X82
#define  MODE_VOLTAGE               0X83
#define  MODE_CURRENT               0X84
#define  MODE_STOP                  0X85
#define  MODE_BRAKE                 0X86
#define  MODE_RESET                 0X87
#define  MODE_BR_ENGAGE             0X89

#define  MODE_VEL_ACC               0X90
#define  MODE_POS_VEL_TQE           0X92
#define  MODE_POS_VEL_ACC           0X95
#define  MODE_POS_VEL_TQE_KP_KD     0X98

#pragma pack(1)

#if defined(_MSC_VER)
typedef enum : uint8_t
{
    TINT16_NOHDR = 0,
    TINT16,
    TINT32,
    TFLOAT,
} data_type_t;


typedef enum : uint8_t
{
    QUERY_MODE_FAULT_POS_VEL_TQE = 11,
    QUERY_MODE_FAULT_TEMP_POS_VEL_TQE,
    QUERY_MODE_FAULT_CD_CQ,
    QUERY_VBUS_TMOS_TMOTOR = 15,
    QUERY_MODE_FAULT_TEMP_POS_VEL_TQE_BR,
} prot_query_t;
#else
typedef enum __attribute__((packed))
{
    TINT16_NOHDR = 0,
    TINT16,
    TINT32,
    TFLOAT,
} __attribute__((packed)) data_type_t;


typedef enum __attribute__((packed))
{
    QUERY_MODE_FAULT_POS_VEL_TQE = 11,
    QUERY_MODE_FAULT_TEMP_POS_VEL_TQE,
    QUERY_MODE_FAULT_CD_CQ,
    QUERY_VBUS_TMOS_TMOTOR = 15,
    QUERY_MODE_FAULT_TEMP_POS_VEL_TQE_BR,
} __attribute__((packed)) prot_query_t;
#endif


/* fdcan 相关 */
#if defined(_MSC_VER)
typedef enum : int8_t
{
    FDCAN_STATUS_UNKNOWN = -1,    // 状态无效
    FDCAN_STATUS_OK,             // 正常
    FDCAN_STATUS_ERROR_WARNING,  // 错误警告--位错误、CRC错误、ACK错误、格式错误（可自行恢复）
    FDCAN_STATUS_ERROR_PASSIVE,  // 被动错误--表现：不在发送，但可接收
    FDCAN_STATUS_BUS_OFF,        // 总线关闭--表现：不在发送或接收任何数据
} fdcan_fault_t;
#else
typedef enum __attribute__((packed))
{
    FDCAN_STATUS_UNKNOWN = -1,    // 状态无效
    FDCAN_STATUS_OK,             // 正常
    FDCAN_STATUS_ERROR_WARNING,  // 错误警告--位错误、CRC错误、ACK错误、格式错误（可自行恢复）
    FDCAN_STATUS_ERROR_PASSIVE,  // 被动错误--表现：不在发送，但可接收
    FDCAN_STATUS_BUS_OFF,        // 总线关闭--表现：不在发送或接收任何数据
} __attribute__((packed)) fdcan_fault_t;
#endif


typedef struct 
{
    fdcan_fault_t fault;   // 错误码
    uint8_t tx_err_num;    // 发送错误计数
    uint8_t rx_err_num;    // 接收错误计数
} fdcan_state_s;


typedef struct
{
    uint16_t arb_pre;
    uint16_t arb_sjw;
    uint16_t arb_seg1;
    uint16_t arb_seg2;

    uint16_t data_pre;
    uint16_t data_sjw;
    uint16_t data_seg1;
    uint16_t data_seg2;
} fdcan_param_s;


typedef struct 
{
    union 
    {
        struct 
        {
            uint8_t brs_flag : 1;
            uint8_t fdcan_flag : 1;
            uint8_t id_flag : 1;
            uint8_t send_flag: 1;
            uint8_t xxx : 4;  // 占位，暂时无作用
        };
        uint8_t data;
    };
} fdcan_config_s;


typedef struct
{
    uint32_t id;
    fdcan_config_s config;
    uint8_t len;
    uint8_t data[64];
} fdcan_msg_s;



/* head */
typedef struct
{
    uint8_t head;
    uint8_t cmd;
    uint16_t len;
    uint8_t  crc_head;
    uint8_t  crc_data;
} prot_head_fields_s;


typedef struct
{
    union
    {
        prot_head_fields_s s;
        uint8_t raw[sizeof(prot_head_fields_s)];
    };
} prot_head_s;



/* 数据段 */
typedef struct 
{
    union 
    {
        struct 
        {
            uint8_t patch;
            uint8_t minor;
            uint8_t major;
        };
        uint32_t data32;
    };
} version_s;



typedef struct 
{
    int16_t vel;
    int16_t acc;
} contr_vel_acc_t;


typedef struct 
{
    int16_t pos;
    int16_t vel;
    int16_t tqe;
} contr_pos_vel_tqe_t;


typedef struct 
{
    int16_t pos;
    int16_t vel;
    int16_t acc;
} contr_pos_vel_acc_t;

typedef struct 
{
    int16_t pos;
    int16_t vel;
    int16_t tqe;
    int16_t kp;
    int16_t kd;
} contr_pos_vel_tqe_kp_kd_t;


typedef struct 
{
    uint8_t id;
    uint8_t fault;
    uint8_t mode;
    int16_t pos;
    int16_t vel;
    int16_t tqe;
} query_mode_fault_pos_vel_tqe_t;


typedef struct
{
    uint8_t id;
    uint8_t mode;
    uint8_t fault;
    int16_t temp;
    int16_t pos;
    int16_t vel;
    int16_t tqe;
} query_mode_fault_temp_pos_vel_tqe_t;


typedef struct
{
    uint8_t id;
    uint8_t mode;
    uint8_t fault;
    int16_t i_d;
    int16_t i_q;
} query_mode_fault_cd_cq_t;


typedef struct
{
    uint8_t id;
    int16_t v_bus;
    int16_t temp_mos;
    int16_t reserved;  // 固定 0
} query_vbus_tmos_tmotor_t;


typedef struct
{
    uint8_t id;
    uint8_t mode;
    uint8_t fault;
    int16_t temp;
    int16_t pos;
    int16_t vel;
    int16_t tqe;
    uint8_t br;
} query_mode_fault_temp_pos_vel_tqe_br_t;


typedef struct 
{
    uint8_t id;
    uint8_t patch;
    uint8_t minor;
    uint8_t major;
} prot_motor_version_t;


typedef struct 
{
    uint8_t id;
    uint8_t len;
    char data[20];
} prot_motor_model_t;


typedef struct 
{
    uint8_t id;
    uint8_t flag;
} prot_motor_flag_t;


typedef struct
{
    uint8_t query;
    union
    {
        query_mode_fault_pos_vel_tqe_t mfpvt[30];
        query_mode_fault_temp_pos_vel_tqe_t mftpvt[30];
        query_mode_fault_cd_cq_t mfcdcq[30];
        query_vbus_tmos_tmotor_t vtt[30];
        query_mode_fault_temp_pos_vel_tqe_br_t mftpvtbr[30];
    };
} prot_motor_state_t;




typedef struct 
{
    struct 
    {
        data_type_t data_type;
        prot_query_t query;
        union 
        {
            contr_vel_acc_t va[30];
            contr_pos_vel_tqe_t pvt[30];
            contr_pos_vel_acc_t pva[30];
            contr_pos_vel_tqe_kp_kd_t pvtpd[30];
            uint16_t raw16[(PROT_DATA_LEN - 2) / sizeof(uint16_t)];
            uint8_t raw8[PROT_DATA_LEN - 2];
        };
    };
} contr_t;





typedef struct
{
    prot_head_s head;
    union
    {
        struct
        {
            fdcan_state_s fdcan_state;
            union
            {
                fdcan_msg_s fdcan_msg;
                version_s version;
                prot_motor_state_t motor_state;
                prot_motor_flag_t motor_flag[30];
                prot_motor_version_t motor_version[(PROT_DATA_LEN - sizeof(fdcan_state_s)) / sizeof(prot_motor_version_t)];
                prot_motor_model_t motor_model[(PROT_DATA_LEN - sizeof(fdcan_state_s)) / sizeof(prot_motor_model_t)];
                uint8_t raw[PROT_DATA_LEN - sizeof(fdcan_state_s)];
            };
        } s;
        uint8_t raw[PROT_DATA_LEN];
    } data;
} prot_comm2cdc_s;


typedef struct
{
    prot_head_s head;
    union
    {
        fdcan_msg_s fdcan_msg;
        fdcan_param_s fdcan_param;
        contr_t contr;
        uint8_t raw[PROT_DATA_LEN];
    } data;
} prot_cdc2comm_s;

#pragma pack()


#endif
