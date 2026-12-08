/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Referee_System.h
  * @brief          : The header file of Referee_System.c
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef REFEREE_INFO_H
#define REFEREE_INFO_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"

/* Exported defines ----------------------------------------------------------*/

#define REFEREE_RXFRAME_LENGTH  136

/**
 * @brief Referee Communication protocol format
 */
#define FrameHeader_Length    5U   /*!< the length of frame header */
#define CMDID_Length          2U   /*!< the length of CMD ID */
#define CRC16_Length          2U   /*!< the length of CRC ID */

/**
 * @brief Cmd id
 */
#define GAME_STATUS_ID                    0x0001U  /*!< game status data */
#define GAME_RESULT_ID                    0x0002U  /*!< game result data */
#define GAME_ROBOTHP_ID                   0x0003U  /*!< robot HP data */
#define EVENE_DATA_ID                     0x0101U  /*!< site event data */
#define SUPPLY_ACTION_ID                  0x0102U  /*!< supply station action data */
#define REFEREE_WARNING_ID                0x0104U  /*!< referee warning data */
#define DART_INFO_ID                      0x0105U  /*!< dart shoot data */
#define ROBOT_STATUS_ID                   0x0201U  /*!< robot status data */
#define POWER_HEAT_ID                     0x0202U  /*!< real power heat data */
#define ROBOT_POSITION_ID                 0x0203U  /*!< robot position data */
#define ROBOT_BUFF_ID                     0x0204U  /*!< robot buff data */
#define AIR_SUPPORT_ID                    0x0205U  /*!< aerial robot energy data */
#define ROBOT_HURT_ID                     0x0206U  /*!< robot hurt data */
#define SHOOT_DATA_ID                     0x0207U  /*!< real robo t shoot data */
#define PROJECTILE_ALLOWANCE_ID           0x0208U  /*!< bullet remain data */
#define RFID_STATUS_ID                    0x0209U  /*!< RFID status data */
#define DART_CLIENT_CMD_ID                0x020AU  /*!< DART Client cmd data */
#define GROUND_ROBOT_POSITION_ID          0x020BU  /*!< ground robot position */
#define RADAR_MARAKING_DATA_ID            0x020CU  /*!< Radar marking progress*/
#define SENTRY_INFO_ID                    0X020DU  /*!< SENTRY make autonomous decisions*/
#define RADAR_INFO_ID                     0X020EU  /*!< RADAR make autonomous decisions*/

#define INTERACTIVE_DATA_ID               0x0301U  /*!< robot interactive data */
#define CUSTOM_CONTROLLER_ID              0x0302U  /*!< custom controller data */
#define MINIMAP_INTERACTIVE_ID            0x0303U  /*!< mini map interactive data */
#define KEYMOUSE_INFO_ID                  0x0304U  /*!< key mouse data according the image transmission */
#define MINIMAP_RECV_ID                   0x0305U  /*!< mini map receive data */
#define CUSTOM_CONTROLLER_INTERACTIVE_ID  0x0306U  /*!< mini map receive data */
#define MAP_SENTRY_DATA_ID                0x0307U  /*!< mini map sentry path */
#define MAP_ROBOT_DATA_ID                 0x0308U  /*!< mini map robot  path */
/**
 * @brief Robot id
 */
#define ROBOT_RED_HERO_ID                 0x0001U
#define ROBOT_RED_ENGINEER_ID             0x0002U
#define ROBOT_RED_3_INFANTEY_ID           0x0003U
#define ROBOT_RED_4_INFANTEY_ID           0x0004U
#define ROBOT_RED_5_INFANTEY_ID           0x0005U
#define ROBOT_RED_AERIAL_INFANTEY_ID      0x0006U
#define ROBOT_RED_SENTEY_INFANTEY_ID      0x0007U
#define ROBOT_RED_DART_INFANTEY_ID        0x0008U
#define ROBOT_RED_RADAR_INFANTEY_ID       0x0009U
#define ROBOT_RED_OUTPOST_INFANTEY_ID     0x0010U
#define ROBOT_RED_BASE_INFANTEY_ID        0x0011U

#define ROBOT_BLUE_HERO_ID                0x0101U
#define ROBOT_BLUE_ENGINEER_ID            0x0102U
#define ROBOT_BLUE_3_INFANTEY_ID          0x0103U
#define ROBOT_BLUE_4_INFANTEY_ID          0x0104U
#define ROBOT_BLUE_5_INFANTEY_ID          0x0105U
#define ROBOT_BLUE_AERIAL_INFANTEY_ID     0x0106U
#define ROBOT_BLUE_SENTEY_INFANTEY_ID     0x0107U
#define ROBOT_BLUE_DART_INFANTEY_ID       0x0108U
#define ROBOT_BLUE_RADAR_INFANTEY_ID      0x0109U
#define ROBOT_BLUE_OUTPOST_INFANTEY_ID    0x0110U
#define ROBOT_BLUE_BASE_INFANTEY_ID       0x0111U

/**
 * @brief client id
 */
#define CLIENT_RED_HERO_ID                0x0101U
#define CLIENT_RED_ENGINEER_ID            0x0102U
#define CLIENT_RED_3_INFANTEY_ID          0x0103U
#define CLIENT_RED_4_INFANTEY_ID          0x0104U
#define CLIENT_RED_5_INFANTEY_ID          0x0105U
#define CLIENT_RED_AERIAL_INFANTEY_ID     0x0106U

#define CLIENT_BLUE_HERO_ID               0x0165U
#define CLIENT_BLUE_ENGINEER_ID           0x0166U
#define CLIENT_BLUE_3_INFANTEY_ID         0x0167U
#define CLIENT_BLUE_4_INFANTEY_ID         0x0168U
#define CLIENT_BLUE_5_INFANTEY_ID         0x0169U
#define CLIENT_BLUE_AERIAL_INFANTEY_ID    0x016AU

/* Exported types ------------------------------------------------------------*/
/* cancel byte alignment */
#pragma  pack(1)

/**
 * @brief typedef structure that contains the information of frame header
 */
typedef struct
{
    uint8_t SOF; /*!< Data frame start byte, fixed value is 0xA5 */
    uint16_t Data_Length; /*!< the length of data in the data frame */
    uint8_t Seq; /*!< package serial number */
    uint8_t CRC8; /*!< Frame header CRC8 checksum */
} FrameHeader_TypeDef;


/**
 * @brief typedef structure that contains the information of game status, id: 0x0001U
 */
typedef struct
{
    /**
     * @brief the type of game,
              1:RMUC,
              2:RMUT,
              3:RMUA,
              4:RMUL,3v3,
              5:RMUL,1v1,
     */
    uint8_t game_type : 4;
    uint8_t game_progress : 4; /*!< the progress of game */
    uint16_t stage_remain_time; /*!< remain time of real progress */
    uint64_t SyncTimeStamp; /*!< unix time */
} game_status_t;

/**
 * @brief typedef structure that contains the information of game result, id: 0x0002U
 */
typedef struct
{
    /**
     * @brief the result of game
              0:draw
              1:Red wins
              2:Blue wins
     */
    uint8_t winner;
} game_result_t;

/**
 * @brief typedef structure that contains the information of robot HP data, id: 0x0003U
 */
typedef struct
{
    uint16_t ally_1_robot_HP;/*!< ally heavy combat HP */
    uint16_t reserved;  /*!< reserved bit */
    uint16_t ally_3_robot_HP; /*!< ally 3 Infantry HP */
    uint16_t ally_4_robot_HP; /*!< ally 4 Infantry HP */
    int16_t damage_difference;
    uint16_t ally_7_robot_HP; /*!< ally Sentry HP */
    uint16_t outpost_R_HP; /*!< Red Outpost HP */
    uint16_t ally_base_HP; /*!< ally Base HP */
    uint16_t outpost_B_HP; /*!< Blue Outpost HP */
    uint16_t enemy_base_HP; /*!< enemy Base HP */
    uint16_t ally_control_degree; /*!< ally cumulative control degree  */
    uint16_t enemy_control_degree; /*!< enemy cumulative control degree */

} game_robot_HP_t;

/**
 * @brief typedef structure that contains the information of site event data, id: 0x0101U
 */
typedef struct
{
    /**
     * @brief the event_data of site
              bit 0:  Status of the ally supply zone, 1 for occupied (applicable to both RMUL and RMUC)
              bit 1-2: Status of the ally small energy mechanism, 0 for inactive; 1 for activated; 2 for activation in progress.
              bit 3-4: Status of the ally large energy mechanism, 0 for inactive; 1 for activated; 2 for activation in progress.
 **************************************原应用英文撰写注释，奈何鄙人不才。后辈若有能力务必修改****************************************************************
              bit 5-7: R堡垒增益点激活状态：0为未激活；1为己方激活；2为对方激活；3为双方同时激活。仅在己方控制此增益点对应阵地时发送，否则发送4
              bit 8-10: ：B堡垒增益点激活状态：0为未激活；1为己方激活；2为对方激活；3为双方同时激活。仅在己方控制此增益点对应阵地时发送，否则发送4
              bit 11-13：R基地增益点激活状态：0为未激活；1为己方激活；2为对方激活；3为双方同时激活。仅在己方控制此增益点对应阵地时发送，否则发送4
              bit 14-16：B基地增益点激活状态：0为未激活；1为己方激活；2为对方激活；3为双方同时激活。仅在己方控制此增益点对应阵地时发送，否则发送4
              bit 17：己方制高点增益点激活状态，0为未激活；1为己方激活
              bit 18-19：R中央高地增益点激活状态：0为未激活；1为己方激活；2 为对方激活。仅在己方控制此增益点对应阵地时发送，否则发送3
              bit 20-21：B 中央高地增益点激活状态：0为未激活；1为己方激活；2为对方激活。仅在己方控制此增益点对应阵地时发送，否则发送3
              bit 22-24：R前哨增益点激活状态：0为未激活；1为己方激活；2为对方激活；3为双方同时激活。仅在己方控制此增益点对应阵地时发送，否则发送4
              bit 25-27：B前哨增益点激活状态：0为未激活；1为己方激活；2为对方激活；3为双方同时激活。仅在己方控制此增益点对应阵地时发送，否则发送4
              bit 28-29：R前哨阵地控制状态：0为己方完全控制；1为己方临时控制；2为己方未控制R前哨阵地
              bit 30-31：B前哨阵地控制状态：0为己方完全控制；1为己方临时控制；2为己方未控制B前哨阵地
    */
    uint32_t event_data;

    /**
 * @brief the event_data_2 of site
              bit 0-1：R基地阵地控制状态：0为己方完全控制；1为己方临时控制；2为己方未控制R基地阵地
              bit 2-3：B基地阵地控制状态：0为己方完全控制；1为己方临时控制；2为己方未控制B基地阵地
              bit 4-12：对方飞镖最后一次击中己方前哨站或己方基地的时间，单位：秒，范围为0-420，开局默认为0
              bit 13-15：对方飞镖最后一次击中己方前哨站或己方基地的具体目标：0为开局默认；1为R前哨站；2为基地固定目标；3为基地随机固定目标；4为基地随机移动目标；5为基地末端移动目标；6为B前哨站
              bit 16-17：R高地控制区（兼增益点）激活状态：0为未激活；1为己方激活；2为对方激活；3为双方同时激活（仅RMUL适用）
              bit 18-19：R高地控制区（兼增益点）控制状态：0为中立；1为己方控制；2为对方控制（仅RMUL适用）
              bit 20-21：B高地控制区（兼增益点）激活状态：0为未激活；1为己方激活；2为对方激活；3为双方同时激活（仅RMUL适用）
              bit 22-23：B高地控制区（兼增益点）控制状态：0为中立；1为己方控制；2为对方控制（仅RMUL适用）
              bit 24-25：中央控制区（兼增益点）激活状态：0为未激活；1为己方激活；2为对方激活；3为双方同时激活（仅RMUL适用）
              bit 26-27：中央控制区（兼增益点）控制状态：0为中立；1为己方控制；2为对方控制（仅RMUL适用）
              bit 28-31: Reserved
*/
    uint32_t event_data_2;
} event_data_t;

/**
 * @brief typedef structure that contains the warning  of Referee , id: 0x0104U
 */
typedef struct
{
    /**
   * @brief 己方最后一次受到判罚的等级：
            1: 双方黄牌,
            2: 黄牌,
            3: 红牌,
            4:判负,
   */
    uint8_t level;
    uint8_t offending_robot_id; /*!< 己方最后一次受到判罚的违规机器人ID（如红1机器人ID为1，蓝1机器人ID为101）  负和双方黄牌时，该值为0 */
    uint8_t count;      /*!< 己方最后一次受到判罚的违规机器人对应判罚等级的违规次数（开局默认为0） */
} referee_warning_t;

/**
 * @brief typedef structure that contains the information of dart, id: 0x0105U
 */
typedef struct
{
    uint8_t dart_remaining_time; /*!< 己方飞镖发射剩余时间，单位：秒   */
    uint16_t dart_info;
    /**
     * @brief dart_info
     *       bit 0-2 The most recent target hit by our side's dart is defaulted to 0 at the start,
                       where 1 indicates hitting the outpost, 2 indicates hitting the base's fixed target,
                       3 indicates hitting the base's random fixed target, and 4 indicates hitting the base's random moving target.
     *       bit 3-5 The cumulative hit count of the opponent's recently hit target (defaulting to 0 at the start, with a maximum of 4)
     *       bit 6-8 The currently selected target for the dart (defaulting to 0 at the start or when not selected/selecting the outpost,
                       1 for selecting the base's fixed target, 2 for selecting the base's random fixed target, 3 for selecting the base's random moving target)
     *       bit 9-15 Reserved
     */
} dart_info_t;


/**
 * @brief typedef structure that contains the information of robot status, id: 0x0201U
 */
typedef struct
{
    /**
     * @brief robot id
     *             0: robot none
     *             1: red hero
     *             2: red engineer
     *         3/4/5: red infantry
     *             6: red aerial
     *             7: red sentry
     *             8: red dart
     *             9: red radar station
     *           101: blue hero
     *           102: blue engineer
     *   103/104/105: blue infantry
     *           106: blue aerial
     *           107: blue sentry
     *           108: blue dart
     *           109: blue radar station
     */
    uint8_t robot_id;  /*!< 本机器人ID   */
    uint8_t robot_level; /*!< 机器人等级  */
    uint16_t current_HP; /*!< 机器人当前血量 */
    uint16_t maximum_HP; /*!< 机器人血量上限   */

    uint16_t shooter_barrel_cooling_value;  /*!< 机器人射击热量每秒冷却值   */
    uint16_t shooter_barrel_heat_limit; /*!< 机器人射击热量上限   */
    uint16_t chassis_power_limit; /*!< 机器人底盘功率上限    */
    float bullet_speed_limit; /*!< 机器人射击初速度上限    */
    /**
 * @brief  电源管理模块的输出情况：
    bit 0：gimbal口输出，0为无输出，1为24V输出
    bit 1：chassis口输出，0为无输出，1为24V输出
    bit 2：shooter口输出，0为无输出，1为24V输出
 */
    uint8_t mains_power_gimbal_output : 1;
    uint8_t mains_power_chassis_output : 1;
    uint8_t mains_power_shooter_output : 1;
} robot_status_t;

/**
 * @brief typedef structure that contains the information of power heat data, id: 0x0202U
 */
typedef struct
{
    /**
    * @brief  0-8 保留位

    */
    uint16_t buffer_energy; /*!< 缓冲能量（单位：J）     */
    uint16_t shooter_17mm_barrel_heat; /*!< 17mm发射机构的射击热量     */
    uint16_t shooter_42mm_barrel_heat; /*!< 42mm发射机构的射击热量     */
} power_heat_data_t;

/**
 * @brief typedef structure that contains the information of robot position data, id: 0x0203U
 */
typedef struct
{
    float x; /*!< position x coordinate, unit: m */
    float y; /*!< position y coordinate, unit: m */
    float angle; /*!< Position muzzle, unit: degrees */
} robot_pos_t;

/**
 * @brief typedef structure that contains the information of robot buff data, id: 0x0204U
 */
typedef struct
{
    uint8_t recovery_buff; /*!< 机器人回血增益（百分比，值为10表示每秒恢复血量上限的10%，不为整数时四舍五入）*/
    uint16_t cooling_buff; /*!< 机器人射击热量冷却增益具体值（直接值，值为x表示热量冷却增加x/s） */
    uint8_t defence_buff; /*!< 机器人防御增益（百分比，值为50表示50%防御增益）      */
    uint8_t vulnerability_buff; /*!< 机器人负防御增益（百分比，值为30表示-30%防御增益）      */
    uint16_t attack_buff; /*!< 机器人攻击增益（百分比，值为50表示50%攻击增益）      */
} buff_t;

/**
 * @brief typedef structure that contains the information of robot hurt, id: 0x0206U
 */
typedef struct
{
    uint8_t armor_id : 4; /*!< hurt armor id */
    /**
     * @brief hurt type
     *        0: armor hurt
     *        1: module offline
     *        2: over chassis power
     *        3:
     *        4:
     *        5: armor bump
     */
    uint8_t HP_deduction_reason : 4;
    uint16_t hit_sequence; /*!< 命中事件序号，每发命中后递增1，用于区分每一发命中
    （坐标系：以装甲模块检测面的左下角为原点O，沿检测面水平向右为x轴正方向、竖直向上为y轴正方向建立的平面直角坐标系）
 */
    int16_t hit_position_x; /*!< 命中位置x坐标（单位：mm）  */
    int16_t hit_position_y; /*!< 命中位置y坐标（单位：mm）  */
} hurt_data_t;

/**
 * @brief typedef structure that contains the information of real shoot data, id: 0x0207U
 */
typedef struct
{
    /**
 * @brief 弹丸类型：
        1：17mm弹丸
        2：42mm弹丸
 */
    uint8_t bullet_type;
    /**
 * @brief 发射机构ID：
        1：17mm发射机构
        2：保留位
        3：42mm发射机构
 */
    uint8_t shooter_number; /*!< 弹丸射速（单位：Hz） */
    uint8_t launching_frequency; /*!< 弹丸初速度（单位：m/s）  */
    float initial_speed;
} shoot_data_t;

/**
 * @brief typedef structure that contains the information of bullet remaining number, id: 0x0208U
 */
typedef struct
{
    uint16_t projectile_allowance_17mm;  /*!< 机器人自身拥有的17mm弹丸允许发弹量  */
    uint16_t projectile_allowance_42mm; /*!< 42mm弹丸允许发弹量  */
    uint16_t remaining_gold_coin; /*!< 剩余金币数量  */
    uint16_t projectile_allowance_fortress;  /*!< 堡垒增益点提供的储备允许发弹量；该值与机器人是否实际激活堡垒无关 */
} projectile_allowance_t;;

/**
 * @brief typedef structure that contains the information of RFID status, id: 0x0209U
 */
typedef struct
{
    /*!< bit位值为1/0的含义：是否已检测到该增益点RFID卡   */
    /**
* @brief rfid_status：
    bit 0：己方补给区
    bit 1：己方装配区增益点
    bit 2：R基地增益点
    bit 3：B基地增益点
    bit 4：R堡垒增益点
    bit 5：B堡垒增益点
    bit 6：R中央高地增益点
    bit 7：B中央高地增益点
    bit 8：R前哨增益点
    bit 9：B前哨增益点
    bit 10：己方制高点增益点
    bit 11：R高地控制区（兼增益点）（仅RMUL适用）
    bit 12：B高地控制区（兼增益点）（仅RMUL适用）
    bit 13：中央控制区（兼增益点）（仅RMUL适用）
    bit 14：己方地形跨越增益点（中央高地下方）
    bit 15：己方地形跨越增益点（中央高地上方）
    bit 16：对方地形跨越增益点（中央高地下方）
    bit 17：对方地形跨越增益点（中央高地上方）
    bit 18：己方地形跨越增益点（公路下方）
    bit 19：己方地形跨越增益点（公路上方）
    bit 20：对方地形跨越增益点（公路下方）
    bit 21：对方地形跨越增益点（公路上方）
    bit 22：己方地形跨越增益点（隧道）（靠近己方公路一侧下方）
    bit 23：己方地形跨越增益点（隧道）（靠近己方公路一侧中间）
    bit 24：己方地形跨越增益点（隧道）（靠近己方公路一侧上方）
    bit 25：地形跨越增益点（隧道）（靠近中央高地，且靠近己方梯形高地较低处）
    bit 26：地形跨越增益点（隧道）（靠近中央高地，且靠近己方梯形高地较中间处）
    bit 27：地形跨越增益点（隧道）（靠近中央高地，且靠近己方梯形高地较高处）
    bit 28：地形跨越增益点（隧道）（远离中央高地，且距离己方梯形高地较远处）
    bit 29：地形跨越增益点（隧道）（远离中央高地，且距离己方梯形高地中间处）
    bit 30：地形跨越增益点（隧道）（远离中央高地，且距离己方梯形高地较近处）
*/
    uint32_t rfid_status;

    /**
* @brief rfid_status_2：
    bit 0：对方地形跨越增益点（隧道）（靠近对方公路一侧下方）
    bit 1：对方地形跨越增益点（隧道）（靠近对方公路一侧中间）
    bit 2：对方地形跨越增益点（隧道）（靠近对方公路一侧上方）
    bit 3：地形跨越增益点（隧道）（靠近中央高地，且靠近对方梯形高地较低处）
    bit 4：地形跨越增益点（隧道）（靠近中央高地，且靠近对方梯形高地较中间处） 
    bit 5：地形跨越增益点（隧道）（靠近中央高地，且靠近对方梯形高地较高处）
    bit 6：地形跨越增益点（隧道）（远离中央高地，且距离对方梯形高地较远处）
    bit 7：地形跨越增益点（隧道）（远离中央高地，且距离对方梯形高地中间处）
    bit 8：地形跨越增益点（隧道）（远离中央高地，且距离对方梯形高地较近处）
*/
    uint16_t rfid_status_2;
} rfid_status_t;

/**
 * @brief typedef structure that contains the information of dart client data, id: 0x020AU
 */
typedef struct
{
    /**
    * @brief 当前飞镖发射站的状态： 1：关闭  2：正在开启或者关闭中  0：已经开启
 */
    uint8_t dart_launch_opening_status;
    uint8_t reserved; /*!< 保留位  */
    uint16_t target_change_time; /*!< 切换击打目标时的比赛剩余时间，单位：秒，无/未切换动作，默认为0  */
    uint16_t latest_launch_cmd_time; /*!< 最后一次操作手确定发射指令时的比赛剩余时间，单位：秒，初始值为0  */
} dart_client_cmd_t;

/**
 * @brief typedef structure that contains the information of robot position in mimi map, id: 0x020BU
 */
typedef struct
{
    float heavyengineer_x; /*!< 己方重装机器人位置x轴坐标，单位：m */
    float heavyengineer_y; /*!< 己方重装机器人位置y轴坐标，单位：m */
    float reserved_1;  /*!< 保留位 */
    float reserved_2;  /*!< 保留位 */
    float standard_3_x; /*!< 己方3号步兵机器人位置x轴坐标，单位：m */
    float standard_3_y; /*!< 己方3号步兵机器人位置y轴坐标，单位：m */
    float standard_4_x; /*!< 己方4号步兵机器人位置x轴坐标，单位：m */
    float standard_4_y; /*!< 己方4号步兵机器人位置y轴坐标，单位：m */
    float reserved_3;  /*!< 保留位 */
    float reserved_4;  /*!< 保留位 */
} ground_robot_position_t;

/**
 * @brief typedef structure that contains the information of robot mark, id: 0x020C
 */
typedef struct
{
    /**
    * @brief 对方机器人：在对应机器人被标记进度≥100时发送1，被标记进度<100时发送0。
                己方机器人：在对应机器人被标记进度≥50时发送1，被标记进度<50时发送0。
    bit 0：对方1号重装机器人易伤情况
    bit 1：保留位
    bit 2：对方3号步兵机器人易伤情况
    bit 3：对方4号步兵机器人易伤情况
    bit 4：保留位
    bit 5：对方哨兵机器人易伤情况
    bit 6：己方1号重装机器人特殊标识情况
    bit 7：保留位
    bit 8：己方3号步兵机器人特殊标识情况
    bit 9：己方4号步兵机器人特殊标识情况
    bit 10：保留位
    bit 11：己方哨兵机器人特殊标识情况
    bit 12：保留位
    bit 13：保留位
    bit 14：保留位
    bit 15：保留位

 */
    uint16_t mark_progress;
} radar_mark_data_t;

/**
 * @brief typedef structure that contains the information of robot mark, id: 0x020D
 */
typedef struct
{
    /**
     * @brief sentry_info
    *bit 0-10：除远程兑换外，哨兵机器人成功兑换的允许发弹量，开局为0，在哨兵机器人成功兑换一定允许发弹量后，
    该值将变为哨兵机器人成功兑换的允许发弹量值
    bit 11-14：哨兵机器人成功远程兑换允许发弹量的次数，开局为0，在哨兵
    机器人成功远程兑换允许发弹量后，该值将变为哨兵机器人成功远程兑换允许发弹量的次数
    bit 15-18：哨兵机器人成功远程兑换血量的次数，开局为0，在哨兵机器人成功远程兑换血量后，
    该值将变为哨兵机器人成功远程兑换血量的次数
    bit 19：哨兵机器人当前是否可以确认免费复活，可以确认免费复活时值为1，否则为0
    bit 20：哨兵机器人当前是否可以兑换立即复活，可以兑换立即复活时值为1，否则为0
    bit 21-30：哨兵机器人当前若兑换立即复活需要花费的金币数。
    bit 31：保留
     */
    uint32_t sentry_info;
    /**
 * @brief sentry_info_2
    bit 0：哨兵当前是否处于脱战状态，处于脱战状态时为1，否则为0
        bit 1-11：队伍17mm允许发弹量的剩余可兑换数
        bit 12-13：哨兵当前姿态，1为进攻姿态，2为防御姿态，3为移动姿态
        bit 14：己方能量机关是否能够进入正在激活状态，1为当前可激活
        bit 15：哨兵当前姿态是否为强化姿态
 */
    uint16_t sentry_info_2;
    /**
 * @brief sentry_info_3
    bit 0-7：哨兵进攻姿态弱化前剩余可持续时长（单位秒，下同）
        bit 8-15：哨兵防御姿态弱化前剩余可持续时长
        bit 16-23：哨兵移动姿态弱化前剩余可持续时长
        bit 24-31：保留位
        bit 32-39：哨兵强化进攻姿态剩余可持续时长
        bit 40-47：哨兵强化防御姿态剩余可持续时长
        bit 48-55：哨兵强化移动姿态剩余可持续时长
        bit 56-63：保留位
 */
    uint64_t sentry_info_3;
} sentry_info_t;
/**
 * @brief typedef structure that contains the information of radar, id: 0x020E
 */
typedef struct
{
    /**
    * @brief radar_info
     bit 0-1：雷达是否拥有触发双倍易伤的机会，开局为0，数值为雷达拥有触发双倍易伤的机会，至多为2
    bit 2：对方是否正在被触发双倍易伤  0：对方未被触发双倍易伤   1：对方正在被触发双倍易伤
    bit 3-4：己方加密等级（即对方干扰波难度等级），开局为1，最高为3
    bit 5：当前是否可以修改密钥，1为可修改
    */
    uint8_t radar_info;
    uint8_t radar_info_2; /*!< bit 0：当前是否存在生效中的装甲加固区域：0为不存在，1为存在
                               bit 1-3：雷达当前剩余装甲加固机会数 */
    uint16_t fortify_center_x; /*!< 当前生效的圆形加固区域圆心x坐标，单位：mm */
    uint16_t fortify_center_y; /*!< 当前生效的圆形加固区域圆心y坐标，单位：mm */
    uint16_t fortify_radius;  /*!< 当前生效的圆形加固区域半径，单位：mm */
} radar_info_t;
/**
 * @brief typedef structure that contains the information of client transmit data, id: 0x0301U
 */
typedef struct
{
    uint16_t data_cmd_id;
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[112];
}robot_interaction_data_t;
/**
 * @brief typedef structure that contains the information of client transmit data, id: 0x0100U
 */
typedef struct
{
    uint8_t delete_type;
    uint8_t layer;
}interaction_layer_delete_t;

/**
 * @brief typedef structure that contains the information of client transmit data, id: 0x0101U
 */
typedef struct
{
    uint8_t figure_name[3];
    uint32_t operate_tpye:3;
    uint32_t figure_tpye:3;
    uint32_t layer:4;
    uint32_t color:4;
    uint32_t details_a:9;
    uint32_t details_b:9;
    uint32_t width:10;
    uint32_t start_x:11;
    uint32_t start_y:11;
    uint32_t details_c:10;
    uint32_t details_d:11;
    uint32_t details_e:11;
}interaction_figure_t;

/**
 * @brief typedef structure that contains the information of client transmit data, id: 0x0102U
 */
typedef struct
{
    interaction_figure_t interaction_figure[2];
} interaction_figure_2_t;

/**
 * @brief typedef structure that contains the information of client transmit data, id: 0x0103U
 */
typedef struct
{
    interaction_figure_t interaction_figure[5];
} interaction_figure_3_t;

/**
 * @brief typedef structure that contains the information of client transmit data, id: 0x0104U
 */
typedef struct
{
    interaction_figure_t interaction_figure[7];
} interaction_figure_4_t;

/**
 * @brief typedef structure that contains the information of client transmit data, id: 0x0110U
 */
typedef struct
{
    interaction_figure_t grapic_data_struct;
    uint8_t data[30];
}ext_client_custom_character_t;
/**
 * @brief typedef structure that contains the information of client transmit data, id: 0x0120U
 */
typedef struct
{
    uint32_t sentry_cmd;
} sentry_cmd_t;
/**
 * @brief typedef structure that contains the information of client transmit data, id: 0x0121U
 */
typedef struct
{
    uint8_t radar_cmd;
    uint8_t password_cmd;
    uint8_t password_1;
    uint8_t password_2;
    uint8_t password_3;
    uint8_t password_4;
    uint8_t password_5;
    uint8_t password_6;
    uint8_t armor_fortify_cmd;
    uint16_t fortify_center_x;
    uint16_t fortify_center_y;
}radar_cmd_t;

/**
 * @brief typedef structure that contains the information of client transmit data, id: 0x0303U
 */
typedef  struct
{
    float target_position_x;  /*!< 目标位置x轴坐标，单位:m 当发送目标机器人ID时，该值为 0  */
    float target_position_y; /*!< 目标位置y轴坐标，单位:m 当发送目标机器人ID时，该值为 0 */
    uint8_t cmd_keyboard; /*!< 云台手按下的键盘按键通用键值 无按键按下，则为 0 */
    uint8_t target_robot_id; /*!< 对方机器人ID 当发送坐标数据时，该值为 0  */
    uint16_t cmd_source; /*!< 信息来源ID 信息来源的ID，ID对应关系详见附录  */
}map_command_t;
/**
 * @brief typedef structure that contains the information of client receive data, id: 0x0305U
 */
typedef struct
{
    uint16_t opponent_heavyengineer_position_x; /*!< 对方重装机器人x位置坐标，单位：cm */
    uint16_t opponent_heavyengineer_position_y; /*!< 对方重装机器人y位置坐标，单位：cm */
    uint16_t reserved; /*!< 保留位  */
    uint16_t reserved_1; /*!< 保留位 */
    uint16_t opponent_infantry_3_position_x; /*!< 对方3号步兵机器人x位置坐标，单位：cm */
    uint16_t opponent_infantry_3_position_y; /*!< 对方3号步兵机器人y位置坐标，单位：cm */
    uint16_t opponent_infantry_4_position_x; /*!< 对方4号步兵机器人x位置坐标，单位：cm */
    uint16_t opponent_infantry_4_position_y; /*!< 对方4号步兵机器人y位置坐标，单位：cm */
    uint16_t reserved_2; /*!< 保留位 */
    uint16_t reserved_3; /*!< 保留位 */
    uint16_t opponent_sentry_position_x; /*!< 对方哨兵机器人x位置坐标，单位：cm  */
    uint16_t opponent_sentry_position_y; /*!< 对方哨兵机器人y位置坐标，单位：cm  */
    uint16_t ally_heavy_position_x; /*!< 己方重装机器人x位置坐标，单位：cm  */
    uint16_t ally_heavy_position_y; /*!< 己方重装机器人y位置坐标，单位：cm  */
    uint16_t reserved_4; /*!< 保留位  */
    uint16_t reserved_5; /*!< 保留位 */
    uint16_t ally_infantry_3_position_x; /*!< 己方3号步兵机器人x位置坐标，单位：cm */
    uint16_t ally_infantry_3_position_y; /*!< 己方3号步兵机器人y位置坐标，单位：cm */
    uint16_t ally_infantry_4_position_x; /*!< 己方4号步兵机器人x位置坐标，单位：cm */
    uint16_t ally_infantry_4_position_y; /*!< 己方4号步兵机器人y位置坐标，单位：cm */
    uint16_t reserved_6; /*!< 保留位 */
    uint16_t reserved_7; /*!< 保留位 */
    uint16_t ally_sentry_position_x; /*!< 己方哨兵机器人x位置坐标，单位：cm  */
    uint16_t ally_sentry_position_y; /*!< 己方哨兵机器人y位置坐标，单位：cm */
} map_robot_data_t;

/**
 * @brief typedef structure that contains the information of sentry path, id: 0x0307U
 */
typedef struct
{
    /**
     * @brief  intention
        1：到目标点攻击
        2：到目标点防守
        3：移动到目标点
     */
    uint8_t intention;
    uint16_t start_position_x; /*!< 路径起点x轴坐标，单位：dm  */
    uint16_t start_position_y;/*!< 路径起点y轴坐标，单位：dm */
    int8_t delta_x[49]; /*!< 路径点x轴增量数组，单位：dm  */
    int8_t delta_y[49]; /*!< 路径点y轴增量数组，单位：dm  */
    uint16_t sender_id; /*!< 发送者ID */
} map_data_t;

/**
 * @brief typedef structure that contains the information of sentry path, id: 0x0308U
 */
typedef struct
{
    uint16_t sender_id; /*!< 需要校验发送者的ID正确性 */
    uint16_t receiver_id; /*!< 需要校验接收者的ID正确性，仅支持发送己方选手端 */
    uint8_t user_data[30]; /*!< 以utf-16格式编码发送，支持显示中文。编码发送时请注意数据的大小端问题 */
}custom_info_t;
/**
 * @brief typedef structure that contains the information of sentry path, id: 0x0310U
 */
typedef  struct
{
    uint8_t data[300];
}robot_custom_data_2_t;
/**
 * @brief typedef structure that contains the information of sentry path, id: 0x0311U
 */
typedef  struct
{
    uint8_t data[60];
}robot_custom_data_t;

/**
 * @brief typedef structure that contains the information of Referee
 */
typedef struct
{
    uint8_t Index;
    uint16_t DataLength;

#ifdef GAME_STATUS_ID
    game_status_t game_status;
#endif

#ifdef GAME_RESULT_ID
    game_result_t game_result;
#endif

#ifdef  GAME_ROBOTHP_ID
    game_robot_HP_t game_robot_HP;
#endif

#ifdef EVENE_DATA_ID
    event_data_t event_data;
#endif

#ifdef REFEREE_WARNING_ID
    referee_warning_t referee_warning;
#endif

#ifdef DART_INFO_ID
    dart_info_t dart_info;
#endif

#ifdef ROBOT_STATUS_ID
    robot_status_t robot_status;
#endif

#ifdef POWER_HEAT_ID
    power_heat_data_t power_heat_data;
#endif

#ifdef ROBOT_POSITION_ID
    robot_pos_t robot_pos;
#endif

#ifdef ROBOT_BUFF_ID
    buff_t buff;
#endif

#ifdef ROBOT_HURT_ID
    hurt_data_t hurt_data;
#endif

#ifdef SHOOT_DATA_ID
    shoot_data_t shoot_data;
#endif

#ifdef PROJECTILE_ALLOWANCE_ID
    projectile_allowance_t projectile_allowance;
#endif
#ifdef  RFID_STATUS_ID
    rfid_status_t rfid_status;
#endif

#ifdef DART_CLIENT_CMD_ID
    dart_client_cmd_t dart_client_cmd;
#endif

#ifdef GROUND_ROBOT_POSITION_ID
    ground_robot_position_t ground_robot_position;
#endif

#ifdef RADAR_MARAKING_DATA_ID
    radar_mark_data_t radar_mark_data;
#endif

#ifdef SENTRY_INFO_ID
    sentry_info_t sentry_info;
#endif

#ifdef RADAR_INFO_ID
    radar_info_t radar_info;
#endif
} Referee_System_Info_TypeDef;

/* restore byte alignment */
#pragma  pack()

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief Referee_RxDMA MultiBuffer
 */
extern uint8_t Referee_System_Info_MultiRx_Buf[2][REFEREE_RXFRAME_LENGTH];

/**
 * @brief Referee structure variable
 */
extern Referee_System_Info_TypeDef Referee_System_Info;


/* Exported functions prototypes ---------------------------------------------*/
extern void Referee_System_Frame_Update(uint8_t* Buff);

#endif //REFEREE_INFO_H
