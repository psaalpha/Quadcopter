#ifndef MASTER_MCU_BSP_BOARD_CONFIG_H
#define MASTER_MCU_BSP_BOARD_CONFIG_H

/* Bench signals only, with ESCs disconnected. No arming or link timeout. */
#define BOARD_PWM_BENCH_OUTPUT 0

/* CRSF channel assignment. */
#define BOARD_RC_CHANNEL_ROLL                0u
#define BOARD_RC_CHANNEL_PITCH               1u
#define BOARD_RC_CHANNEL_THROTTLE            2u
#define BOARD_RC_CHANNEL_YAW                 3u
#define BOARD_RC_CHANNEL_SERVO               4u
#define BOARD_RC_CHANNEL_MAG                 5u
/* CH7 独立请求高度/光流辅助控制；接收机未配置该通道时保持关闭。 */
#define BOARD_RC_CHANNEL_NAV_MODE            6u
#define BOARD_RC_CHANNEL_ARM                 7u /* physical channel 8 */

/* Receiver trim defaults. No persistent parameters in this build. */
#define BOARD_RC_MID_TRIM_US                 0.0f
#define BOARD_RC_ROLL_TRIM_DEG               0.0f
#define BOARD_RC_PITCH_TRIM_DEG              0.0f

#endif
