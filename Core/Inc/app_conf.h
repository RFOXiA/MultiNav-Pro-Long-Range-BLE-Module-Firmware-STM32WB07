/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    app_conf.h
  * @author  MCD Application Team
  * @brief   Application configuration file for STM32WPAN Middleware.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef APP_CONF_H
#define APP_CONF_H

/* Includes ------------------------------------------------------------------*/
#include "stm32wb0x.h"
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/**
 * Define to 1 if LSE is used, otherwise set it to 0.
 */
#define CFG_LSCLK_LSE                       (0)

/******************************************************************************
 * Application Config
 ******************************************************************************/
/**< generic parameters ******************************************************/
/**
 * Define Tx Power Mode
 *
 * NORMAL power mode. The chip output is NOT the antenna power on this board -
 * it is the DRIVE LEVEL into the external SKY66114-11 front-end module, and
 * that FEM has a hard input limit.
 *
 * SKY66114-11 datasheet (203678M):
 *   Table 2, Absolute Maximum Ratings: PIN_TR_MAX = +5 dBm at RFIN.
 *     -> Exceeding this may cause PERMANENT DAMAGE to the FEM.
 *   Table 5, Transmit Characteristics (the PA is a SATURATED design,
 *   Gain_SAT = 24 dB, so output barely rises once driven hard):
 *     PIN = -1 dBm, VCC2 = 3.0 V  ->  POUT = +22 dBm
 *     PIN = -4 dBm, VCC2 = 3.0 V  ->  POUT = +20 dBm
 *     PIN = -3 dBm, VCC2 = 1.8 V  ->  POUT = +16 dBm
 *     PIN = -4 dBm, VCC2 = 1.2 V  ->  POUT = +13 dBm
 *
 * So the FEM wants roughly -1 to -4 dBm of drive. The STM32WB07 can emit up to
 * +8 dBm at its antenna connector (its own datasheet, Table 17 PMAX), which is
 * 3 dB ABOVE the FEM's absolute maximum input. Driving +8 dBm therefore buys no
 * extra output (the PA is already saturated) while stressing the part.
 *
 * HISTORY - do not re-derive this the hard way:
 * Range once appeared to fall as chip power rose (0 dBm ~900 m, +6 dBm ~70 m,
 * +8 dBm ~40 m). That correlation was NOT compression: the PCB antenna
 * connector is plain SMA while the antenna is RP-SMA, so the centre conductor
 * never mated. The VNA measured ~5000 ohm at the port (about 100:1 VSWR, ~96%
 * of power reflected) instead of 50 ohm, throwing away ~20 dB and swamping any
 * change made at the chip. With an adapter fitted the port measures 55 ohm
 * (1.1:1) and 1 m RSSI improved from -50 dBm to -30 dBm. Fix the connector;
 * do NOT compensate for it with chip power.
 */
#define CFG_TX_POWER_MODE                   (1) /* HIGH power mode - needed to reach +8 dBm */

/**
 * Define Tx Power  ---  RANGE TEST SWEEP, currently at +8 dBm
 *
 * PA_Level 31 (0x1F) is "+6/+8 dBm" (normal/high), so with CFG_TX_POWER_MODE
 * set to 1 above this is +8 dBm of DRIVE into the SKY66114-11.
 *
 * TEST MATRIX - change BOTH defines together, flash BOTH modules:
 *   +8 dBm : CFG_TX_POWER_MODE (1)   CFG_TX_POWER (0x1F)  <-- current, MAXIMUM
 *   +6 dBm : CFG_TX_POWER_MODE (0)   CFG_TX_POWER (0x1F)
 *    0 dBm : CFG_TX_POWER_MODE (0)   CFG_TX_POWER (0x19)
 *   -1 dBm : CFG_TX_POWER_MODE (0)   CFG_TX_POWER (0x18)  (FEM datasheet optimum)
 *
 * Those dBm figures are the ACTUAL ones this build produces, read from
 * normal_pa_level_table[] (SMPS 1.4 V) and high_power_pa_level_table[]
 * (SMPS 1.9 V) in Projects/Common/BLE/Modules/RADIO_utils/Src/RADIO_utils.c.
 * Do NOT use the level list in the ble_api.h doc comment: it describes the
 * STM32WB09, which has a 33rd level, and its numbers are off by up to 2 dB
 * here. In high power mode indices 25..31 ALL clamp to +8 dBm, so 0x1F is
 * genuinely the ceiling - there is nothing above it to reach for.
 *
 * WHY +8 dBm IS A DELIBERATE OVERDRIVE:
 * SKY66114-11 Table 2 gives PIN_TR_MAX = +5 dBm absolute maximum at RFIN, and
 * Table 5 shows the PA is saturated by -1 dBm of drive (+22 dBm out, Gain_SAT
 * 24 dB). +8 dBm is thus 3 dB over the rated input and should yield NO extra
 * output. It is set here knowingly, to re-run the original power-vs-range
 * sweep now that the antenna connector fault is fixed: the earlier inverse
 * correlation (0 dBm ~900 m, +6 dBm ~70 m, +8 dBm ~40 m) was measured through
 * a ~100:1 mismatch and means nothing until re-measured. These parts already
 * ran for months at +8 dBm into that mismatch without failing, which is the
 * empirical basis for accepting the risk on a small number of test units.
 * FEM control pins are correct: CSD pulled high, CPS pulled low, CRX=PA8,
 * CTX=PA10, and CHL is shorted to CTX so transmit is always HIGH-power mode.
 * After the sweep, settle on the level the data supports.
 */
#define CFG_TX_POWER                        (0x1F) /* PA_Level 31 = "+6/+8" -> +8 dBm drive */

/**
 * Define Advertising parameters
 */
#define CFG_PUBLIC_BD_ADDRESS               (0x0280E1AAABAC)
#define CFG_BD_ADDRESS_TYPE                 HCI_ADDR_STATIC_RANDOM_ADDR
#define CFG_BLE_PRIVACY_ENABLED             (0)

/* FAST ADVERTISING: 20-30ms intervals for quick phone connection */
#define ADV_INTERVAL_MIN                    (0x0020)  /* 20ms = 32 * 0.625ms (was 0x0080 = 80ms) */
#define ADV_INTERVAL_MAX                    (0x0030)  /* 30ms = 48 * 0.625ms (was 0x00A0 = 100ms) */
#define ADV_LP_INTERVAL_MIN                 (0x0640)
#define ADV_LP_INTERVAL_MAX                 (0x0FA0)
#define ADV_TYPE                            (HCI_ADV_EVENT_PROP_LEGACY|HCI_ADV_EVENT_PROP_CONNECTABLE|HCI_ADV_EVENT_PROP_SCANNABLE)
#define ADV_FILTER                          HCI_ADV_FILTER_NONE

/******************************************************************************
 * LONG-RANGE PEER LINK (Coded PHY S=8) - master switch
 ******************************************************************************
 * Set this to 0 to revert the ENTIRE peer connection path to 1M PHY in one
 * edit. Nothing else needs touching.
 *
 * WHY THIS EXISTS
 * The peer DATA link already ran at Coded S=8: main.c requests the PHY update
 * once the link is up, which buys -104 dBm sensitivity against -97 dBm on 1M.
 * But everything that ESTABLISHES a link ran on 1M, so usable data range
 * (measured 1.6 km, highway, antennas at 1.5 m) was far beyond the range at
 * which the link could be established or recovered (about 500 m). A momentary
 * dropout stranded the node until it was carried back into 1M range.
 *
 * Coded PHY advertising is only legal inside EXTENDED advertising, because
 * legacy advertising PDUs are 1M-only by spec. So the module now runs TWO
 * advertising sets concurrently:
 *   set 0: legacy 1M, connectable + scannable  -> for the PHONE (unchanged)
 *   set 1: extended, Coded primary + secondary -> for the PEER module
 * The phone path is deliberately left exactly as it was: not every phone
 * scans Coded PHY, and that link is centimetres away regardless.
 */
#define CFG_PEER_CODED_PHY_CONNECT          (1U)

#if (CFG_PEER_CODED_PHY_CONNECT == 1U)
/* Peer advertising set. Handle 0 remains the phone's legacy set. */
#define PEER_ADV_HANDLE                     (1)
/* Extended connectable advertising: no LEGACY bit, and deliberately NOT
 * scannable - an extended connectable PDU may not also be scannable. */
#define PEER_ADV_TYPE                       (HCI_ADV_EVENT_PROP_CONNECTABLE)
/* 100-120 ms, slower than the phone's 20-30 ms: a Coded S=8 packet occupies
 * 8x the airtime, so advertising as fast would starve the phone link. */
#define PEER_ADV_INTERVAL_MIN               (0x00A0)
#define PEER_ADV_INTERVAL_MAX               (0x00C0)
/* Scan BOTH PHYs, so a peer whose Coded set failed to start is still
 * discoverable, but always INITIATE on Coded - that is the range being
 * bought. Dedup in DualRole_OnAdvertisingReport is by address, so seeing a
 * peer on both of its sets still yields one device-list entry. */
#define PEER_SCAN_PHYS                      (LE_1M_PHY_BIT | LE_CODED_PHY_BIT)
#define PEER_CONNECT_PHYS                   (LE_CODED_PHY_BIT)
#else
#define PEER_SCAN_PHYS                      (LE_1M_PHY_BIT)
#define PEER_CONNECT_PHYS                   (LE_1M_PHY_BIT)
#endif

/**
 * Define IO Authentication
 */
#define CFG_BONDING_MODE                    (1)
#define CFG_FIXED_PIN                       (111111)
#define CFG_ENCRYPTION_KEY_SIZE_MAX         (16)
#define CFG_ENCRYPTION_KEY_SIZE_MIN         (8)

/**
 * Define IO capabilities
 */
#define CFG_IO_CAPABILITY                   GAP_IO_CAP_DISPLAY_YES_NO

/**
 * Define MITM modes
 */
#define CFG_MITM_PROTECTION                 GAP_MITM_PROTECTION_NOT_REQUIRED

/**
 * Define Secure Connections Support
 */
#define CFG_SC_SUPPORT                      GAP_SC_NOT_SUPPORTED

/**
 * Define Keypress Notification Support
 */
#define CFG_KEYPRESS_NOTIFICATION_SUPPORT   GAP_KEYPRESS_NOT_SUPPORTED

/**
 * Appearance of device set into BLE GAP
 */
#define CFG_GAP_APPEARANCE                  (GAP_APPEARANCE_UNKNOWN)

/* USER CODE BEGIN Generic_Parameters */

/* USER CODE END Generic_Parameters */

/**< specific parameters */
/*****************************************************/

/* USER CODE BEGIN Specific_Parameters */
/**
 * CRITICAL: number of simultaneous radio tasks.
 *
 * This value MUST arrive as a project-level -D. It is set in .cproject as
 * CFG_NUM_RADIO_TASKS=5 for BOTH the Debug and Release configurations.
 * Do NOT define it here.
 *
 * WHY - defining it here was a live memory-corruption bug:
 *
 * stm32wb0x_hal_radio.c reserves the hardware BLUE RAM as
 *     __blue_RAM[CFG_NUM_RADIO_TASKS * sizeof(STATMACH_TypeDef)
 *                + sizeof(GLOBALSTATMACH_TypeDef)]
 * pinned by the linker script to the fixed address 0x200000C0. That file
 * includes only stm32wb0x_hal.h -> stm32wb0x_hal_conf.h and never sees
 * app_conf.h. So while this header defined CFG_NUM_RADIO_TASKS, the guard in
 * hal_conf.h ("#if !defined (CFG_NUM_RADIO_TASKS) #define ... (2)") had
 * already defaulted it to 2, and __blue_RAM was reserved at only
 * 2*80 + 28 = 188 bytes - while the stack was initialised with
 * CFG_BLE_NUM_RADIO_TASKS of 4, later 5.
 *
 * The controller reaches state machine N by absolute address, as
 * (BLUEDATAWORD + N)->WORDx in stm32wb0x_ll_radio.h, so state machines 2 and
 * above landed PAST that 188-byte reservation. .bss begins immediately after
 * it at 0x2000017C, so every state machine beyond the second overwrote 80
 * bytes of application variables. Measured: sizeof(STATMACH_TypeDef) = 80,
 * sizeof(GLOBALSTATMACH_TypeDef) = 28.
 *
 * As a compiler symbol the value reaches every translation unit, hal_conf.h's
 * guard becomes a no-op, and __blue_RAM is correctly sized at
 * 5*80 + 28 = 428 bytes.
 *
 * Budget of 5: phone_conn + peer_conn + scan_window + TWO advertising sets
 * (set 0 legacy 1M for the phone, set 1 extended Coded for the peer). A peer
 * scan does not add to the peak, because DualRole_StartPeerScan stops
 * advertising before scanning. 5 is also safe with
 * CFG_PEER_CODED_PHY_CONNECT = 0, where the fifth slot is simply reserved
 * and unused, so the build stays correct either way.
 * The check below tests the VALUE, not merely whether the symbol exists.
 * Testing existence would be useless: hal_conf.h is always reached first (via
 * main.h -> stm32wb0x_hal.h, or via this header's own include of stm32wb0x.h),
 * so CFG_NUM_RADIO_TASKS is ALWAYS defined by the time this line is read - it
 * is just defined to the wrong value, 2, when the project -D is missing.
 */
#if (CFG_PEER_CODED_PHY_CONNECT == 1U)
#define CFG_RADIO_TASKS_REQUIRED                        (5)
#else
#define CFG_RADIO_TASKS_REQUIRED                        (4)
#endif

#if !defined(CFG_NUM_RADIO_TASKS) || (CFG_NUM_RADIO_TASKS < CFG_RADIO_TASKS_REQUIRED)
#error "CFG_NUM_RADIO_TASKS is too low (hal_conf.h defaults it to 2). Add CFG_NUM_RADIO_TASKS=5 to the project define symbols (-D) for every build configuration. Without it stm32wb0x_hal_radio.c sizes __blue_RAM for 2 radio tasks and the BLE controller writes state machines over .bss. See the comment above."
#endif
/* USER CODE END Specific_Parameters */

/******************************************************************************
 * BLE Stack initialization parameters
 ******************************************************************************/

/**
 * Maximum number of simultaneous radio tasks. Radio controller supports up to
 * 128 simultaneous radio tasks, but actual usable max value depends on the
 * available RAM.
 */
#define CFG_BLE_NUM_RADIO_TASKS                         (CFG_NUM_RADIO_TASKS)

/**
 * Maximum number of attributes that can be stored in the GATT database in addition to the attributes number already defined for the GATT and GAP services
 * (BLE_STACK_NUM_GATT_MANDATORY_ATTRIBUTES value on STM32_BLE middleware, ble_stack.h header file).
 */
#define CFG_BLE_NUM_GATT_ATTRIBUTES                     (48)  /* Sensor(25) + Motor(3) + BConnection(7) + Chat(6) = 41 used; margin for future.
                                                              * Was 30: too small -> Chat Server aci_gatt_srv_add_service failed with
                                                              * 0x87 BLE_STATUS_OUT_OF_MEMORY and chat service never existed in GATT DB. */

/**
 * Maximum number of concurrent Client's Procedures. This value must be less
 * than or equal to the maximum number of supported links (CFG_BLE_NUM_RADIO_TASKS).
 */
#define CFG_BLE_NUM_OF_CONCURRENT_GATT_CLIENT_PROC      (2)

/**
 * Maximum supported ATT MTU size [23-1020].
 */
#define CFG_BLE_ATT_MTU_MAX                             (247)

/**
 * Maximum duration of the connection event in system time units (625/256 us =~
 * 2.44 us) when the device is in Peripheral role [0-0xFFFFFFFF].
 */
#define CFG_BLE_CONN_EVENT_LENGTH_MAX                   (0xFFFFFFFF)

/**
 * Sleep clock accuracy (ppm).
 */
#if CFG_LSCLK_LSE
/* Change this value according to accuracy of low speed crystal (ppm). */
#define CFG_BLE_SLEEP_CLOCK_ACCURACY                    (100)
#else
/* This value should be kept to 500 ppm when using LSI. */
#define CFG_BLE_SLEEP_CLOCK_ACCURACY                    (500)
#endif

/**
 * Number of extra memory blocks, in addition to the minimum required for the
 * supported links.
 * INCREASED to 150 to handle dual connection (phone + peer) with multiple subscriptions.
 * Dual connection requires: Phone (8 subscriptions) + Peer (5 subscriptions) = 13 active channels
 * Each notification uses 1-2 MBLOCKS, peak usage ~26-36 MBLOCKS per cycle.
 * Base MBLOCKS ~30, +150 margin = ~180 total (3x safety margin for dual connection)
 * This prevents 0x0C (INSUFFICIENT_RESOURCES) errors during dual operation.
 * Previous value of 110 was insufficient - still saw 0x0C errors in testing.
 */
#define CFG_BLE_MBLOCK_COUNT_MARGIN                     (150)

/**
 * Maximum number of simultaneous EATT active channels. It must be less than or
 * equal to CFG_BLE_COC_NBR_MAX.
 */
#define CFG_BLE_NUM_EATT_CHANNELS                       (0)

/**
 * Maximum number of channels in LE Credit Based Flow Control mode [0-255].
 * This number must be greater than or equal to CFG_BLE_NUM_EATT_CHANNELS.
 */
#define CFG_BLE_COC_NBR_MAX                             (1)

/**
 * The maximum size of payload data in octets that the L2CAP layer entity is
 * capable of accepting [0-1024].
 */
#define CFG_BLE_COC_MPS_MAX                             (247)

/**
 * Maximum number of Advertising Data Sets, if Advertising Extension Feature is
 * enabled.
 */
/* 2 sets when the long-range peer link is on: set 0 legacy 1M for the phone,
 * set 1 extended Coded for the peer. Grows BLE_DYN_ALLOC_SIZE slightly. */
#if (CFG_PEER_CODED_PHY_CONNECT == 1U)
#define CFG_BLE_NUM_ADV_SETS                            (2)
#else
#define CFG_BLE_NUM_ADV_SETS                            (1)
#endif

/**
 * Maximum number of Periodic Advertising with Responses subevents.
 */
#define CFG_BLE_NUM_PAWR_SUBEVENTS                      (16)

/**
 * Maximum number of subevent data that can be queued in the controller.
 */
#define CFG_BLE_PAWR_SUBEVENT_DATA_COUNT_MAX            (8U)

/**
 * Maximum number of slots for scanning on the secondary advertising channel,
 * if Advertising Extension Feature is enabled.
 */
/* Coded PHY extended advertising carries its payload on the SECONDARY channel
 * (AUX_ADV_IND), so a scanner needs at least one aux slot to receive it. */
#if (CFG_PEER_CODED_PHY_CONNECT == 1U)
#define CFG_BLE_NUM_AUX_SCAN_SLOTS                      (1)
#else
#define CFG_BLE_NUM_AUX_SCAN_SLOTS                      (0)
#endif

/**
 * Maximum number of slots for synchronizing to a periodic advertising train,
 * if Periodic Advertising and Synchronizing Feature is enabled.
 */
#define CFG_BLE_NUM_SYNC_SLOTS                          (0)

/**
 * Two's logarithm of Filter Accept, Resolving and Advertiser list size.
 */
#define CFG_BLE_FILTER_ACCEPT_LIST_SIZE_LOG2            (3)

/**
 * Maximum number of Antenna IDs in the antenna pattern used in CTE connection
 * oriented mode.
 */
#define CFG_BLE_NUM_CTE_ANTENNA_IDS_MAX                 (0)

/**
 * Maximum number of IQ samples in the buffer used in CTE connection oriented mode.
 */
#define CFG_BLE_NUM_CTE_IQ_SAMPLES_MAX                  (0)

/**
 * Maximum number of slots for synchronizing to a Broadcast Isochronous Group.
 */
#define CFG_BLE_NUM_SYNC_BIG_MAX                        (1U)

/**
 * Maximum number of slots for synchronizing to a Broadcast Isochronous Stream.
 */
#define CFG_BLE_NUM_SYNC_BIS_MAX                        (2U)

/**
 * Maximum number of slots for broadcasting a Broadcast Isochronous Group.
 */
#define CFG_BLE_NUM_BRC_BIG_MAX                         (1U)

/**
 * Maximum number of slots for broadcasting a Broadcast Isochronous Stream.
 */
#define CFG_BLE_NUM_BRC_BIS_MAX                         (2U)

/**
 * Maximum number of Connected Isochronous Groups.
 */
#define CFG_BLE_NUM_CIG_MAX                             (2U)

/**
 * Maximum number of Connected Isochronous Streams.
 */
#define CFG_BLE_NUM_CIS_MAX                             (2U)

/**
 * Size of the internal FIFO used for critical controller events produced by the
 * ISR (e.g. rx data packets).
 */
#define CFG_BLE_ISR0_FIFO_SIZE                          (256)

/**
 * Size of the internal FIFO used for non-critical controller events produced by
 * the ISR (e.g. advertising or IQ sampling reports).
 */
#define CFG_BLE_ISR1_FIFO_SIZE                          (768)

/**
 * Size of the internal FIFO used for controller and host events produced
 * outside the ISR.
 */
#define CFG_BLE_USER_FIFO_SIZE                          (1024)

/**
 * If 1, Peripheral Preferred Connection Parameters Characteristic is added in GAP service.
 */
#define CFG_BLE_GAP_PERIPH_PREF_CONN_PARAM_CHARACTERISTIC  (0)

/**
 * If 1, Encrypted Key Material Characteristic is added in GAP service.
 */
#define CFG_BLE_GAP_ENCRYPTED_KEY_MATERIAL_CHARACTERISTIC  (0)

/**
 * Number of allocated memory blocks used for packet allocation.
 * The use of BLE_STACK_MBLOCKS_CALC macro is suggested to calculate the minimum
 * number of memory blocks for a given number of supported links and ATT MTU.
 */
#define CFG_BLE_MBLOCKS_COUNT           (BLE_STACK_MBLOCKS_CALC(CFG_BLE_ATT_MTU_MAX, CFG_BLE_NUM_RADIO_TASKS, CFG_BLE_NUM_EATT_CHANNELS) + CFG_BLE_MBLOCK_COUNT_MARGIN)

/**
 * Macro to calculate the RAM needed by the stack according the number of links,
 * memory blocks, advertising data sets and all the other initialization
 * parameters.
 */
#define BLE_DYN_ALLOC_SIZE (BLE_STACK_TOTAL_BUFFER_SIZE(CFG_BLE_NUM_RADIO_TASKS,\
                                                        CFG_BLE_NUM_EATT_CHANNELS,\
                                                        CFG_BLE_NUM_GATT_ATTRIBUTES,\
                                                        CFG_BLE_NUM_OF_CONCURRENT_GATT_CLIENT_PROC,\
                                                        CFG_BLE_MBLOCKS_COUNT,\
                                                        CFG_BLE_NUM_ADV_SETS,\
                                                        CFG_BLE_NUM_PAWR_SUBEVENTS,\
                                                        CFG_BLE_PAWR_SUBEVENT_DATA_COUNT_MAX,\
                                                        CFG_BLE_NUM_AUX_SCAN_SLOTS,\
                                                        CFG_BLE_FILTER_ACCEPT_LIST_SIZE_LOG2,\
                                                        CFG_BLE_COC_NBR_MAX,\
                                                        CFG_BLE_NUM_SYNC_SLOTS,\
                                                        CFG_BLE_NUM_CTE_ANTENNA_IDS_MAX,\
                                                        CFG_BLE_NUM_CTE_IQ_SAMPLES_MAX,\
                                                        CFG_BLE_NUM_SYNC_BIG_MAX,\
                                                        CFG_BLE_NUM_BRC_BIG_MAX,\
                                                        CFG_BLE_NUM_SYNC_BIS_MAX,\
                                                        CFG_BLE_NUM_BRC_BIS_MAX,\
                                                        CFG_BLE_NUM_CIG_MAX,\
                                                        CFG_BLE_NUM_CIS_MAX,\
                                                        CFG_BLE_ISR0_FIFO_SIZE,\
                                                        CFG_BLE_ISR1_FIFO_SIZE,\
                                                        CFG_BLE_USER_FIFO_SIZE))

/* USER CODE BEGIN BLE_Stack */

/* USER CODE END BLE_Stack */

/******************************************************************************
 * BLE Stack modularity options
 ******************************************************************************/
#define CFG_BLE_CONTROLLER_SCAN_ENABLED                   (1U)
#define CFG_BLE_CONTROLLER_PRIVACY_ENABLED                (0U)
#define CFG_BLE_SECURE_CONNECTIONS_ENABLED                (1U)
#define CFG_BLE_CONTROLLER_DATA_LENGTH_EXTENSION_ENABLED  (1U)
#define CFG_BLE_CONTROLLER_2M_CODED_PHY_ENABLED           (1U)
/* Extended advertising/scanning is REQUIRED for Coded PHY advertising: legacy
 * advertising PDUs are 1M-only by spec. Costs flash - watch the linker report. */
#if (CFG_PEER_CODED_PHY_CONNECT == 1U)
#define CFG_BLE_CONTROLLER_EXT_ADV_SCAN_ENABLED           (1U)
#else
#define CFG_BLE_CONTROLLER_EXT_ADV_SCAN_ENABLED           (0U)
#endif
#define CFG_BLE_L2CAP_COS_ENABLED                         (0U)
#define CFG_BLE_CONTROLLER_PERIODIC_ADV_ENABLED           (0U)
#define CFG_BLE_CONTROLLER_PERIODIC_ADV_WR_ENABLED        (0U)
#define CFG_BLE_CONTROLLER_CTE_ENABLED                    (0U)
#define CFG_BLE_CONTROLLER_POWER_CONTROL_ENABLED          (0U)
#define CFG_BLE_CONNECTION_ENABLED                        (1U)
#define CFG_BLE_CONTROLLER_CHAN_CLASS_ENABLED             (0U)
#define CFG_BLE_CONTROLLER_BIS_ENABLED                    (0U)
#define CFG_BLE_CONNECTION_SUBRATING_ENABLED              (0U)
#define CFG_BLE_CONTROLLER_CIS_ENABLED                    (0U)

#if CFG_BLE_PRIVACY_ENABLED
#undef CFG_BLE_CONTROLLER_PRIVACY_ENABLED
#define CFG_BLE_CONTROLLER_PRIVACY_ENABLED                (1U)
#endif

/******************************************************************************
 * Low Power
 *
 *  When CFG_FULL_LOW_POWER is set to 1, the system is configured in full
 *  low power mode. It means that all what can have an impact on the consumptions
 *  are powered down.(For instance LED, Access to Debugger, Etc.)
 *
 *  When CFG_LPM_SUPPORTED and CFG_FULL_LOW_EMULATED are both set to 1, the system is configured to
 *  emulate the Deepstop mode without losing the debugger connection and breakpoints nor watchpoints.
 *
 ******************************************************************************/

#define CFG_FULL_LOW_POWER       (0)

#define CFG_LPM_SUPPORTED        (0)

#define CFG_LPM_EMULATED         (0)

/**
 * Low Power configuration
 */
#if (CFG_FULL_LOW_POWER == 1)
  #undef CFG_LPM_SUPPORTED
  #define CFG_LPM_SUPPORTED      (1)
#endif /* CFG_FULL_LOW_POWER */

/* USER CODE BEGIN Low_Power 0 */

/* USER CODE END Low_Power 0 */

/**
 * Supported requester to the MCU Low Power Manager - can be increased up  to 32
 * It list a bit mapping of all user of the Low Power Manager
 */
typedef enum
{
  CFG_LPM_APP,
  /* USER CODE BEGIN CFG_LPM_Id_t */

  /* USER CODE END CFG_LPM_Id_t */
} CFG_LPM_Id_t;

/* USER CODE BEGIN Low_Power 1 */

/* USER CODE END Low_Power 1 */

/*****************************************************************************
 * Traces
 * Enable or Disable traces in application
 * When CFG_DEBUG_TRACE is set, traces are activated
 *
 * Note : Refer to utilities_conf.h file in order to details
 *        the level of traces : CFG_DEBUG_TRACE_FULL or CFG_DEBUG_TRACE_LIGHT
 *****************************************************************************/
/**
 * Enable or disable debug prints.
 */
#define CFG_DEBUG_APP_TRACE             (1)

/**
 * Use or not advanced trace module. UART interrupts to be enabled.
 */
#define CFG_DEBUG_APP_ADV_TRACE         (0)

#define ADV_TRACE_TIMESTAMP_ENABLE      (0)

#if (CFG_DEBUG_APP_TRACE == 0)
#undef CFG_DEBUG_APP_ADV_TRACE
#define CFG_DEBUG_APP_ADV_TRACE         (0)
#endif

#if (CFG_DEBUG_APP_ADV_TRACE != 0)

#include "stm32_adv_trace.h"

#define APP_DBG(...)                                      \
{                                                                 \
  UTIL_ADV_TRACE_COND_FSend(VLEVEL_L, ~0x0, ADV_TRACE_TIMESTAMP_ENABLE, __VA_ARGS__); \
}
#else
#define APP_DBG(...) printf(__VA_ARGS__)
#endif

#if (CFG_DEBUG_APP_TRACE != 0)
#include <stdio.h>
#define APP_DBG_MSG             APP_DBG
#else
#define APP_DBG_MSG(...)
#endif

/* USER CODE BEGIN Traces */

/* USER CODE END Traces */

/******************************************************************************
 * Sequencer
 ******************************************************************************/

/**
 * These are the lists of task id registered to the sequencer
 * Each task id shall be in the range [0:31]
 */
typedef enum
{
  CFG_TASK_BLE_STACK,
  CFG_TASK_VTIMER,
  CFG_TASK_NVM,
  CFG_TASK_DISCOVER_SERVICES_ID,
  /* USER CODE BEGIN CFG_Task_Id_t */
  TAKS_MOTOR_CMD,
  TASK_READ_MVH,
  TASK_READ_LPS22HH,
  TASK_READ_GNSS,
  START_SCAN,
  UPDATE_BLST,
  TASK_CONNECT_REQUEST,
  TASK_INIT_SENSORS,
  TASK_CLASSIFY_CONNECTION,  /* NEW: Classify incoming connection as phone or peer */

  /* USER CODE END CFG_Task_Id_t */
  CFG_TASK_NBR,  /**< Shall be LAST in the list */
} CFG_Task_Id_t;

/* USER CODE BEGIN DEFINE_TASK */

/* USER CODE END DEFINE_TASK */

/**
 * This is the list of priority required by the application
 * Each Id shall be in the range 0..31
 */
typedef enum
{
  CFG_SEQ_PRIO_0,
  CFG_SEQ_PRIO_1,
  /* USER CODE BEGIN CFG_SEQ_Prio_Id_t */

  /* USER CODE END CFG_SEQ_Prio_Id_t */
  CFG_SEQ_PRIO_NBR
} CFG_SEQ_Prio_Id_t;

/**
 * This is a bit mapping over 32bits listing all events id supported in the application
 */
typedef enum
{
  CFG_IDLEEVT_PROC_GAP_COMPLETE,
  CFG_IDLEEVT_PROC_GATT_COMPLETE,
  /* USER CODE BEGIN CFG_IdleEvt_Id_t */
  CFG_IDLEEVT_CONNECTION_COMPLETE,

  /* USER CODE END CFG_IdleEvt_Id_t */
} CFG_IdleEvt_Id_t;

/******************************************************************************
 * RT GPIO debug module configuration
 ******************************************************************************/

#define RT_DEBUG_GPIO_MODULE         (0)

/* USER CODE BEGIN Defines */

/* USER CODE END Defines */

#endif /*APP_CONF_H */
