/*  TM_CAN.H   -  CAN defines for Table Module  */


#if !defined(BYTE_DEF)
  typedef unsigned char BYTE;
  typedef unsigned int WORD;
  typedef unsigned long;
  #define BYTE_DEF
#endif

//  *** Global Values ***
//  These values are owned by CAN.C module and
//  are "extern" to other modules.
//
#ifdef CAN_C
  #define  _EXTRN_            // inside UART.C module
#else
  #define  _EXTRN_  extern    // all other modules
#endif



//  CAN message ID's
#define   TM1_ID   0x201   /* XYZ position status */
#define   TM2_ID   0x202   /* PR position status */
#define   TM3_ID   0x203   /* Cmd Response to HC */
#define   TM4_ID   0x204   /* Cmd Response to AC */
#define   TM5_ID   0x205   /* Cmd to HC */
#define   TM6_ID   0x206   /* Cmd to SD */
#define   TM7_ID   0x207   /* status from RSM */
#define   TM8_ID   0x208   /* Home Delta */
#define   HC1_ID   0x301   /* Handheld Control */
#define   HC2_ID   0x302   /* Handheld Command */
#define   HC3_ID   0x303   /* Handheld Cmd Response to TM */
#define   AC1_ID   0x401   /* Aux Control */
#define   AC2_ID   0x402   /* Aux Command */
#define   SD1_ID   0x601   /* Display status */
#define   SD2_ID   0x602   /* Cmd to SD */

/*  TM to DMC packets: */
#define   TM11_ID  0x211   /* X Mtr Control */
#define   TM12_ID  0x212   /* X Mtr CMD */
#define   TM21_ID  0x221   /* Y Mtr Control */
#define   TM22_ID  0x222   /* Y Mtr CMD */
#define   TM31_ID  0x231   /* Z Mtr Control */
#define   TM32_ID  0x232   /* Z Mtr CMD */
#define   TM41_ID  0x241   /* P Mtr Control */
#define   TM42_ID  0x242   /* P Mtr CMD */
#define   TM51_ID  0x251   /* R Mtr Control */
#define   TM52_ID  0x252   /* R Mtr CMD */

/* DMC to TM packets */
#define   MC11_ID  0x511   /* X Mtr Status */
#define   MC12_ID  0x512   /* X Mtr Cmd Rsp */
#define   MC21_ID  0x521   /* Y Mtr Status */
#define   MC22_ID  0x522   /* Y Mtr Cmd Rsp */
#define   MC31_ID  0x531   /* Z Mtr Status */
#define   MC32_ID  0x532   /* Z Mtr Cmd Rsp */
#define   MC41_ID  0x541   /* P Mtr Status */
#define   MC42_ID  0x542   /* P Mtr Cmd Rsp */
#define   MC51_ID  0x551   /* R Mtr Status */
#define   MC52_ID  0x552   /* R Mtr Cmd Rsp */


//  Action Commands TM12 cmd, MC12 response
//  also TM5, TM6 and HC3, SD2
#define   ACT_NOP             0x00     // NoOp - echo data
#define   ACT_RST             0x01     // Reset device
#define   ACT_GET_VER         0x02     // request SW Version
#define   ACT_GET_MTR_CTRL    0x10     // Get Mtr Ctrl parameter
#define   ACT_SET_MTR_CTRL    0x11     // Set Mtr Ctrl Parameter
#define   ACT_SET_MTR_POS     0x40     // Set Mtr Position
#define   ACT_GET_HOME_DELTA  0x41     // Get Home Delta Value
#define   ACT_SET_CFG         0x81     // Get NV Config parameter
#define   ACT_GET_CFG         0x82     // set NV Config parameter
#define   ACT_LOAD_DEF        0x83     // Load NV defaults

_EXTRN_ WORD xdata act_dev_id[8]
    #ifdef CAN_C
    = {
    0,         /* 0: TM - not used */
    TM12_ID,   /* 1: X */
    TM22_ID,   /* 2: Y */
    TM32_ID,   /* 3: Z */
    TM42_ID,   /* 4: P */
    TM52_ID,   /* 5: R */
    TM5_ID,    /* 6: HC */
    TM6_ID     /* 7: SD */
    }
    #endif
    ;


//  *** Configuration Defines ***
//  To save memory and processing time, only define the maximum
//  number of RX object required.   Currently as many as 16 objects
//  can be handled (1 TX + 15 RX).  This can easily be expanded to
//  the full 32 if needed.
#define  CAN_NUM_OBJ    15              // # of OBJ's to handle

_EXTRN_ BYTE xdata can_tx_data[8];    /* data to transmit */
_EXTRN_ bit can_tx_busy;  /* 1 = current TX in progress (don't call can_send()) */
_EXTRN_ WORD xdata can_tx_id;     // ID of last sent message (for debug) 

//  For each RX object in use, define an 10 byte buffer
//  to hold 8 bytes of RX data and 2 bytes for RX ID.
//     data[0..7] = actual data bytes received
//     data[8] = LSB of actual RX ID
//     data[9] = MSB of actual RX ID
//  Define a RX flag which is set when data is stored in buffer.
#if CAN_NUM_OBJ >= 2
  _EXTRN_ BYTE xdata can_rx2_data[10];  /* data received from obj 2 */
  _EXTRN_ bit can_rx2_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx2_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 3
  _EXTRN_ BYTE xdata can_rx3_data[10];  /* data received from obj 3 */
  _EXTRN_ bit can_rx3_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx3_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 4
  _EXTRN_ BYTE xdata can_rx4_data[10];  /* data received from obj 4 */
  _EXTRN_ bit can_rx4_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx4_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 5
  _EXTRN_ BYTE xdata can_rx5_data[10];  /* data received from obj 5 */
  _EXTRN_ bit can_rx5_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx5_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 6
  _EXTRN_ BYTE xdata can_rx6_data[10];  /* data received from obj 6 */
  _EXTRN_ bit can_rx6_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx6_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 7
  _EXTRN_ BYTE xdata can_rx7_data[10];  /* data received from obj 7 */
  _EXTRN_ bit can_rx7_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx7_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 8
  _EXTRN_ BYTE xdata can_rx8_data[10];  /* data received from obj 8 */
  _EXTRN_ bit can_rx8_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx8_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 9
  _EXTRN_ BYTE xdata can_rx9_data[10];  /* data received from obj 9 */
  _EXTRN_ bit can_rx9_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx9_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 10
  _EXTRN_ BYTE xdata can_rx10_data[10];  /* data received from obj 10 */
  _EXTRN_ bit can_rx10_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx10_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 11
  _EXTRN_ BYTE xdata can_rx11_data[10];  /* data received from obj 11 */
  _EXTRN_ bit can_rx11_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx11_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 12
  _EXTRN_ BYTE xdata can_rx12_data[10];  /* data received from obj 12 */
  _EXTRN_ bit can_rx12_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx12_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 13
  _EXTRN_ BYTE xdata can_rx13_data[10];  /* data received from obj 13 */
  _EXTRN_ bit can_rx13_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx13_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 14
  _EXTRN_ BYTE xdata can_rx14_data[10];  /* data received from obj 14 */
  _EXTRN_ bit can_rx14_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx14_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 15
  _EXTRN_ BYTE xdata can_rx15_data[10];  /* data received from obj 15 */
  _EXTRN_ bit can_rx15_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx15_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 16
  _EXTRN_ BYTE xdata can_rx16_data[10];  /* data received from obj 16 */
  _EXTRN_ bit can_rx16_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx16_cnt;       /* count # of packets rcv'd */
#endif

#if CAN_NUM_OBJ >= 17
  _EXTRN_ BYTE xdata can_rx17_data[10];  /* data received from obj 17 */
  _EXTRN_ bit can_rx17_flag;             /* 1=RX data ready */
  _EXTRN_ BYTE xdata can_rx17_cnt;       /* count # of packets rcv'd */
#endif

_EXTRN_ BYTE xdata can_timer;           /* inc every 10msec */
_EXTRN_ BYTE xdata rx_pkt_cnt, tx_pkt_cnt;  /* inc each RX, TX packet */
_EXTRN_ BYTE xdata can_stat;            /* CAN status register image */
_EXTRN_ BYTE xdata can_overrun_cnt;     /* # of overrun packets */
_EXTRN_ bit  can_boff;                  /* 1=current in BUSOFF state */
_EXTRN_ BYTE xdata can_lerr;            /* Last Error */
_EXTRN_ BYTE xdata can_ecnt;            /* # of errors reported */
_EXTRN_ BYTE xdata can_stat_cnt;        /* # of status interrupts */
_EXTRN_ BYTE xdata can_tx_tmr;          /* TX timeout timer (x10msec) */
_EXTRN_ WORD xdata can_tx_id;           /* ID of last TX pkt */
_EXTRN_ BYTE xdata can_act_tmr;         /* Action message timeout timer (x10msec) */
_EXTRN_ bit  can_act_busy;              /* 1=Action Cmd pending */
_EXTRN_ BYTE xdata can_act_cmd;         /* Cmd of most recent CAN ACT */
_EXTRN_ BYTE xdata can_act_scmd;        /* SubCmdof most recent CAN ACT */
_EXTRN_ WORD xdata can_act_id;          /* ID of most recent CAN ACT */

_EXTRN_ BYTE xdata set_pos_cmd;   /* bit flags set when we need to set axis positions */
_EXTRN_ int  xdata set_pos[6];    /* New value to set position to */
_EXTRN_ BYTE xdata get_ver;       /* bit flags to Get Version data */

_EXTRN_ BYTE xdata get_cfg_act;   /* Config Action pending */
  #define   CFG_ACT_GET_1   0x01   // request to read Config rcv'd
  #define   CFG_ACT_GET_2   0x02   // read request sent to device
  #define   CFG_ACT_RSP     0x03   // ready to Send response to HC/AC
  #define   CFG_ACT_SET_1   0x04   // request to write CONFIG rcv'd
  #define   CFG_ACT_SET_2   0x05   // write request sent to device

  #define   CFG_ACT_XYZ_1   0x10   // request to read XYZ home Cal rcv'd
  #define   CFG_ACT_XYZ_2   0x11   // read request sent to X
  #define   CFG_ACT_XYZ_3   0x12   // Ready to read Y
  #define   CFG_ACT_XYZ_4   0x13   // read request sent to Y
  #define   CFG_ACT_XYZ_5   0x14   // Ready to read Z
  #define   CFG_ACT_XYZ_6   0x15   // read request sent to Z
  #define   CFG_ACT_XYZ_7   0x16   // Ready to send XYZ response to HC/AC

  #define   CFG_ACT_PR_1    0x20   // request to read PR home cal rcv'd
  #define   CFG_ACT_PR_2    0x21   // read request sent to P
  #define   CFG_ACT_PR_3    0x22   // ready to read R
  #define   CFG_ACT_PR_4    0x23   // read request sent to R
  #define   CFG_ACT_PR_5    0x24   // Ready to send PR response to HC/AC

_EXTRN_ WORD xdata get_cfg_id;    /* CAN ID to send response to */
_EXTRN_ BYTE xdata can_config_msg[8];  // Hold CFG Action message here 


_EXTRN_ bit can_hc_active_flag;  /* 1= HC in control */
_EXTRN_ bit can_ac_active_flag;  /* 1= AC in control */
_EXTRN_ BYTE xdata can_wait_tm11;  /* bit flags set when waiting for TM11 to be sent (one per axis) */

//  *** Function Prototypes ***
void can_init(void);
void can_update(void);
void can_set_rx_obj(
    BYTE  obj,       /* object #, 2..32 */
    WORD   id,       /* message ID,  0x000-0x7FF */
    WORD mask        /* ID mask, 1=must match, 0=skip bit */
    );
void can_send(WORD id);
void can_send_tm8(BYTE ax);
void can_show_stat(void);
void can_tmr_task(void);
void can_decode_act(BYTE can_rx_data[]);
void can_get_vers(BYTE dev);
int can_get_cfg(BYTE dev, BYTE cfg_addr);
void can_req_cfg(BYTE dev, BYTE cfg_addr);
void can_set_cfg(BYTE dev, BYTE cfg_addr, int cfg_val);
void can_send_act(BYTE dev);
void can_set_pos(BYTE dev, int pos, BYTE home_flg);
BYTE get_dev_num(WORD rsp_id);
int can_get_mc(BYTE dev, BYTE pnum);
void can_set_mc(BYTE dev, BYTE pnum, int pval);
void can_req_homedelta(BYTE dev);
void can_wait_act(void);
void can_load_def(BYTE dev);
void can_dev_rst(BYTE dev);
void store_curr_goto(BYTE pnum);
void can_nxt_cfg(void);

#undef _EXTRN_

