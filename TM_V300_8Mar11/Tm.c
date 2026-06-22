/*  
|========================================================================
|
|  TM.C -  Accuray Table Module
|
|  This is the "main" program for the TM board:
|    168-91-032
|
|  This board provides the top level motion coordination for the
|  Accuray AutoCouch table control electronics.  This unit communicates
|  with a handheld pendant, a master host computer and the motor
|  control modules to coordinate all couch motions.
|
|  This board is used on the Accuray AutoCouch product.
|
|  Created:  11/24/03   S. Taylor
|  Updated:  12/31/08   S. Taylor
|
|  Tools:
|     Keil C-compiler, Cygnal IDE
|
|
|  ** Routines Included in this module **
|   MAIN()  -  main processing loop
|   INIT() - system initialization
|   TIMER0_ISR()  -  Timer 0 interrupt service routine
|   SHOW_VERS()  - print program version string on debug port
|   SHOW_SERNO()  -  show unit serial number
|   DELAY() -  delay 10msec x N
|   DRV_EN_SET()  -  turn DRIVE ENABLE on/off
|   MTR_PWR()  -  turn motor PSU on/off
|   BRAKE_PWR()  -  turn brake PSU on/off
|   ANALOG_INIT()  -  initialize Analog sub-systems
|   ADC0_CONVERT()  -  initiate an ADC conversion and return result
|   ADC2_CONVERT()  -  initiate an 8-bit ADC conversion and return result
|   V24_CNV - convert 8-bit ADC value to 24V scaled value
|   SET_ERROR() -  set system error code
|   UPDATE_ERROR() -  update system error handling
|   IN_MOTION()  -  return which axes are in motion
|   min(int a, int b)
|   max(int a, int b)
|   chk_sensor_status()
|   DO_CAL_OPER()  -  handle user cal operations
|   CAL_SET_LIM()  -  save current position as Low/High Limit
|=========================================================================
*/

#include <stdio.h>       // printf...
#include <ctype.h>       // toupper...
#include "regf040.h"     // SFR declarations
#include "tm_uart.h"     // UART.C routines
#include "tm_can.h"      // CAN.C routines
#include "tm_cfg.h"      // CFG routines

#define TM_C           // We are inside MCPU.C
#include "tm.h"          // global defines


//  *** Global Values ***
bit  task_flg;     /* set every 10msec */
bit  old_mtrpsu_state;

WORD xdata old_mtr_status;
BYTE xdata minute_timer;
BYTE xdata idle_timer;
WORD xdata pwr_timer;   /* inc every 50msec */
BYTE xdata adc0_fault;
BYTE xdata adc2_fault;
extern bit can_hc_active_flag;  /* 1= HC in control */
extern bit can_ac_active_flag;  /* 1= AC in control */
extern bit can_hc1_ok;    /* 1 = HC1 currently detected */
extern bit can_ac1_ok;    /* 1 = AC1 currently detected */



// *** Local Prototypes ***
void init(void);
void show_vers(void);
void delay(int dly);
WORD v24_cnv(BYTE adc);
void chk_sensor_status(void);
void wait_cp0(void);
void nv_restore(void);
void nv_save(void);

/*
|-------------------------------------------
|     MAIN  -  main processing loop
|-------------------------------------------
*/
void main (void) {
//     BYTE i;
//    WORD w_temp;
    static xdata BYTE task_num = 0;
    static xdata BYTE sec_scaler = 0;
    static xdata BYTE old_rotsw = 0;

    // System Initialization
    init();

    // Leave all LED's on for 200msec (CAN LED handled in CAN init)
    BLINK_LED = 0;  /* on */
    delay(20);
    BLINK_LED = 1;  /* off */

    show_serno();
    SFRPAGE = LEGACY_PAGE;  /* Default SFR page (0) */

    while(1){

        if(rotsw != 8)     /* ROTSW=8 = skip CAN */
            can_update();   /* update CAN task */
        mtr_update();

        if(task_flg){   /* every 10msec */
            BLIP_TP14 = 1;
            task_flg = 0;

            // Execute next task every 50msec.
            // space out the tasks to minimize loading
            task_num++;
            switch(task_num){
                case 1:

                    /* update motor task */
                    mtr_do_state(X_AX);

                    /* Update Sensor Status */
                    chk_sensor_status();
                    break;

                case 2:
                    /* update motor task */
                    mtr_do_state(Y_AX);

                    // read and convert ADC values
                    adc_update();
                    break;

                case 3:
                    /* update motor task */
                    mtr_do_state(Z_AX);

                    update_error();
                    if(mtrpsu_state != old_mtrpsu_state){
                        printf("\nMTR_PWR: %bd", (BYTE)mtrpsu_state);
                        old_mtrpsu_state = mtrpsu_state;
                    }
                    break;

                case 4:
                    /* update motor task */
                    mtr_do_state(P_AX);

                    do_cal_oper();    /* handle cal operations */

                    do_debug_menu();     /* Debug Menu */
                    break;

                case 5:
                    /* update motor task */
                    mtr_do_state(R_AX);

                    /* run cycle test (if needed) */
                    do_cyc_test();

                    sec_scaler++;
                    if(sec_scaler >= 5){  /* every 250msec */
                        sec_scaler = 0;
                        BLINK_LED = !BLINK_LED;   // toggle LED on/off
                        if(rotsw != old_rotsw){
                            printf("\nRotSw: %bd", rotsw);
                            old_rotsw = rotsw;

                            /* RotSw Usage:
                             |   0 = normal
                             |   1 = Bypass Travel Limits
                             |   2 = Home Sensor Test Mode
                             |   3..7 = reserved
                             |   8 = No CAN comm
                             |   9 = Wake Up in BOOT Rom
                             |  10..15 = reserved
                             */

                            /* pos 1 = bypass Travel Limits */
                            if(rotsw == 1)
                                set_lmt_bypass(1);
                            else if(bypass_tvl_lmts)
                                set_lmt_bypass(0);

                            /* pos 2 = Home Sensor Test Mode */
                            if(rotsw == 2)
                                set_home_test(1);
                            else if(home_test_mode)
                                set_home_test(0);

                        }

#if 0
                        /* 1.0 Minute Tasks */
                        minute_timer--;
                        if(minute_timer ==0){
                            minute_timer = 240;

                            /* if system has been idle for many minutes - set IDLE flag */
                            if(idle_timer != 0){
                                idle_timer--;
                                if(idle_timer == 0){
                                    sys_alarm |= SAL_IDLE;
                                }
                            }
                        }
#endif

                    }   /* end 250msec tasks */
                    task_num = 0;  /* repeat sequence */
                    break;

                case 6:  /* dummy case */
                    mtr_do_state(R_AX);
                    chk_sensor_status();
                    adc_update();
                    update_error();
                    do_cyc_test();
                    break;

            } /* end switch(task) */
            BLIP_TP14 = 0;
        } /* end if(task) */

        /* Execute Software Reset if commanded */
        /* (first wait for CAN TX to complete) */
        if(sw_rst_flg && !can_tx_busy){
             do_sw_reset(1);  /* Reset Whole System */
        }
    }
}


/*
|------------------------------------------------------------
|   INIT() - system initialization
|
|   This routine is called once immediately after wakeup to
|   initialize the processor and all required routines.
|
|------------------------------------------------------------
*/
void init(void){
    int n;

    // disable watchdog timer
    WDTCN = 0xDE;
    WDTCN = 0xAD;

    // Disable all interrupts
    IE = 0x00;          /* EA = 0 */
    EIE1 = 0x00;
    EIE2 = 0x00;
    IP = 0x00;           /* all low priority */
    EIP1 = 0x00;
    EIP2 = 0x00;

    SFRPAGE = 0;
    RSTSRC = 0x02;      // enable VDDMON reset

    SFRPAGE = CONFIG_PAGE;        //Port SFR's on Configuration page (0F)

    //  Configure I/O pins
    P0 = 0xFF;        // all outputs high (or input)
    P0MDOUT = 0x79;   // 1:push-pull outputs: P0.0(TX0), P0.3(SCL), P0.4(TP14),
                      //                    P0.5(TP15), P0.6(TP16)
                      // 0:open-drain/inputs: P0.1(RX1), P0.2(SDA), P0.7(ME2/)

    P1 = 0xFF;        // outputs high (or don't care)
    P1MDIN = 0x2F;    // 1:Digital I/O P1.5(TP21), P1.3(CAN_TERM), P1.2(DRV_EN), P1.1(AC_ON), P1.0(AC_STRT)
                      // 0:Analog Input: P1.7 (24VM_MON), P1.6(24V_MON), P1.4(CN_MON)
    P1MDOUT = 0x2F;   // 1:push-pull outputs: P1.5, P1.3, P1.2, P1.1, P1.0
                      // 0:open-drain/inputs: P1.7, P1.6, P1.4

    P2 = 0xFF;        // all inputs
    P2MDIN = 0x3F;    // 0:Analog mode: P2.7 (CP0-), P2.6 (CP0+)
                      // 1:Digital I/O: P2.5, P2.4, P2.3, P2.2, P2.1, P2.0
    P2MDOUT = 0x00;   // 1:push-pull outputs: none
                      // 0:open-drain/inputs: all

    P3 = 0xFF;        // outputs high (or inputs)
    P3MDIN = 0xFF;    // 0:Analog mode: none
                      // 1:Digitial I/O:  all
    P3MDOUT = 0x0E;   // 0:open-drain/inputs:
                      // 1:push-pull output: P3.3, P3.2, P3.1

    //   Setup I/O pins and crossbar assignments
    XBR0 = 0x05;      // enable: UART0EN + SMB0EN (I2C)
    XBR1 = 0x00;      // enable: none
    XBR3 = 0x80;      // enable: CTXOUT = push/pull
    // Enable Crossbar
    XBR2 = 0x40;      // enable: WeakPullup(0), XBARE

    //  Setup External data bus
    SFRPAGE = 0;      // External Memory Interface page (0)
    EMI0CF = 0x00;         // disabled;

    //  Motor Supply OFF
    mtrpsu_timer = 0;
    mtrpsu_state = 0;
    mtrpsu_cmd = 0;
    old_mtrpsu_state = 0;
    AC_STRT_N = 1;   /* OFF */
    AC_ON_N = 1;     /* OFF */

    BLIP_TP21 = 0;
    BLIP_TP16 = 0;

    //  Configure and switch to Crystal Oscillator
    SFRPAGE = CONFIG_PAGE;          // switch to config page to config oscillator
    OSCXCN = 0x67;                  // start external oscillator; 24.0 MHz Crystal
    for (n=0; n<255; n++);          // delay about 1ms
    while ((OSCXCN & 0x80) == 0);   // wait for OSC to stabilize
    CLKSEL |= 0x01;                 // switch to external oscillator

    /* Setup Time Based Interrupt
     |    10msec
     |    Timer 0 in 16-bit mode 1
     |    clk=sysclk/4
     |    reload = 65536-[(24000000/4)*10e-3] = 65536-60000=5536
     */
    SFRPAGE = TIMER01_PAGE;   /* 0 */
    CKCON = 0x11; // Timer1.clk=sysclk, timer0.clk=sysclk/4
    TMOD = 0x21;  // Timer1=8-bit autoreload (mode2)
                  // Timer0=16-bit timer (mode1)
    TL0 = TH0 = 0xFF;  // immediate reload
    TR0 = 1;      // start timer 0
    ET0 = 1;      // Enable Timer 0 Interrupt

    init_uart();     /* setup UART for 19200 baud debug terminal */
    EA = 1;          /* from now on, interrupts enabled */
    show_vers();

//    set_pwr_state(PWR_INIT);
    i2c_init();      /* I2C routines */
    cfg_init();      /* load config[] values */
    can_init();      /* init can task */
    analog_init();   /* init Analog systems */
    mtr_init();      /* init Mtr control task */

    SFRPAGE = LEGACY_PAGE;  /* Default SFR page (0) */

}


/*
|-------------------------------------------------------------------------
|  TIMER0_ISR()  -  Timer 0 interrupt service routine
|
|  This routine is called every 10msec as a result of Timer0 overflow.
|
|
|-------------------------------------------------------------------------
*/
void Timer0_ISR (void) interrupt 1
{
//    BYTE btemp1, btemp2;
    static BYTE xdata mtrpsu_timer;
    BYTE  btemp;

    static xdata BYTE new_rotsw;
    static xdata BYTE db_cnt;

    BLIP_TP15 = 1;   /* blip */

    TR0 = 0;    /* stop timer 0 */
    TH0 = HIGHBYTE(5536);  /* 10msec */
    TL0 = LOWBYTE(5536);
    TR0 = 1;   /* start timer 0 */

    timer++;   /* global tick timer */
    task_flg = 1;  /* time to execute next "task" in main loop */

    // Handle MTR_PSU ON/OFF control:
    // note: This logic is handled here to ensure consistent reliable time delays
    // during turn on.
    // Turn on Softstart relay first, then Main relay after short delay.
    // This allows time for the capacitors to charge, and avoid
    // excessive inrush current which would otherwise damage the relay
    // and fuses.
    //
    // Pass bit variables:
    //    mtrpsu_cmd:    0 = turn OFF, 1=turn ON Mtr supply
    // Return status:
    //    mtrpsu_state:  0 = OFF, 1=Mtr supply is ON
    //
    if(mtrpsu_state){  /* currently ON */
        if(mtrpsu_cmd == 0){  /* request to turn OFF? */
            /* no delay required on turn off */
            AC_STRT_N = 1;   /* OFF */
            AC_ON_N = 1;     /* OFF */
            mtrpsu_state = 0;
        }
        /* else leave both ON */
    }
    else{ /* currently OFF */
        if(mtrpsu_timer != 0){  /* currently in process of TURN ON */
            // after short delay, turn on BOTH relays
            // Note: once we start sequence ignore cmd until finished
            mtrpsu_timer--;
            if(mtrpsu_timer == 0){
                AC_STRT_N = 0;   /* ON */
                AC_ON_N = 0;     /* ON */
                mtrpsu_state = 1;
            }
        }
        else if(mtrpsu_cmd){  /* request to turn ON? */
            // Start by turning on Softstart relay for short time...
            AC_STRT_N = 0;   /* ON */
            mtrpsu_timer = (BYTE)config[CFG_MTRPSU_SSDLY];
        }
        /* else stay OFF */
    }


    /* read and debounce rotary switch */
    btemp = (~P3 >> 4) & 0x0F;
    if(btemp != new_rotsw){  /* any change since last time? */
        new_rotsw = btemp;
        db_cnt = 5;
    }
    else{  /* no change this time */
        if(db_cnt)
            db_cnt--;
        else{
            /* if no change for 50msec, then use new values */
            rotsw = new_rotsw;
        }
    }


    // handle CAN timer task
    can_tmr_task();

    BLIP_TP15 = 0;   /* blip */

}


/*
|-------------------------------------------------------------------------
|   SHOW_VERS()  - print program version string on debug port
|--------------------------------------------------------------------------
*/
void show_vers(void)
{
    /* Show version string in format of
     |   "Version Name, 1.23 3/15/02 - Mar 15 08:19:50 2002"
     |   where Version Name and version #'s are defined
     |   in project.h file.
     */
    printf("\n\n%s, %bd.%02bd - %bd/%02bd/%02bd",
        Version_Name,
        Version_Major,
        Version_Minor,
        Version_Month,
        Version_Day,
        Version_Year);
    printf(" (%s %s)",
        __TIME__,
        __DATE__);
}

/*
|-----------------------------------------------
|   SHOW_SERNO()  -  show unit serial number
|-----------------------------------------------
*/
void show_serno(void)
{
    printf("\nUnit Serial Number: %u", config[CFG_SERNO]);
}


/*
|---------------------------------------
|   DELAY() -  delay 10msec x N
|---------------------------------------
*/
void delay(int dly)
{
    int stime;

    stime = timer;
    while(timer - stime < dly){ };
}




/*
|---------------------------------------------------------------
|  DRV_EN_SET()  -  turn DRIVE ENABLE on/off
|---------------------------------------------------------------
*/
void drv_en_set(BYTE on){
    if(on){
        if(!(pwr_stat & PWR_DRV_ENB)){  /* 0x10 */
            DRV_EN_N = 0;
            pwr_stat |= PWR_DRV_ENB;
            printf("\nDRV_EN: 1 ");
        }
    }
    else {
        if(pwr_stat & PWR_DRV_ENB){   /* 0x10 */
            DRV_EN_N = 1;
            pwr_stat &= ~PWR_DRV_ENB;
            printf("\nDRV_EN: 0 ");
        }
    }
}


/*
|------------------------------------------------------
|   MTR_PWR()  -  call to turn motor PSU on/off
|------------------------------------------------------
*/
void mtr_pwr(BYTE on){

    if(on
#if 0
        && !(sys_alarm & SAL_SIM)) {  /* Unless Simulation Mode */
#else
        ){
#endif
        if(mtrpsu_cmd == 0){
            /* Let Timer IRQ handle power up sequence */
            mtrpsu_cmd = 1;
            pwr_stat |= PWR_MTR;
        }
    }
    else{  /* Turn OFF */
        /* Turn OFF immediately - don't wait for Timer IRQ */
        if(mtrpsu_cmd){
            EA = 0;  /* protect from timer IRQ */
            mtrpsu_cmd = 0;
            AC_STRT_N = 1;   /* OFF */
            AC_ON_N = 1;     /* OFF */
            mtrpsu_state = 0;
            EA = 1;
            pwr_stat &= ~PWR_MTR;
        }
    }
}


/*
|---------------------------------------------------------------
|  ANALOG_INIT()  -  initialize Analog sub-systems
|
|  ADC0 - 12-bit ADC
|  ADC2 -  8-bit ADC (not used)
|  DAC0/1 - DAC outputs (not used)
|  REF0 - Analog reference
|  CMP0 - Comparators
|---------------------------------------------------------------
*/
void analog_init(void){

    SFRPAGE = ADC0_PAGE;   /* 0 */
    REF0CN = 0x07;   /* use internal VREF, enable Temp sensor */


    /* 12-bit ADC0 */
//    HVA0CN = 0x80;   /* HVAMP enabled, gain=0.05 (48V max input) */
    HVA0CN = 0x80 | ((BYTE)config[CFG_HVDA_GAIN] & 0x0F);
    ADC0CF = 0xF8;   /* use SYSCLK/32, PGA gain = 1 */
    ADC0CN = 0xC0;   /* ADC0 enabled, LP tracking mode, manual start, right justify */

    AMX0CF = 0x00;   /* all single-ended inputs */
    AMX0SL = 0x0F;   /* select MUX ch: 15 = temp sensor */

    /* 8-bit ADC2 */
    SFRPAGE = ADC2_PAGE;   /* 2 */
    AMX2CF = 0x00;   /* All signled-ended inputs */
    AMX2SL = 0;      /* select CH0 (to start) */
    ADC2CF = 0x39;   /* SYSCLK/8, gain = 1 */
    ADC2CN = 0xC0;   /* ADC2 enabled, LP tracking mode, manual start */


    /* DAC0/1 outputs */
    SFRPAGE = DAC0_PAGE;   /* 0 */
    DAC0CN = 0x00;   /* Disable DAC0  */

    SFRPAGE = DAC1_PAGE;   /* 0 */
    DAC1CN = 0x00;   /* Disable DAC1  */


    /* Comparators
     | setup CP0 for power fail interrupt on falling edge.
     */
    SFRPAGE = CPT0_PAGE;   /* 1 */
    CPT0CN = 0x8C;   /* CP0 enabled, max pos hysteresis, no neg hyst */
    CPT0MD = 0x10;   /* falling edge interrupts, 100ns response (fastest) */

    /* others are not used */

}


/*
|-----------------------------------------------------------------------
|   ADC0_CONVERT()  -  initiate an ADC conversion and return result
|
|   This routine will initiate a conversion using ADC0, then
|   wait for and return the 12-bit result.
|
|   These channels are available:
|     0 = spare
|     1 = spare
|     2 = spare
|     3 = spare
|     4 = HVDA - 24V motor supply monitor
|     5 = AGND
|     6 = P3EVEN (not available)
|     7 = P3ODD (not available)
|     8 = Temp Sensor
|
|   Result is returned as 16-bit unsigned value, left justified.
|
|  *** Note *** This routine doesn't seem to work correctly when
|  called from TIMER IRQ routine?  Not sure why but we hang here!
|------------------------------------------------------------------
*/
WORD  adc0_convert(BYTE ch)
{
    WORD  tick;

    SFRPAGE = ADC0_PAGE;   /* 0 */

    AMX0SL = ch;    /* select MUX channel */
    AD0INT = 0;
    AD0BUSY = 1;    /* start conversion */
    tick = 0x8000;
    while(!AD0INT){
        tick--;
        if(tick == 0){
            if(adc0_fault == 0){
                printf("\nADC0 Timeout.");
                adc0_fault = 1;
            }
            return(0);
        }
    };
    adc0_fault = 0;
    return(ADC0);   /* return 16-bit value */

}

/*
|-------------------------------------------------------------------------
|   ADC2_CONVERT()  -  initiate an 8-bit ADC conversion and return result
|
|   This routine will initiate a conversion using ADC2, then
|   wait for and return the 8-bit result.
|
|   These channels are available:
|     0 = not used
|     1 = not used
|     2 = not used
|     3 = not used
|     4 = 24VCN_MON, Console supply voltage, scale: 12V/V
|     5 = not used
|     6 = 24V_MON, logic supply voltage, scale: 12V/V
|     7 = 24VP_MON, brake supply voltage, scale: 12V/V
|
|   Result is returned as 8-bit unsigned value, left justified.
|------------------------------------------------------------------
*/
BYTE adc2_convert(BYTE ch)
{
    WORD tick;

    SFRPAGE = ADC2_PAGE;   /* 2 */

    AMX2SL = ch;    /* select MUX channel */
    AD2INT = 0;
    AD2BUSY = 1;    /* start conversion */

    tick = 0x8000;
    while(!AD2INT){
        tick--;
        if(tick == 0){
            if(adc2_fault == 0){
                printf("\nADC2 Timeout.");
                adc2_fault = 1;
            }
            return(0);
        }
    };
    adc2_fault = 0;
    return(ADC2);   /* return 16-bit value */
}


/*
|-------------------------------------------------------------
|   ADC_UPDATE()  -  read & convert ADC values
|
|   Scale factors are derived such that:
|     value = (adc * scaler) / 4096
|
|   24V monitor:
|     scaler = 2.41v * 12v/v * 10 = 289 = value at full scale
|
|-------------------------------------------------------------
*/
void adc_update(void){

    int itemp;

    // use HVDA to measure 24V Motor supply
    //
    itemp = adc0_val[ADC0_24M] = adc0_convert(ADC0_24M);
    itemp = itemp - config[CFG_ADC4_OFFS];
    itemp = ((long)itemp * (long)config[CFG_ADC4_SCALER]) >> 12;
    if(itemp < 0)
        mon_24m = 0;
    else
        mon_24m = itemp;

    adc2_val[ADC2_MON_24] = adc2_convert(ADC2_MON_24);
    mon_24 = v24_cnv(adc2_val[ADC2_MON_24]);

    adc2_val[ADC2_MON_24M] = adc2_convert(ADC2_MON_24M);
//   not useful because Mtr GND != CPU GND
//    mon_24m = v24_cnv(adc2_val[ADC2_MON_24M]);

    adc2_val[ADC2_MON_24CN] = adc2_convert(ADC2_MON_24CN);
    mon_24cn = v24_cnv(adc2_val[ADC2_MON_24CN]);

    btemp_degc = get_board_temp();

}



/*
|-------------------------------------------------------------
|    V24_CNV - convert 8-bit ADC value to 24V scaled value
|-------------------------------------------------------------
*/
WORD v24_cnv(BYTE adc)
{
    WORD val;

#if 0
    if(adc >= 65535/V24_SCALE)
        return(255);  /* 25.5v */
    val = adc;
    val = val * V24_SCALE;  /* 292 */
    return(HIGHBYTE(val+128));
#else
    val = adc;
    val = ((val * 146)+64)>>7;

    return(val);
#endif
}

/*
|-------------------------------------------------------------------
|   GET_BOARD_TEMP()  -  read board temp. ADC and convert to DegC
|
|   Use built in die temperature sensor on Cygnal 8051C040 to
|   determine board temperature.
|
|   Temp (degC) ~= ((adc-1319)*843)/4096
|
|   Note: Equation is derived from data sheet description, based
|         on Vref = 2.41v.
|
|-------------------------------------------------------------------
*/
BYTE get_board_temp(void)
{
    int itemp;

    #define  BTEMP_SCALE   843
    #define  BTEMP_OFFS   1319

    /* convert ADC channel - store result for debug */
    itemp = adc0_val[ADC0_BTEMP] = adc0_convert(ADC0_BTEMP);

    /* convert to Deg C */
    itemp = itemp - 1319;
    itemp = ((long)itemp * 843L) >> 12;
    if(itemp < 0)
        return(0);
    else
        return((BYTE)itemp);
}



/*
|-------------------------------------------------------------------
|  SET_ERROR() -  set system error code
|
|  Call this routine when a new error is detected or an old one
|  clears.
|
|-------------------------------------------------------------------
*/
void set_error(
    BYTE err_code
    )
{

    if(err_code == 0){   /* clear error */
        printf("\nClr Sys Error ");
        sys_err = 0;
        pwr_stat &= ~PWR_ERROR;
    }
    else if(sys_err == 0){  /* not already handling another error */
        sys_err = err_code;

        /* set flag on any mtr error */
        pwr_stat |= PWR_ERROR;  /* power off */

        printf("\nNew Sys Error: %bu", sys_err);
        if(sys_err >= 100)  /* show text error */
            printf(" -%s", serr_nam[sys_err-100]);

        if((BYTE)config[CFG_BEEP_MSK] & BEEP_SYSERR)
            beep_cnt+=3;
    }
    /* else ignore subsequent errors */
}



/*
|-------------------------------------------------------------------
|  UPDATE_ERROR() -  update system error handling
|
|  This routine will process system errors and decide when
|  its OK to clear any try again.  It must be called from the
|  main task loop every 50msec.
|
|  For now use simple logic:
|    1) any error stops motions.
|    2) wait for operator to release all commands
|        (any_motion_active bit)
|    3) wait additional 2 seconds
|    4) clear error (unless FAIL mode)
|
|-------------------------------------------------------------------
*/
void update_error(void)
{
    static BYTE xdata err_timer;

    /* if error exists then check for OK to clear */
    if(sys_err){

        /* wait for ENABLE to be released */
        if(moten){
            err_timer = 0;
        }
        /* special case for holding ENABLE without HC comm */
        else if((sys_err == TM_HC_COMM_ERR)
          && (estat & MOT_ENB_1)){
            err_timer = 0;
        }
        else{
            err_timer++;
            if(err_timer >= 40){  /* 2.0 sec delay */
                set_error(0);  /* clear error */
                err_timer = 0;  /* restart timer for next error */
            }
        }
    }
}


#if 0  // Not currently needed
int min(int a, int b)
{
    return(MIN(a, b));
}

int max(int a, int b)
{
    return(MAX(a, b));
}
#endif


/*
|----------------------------------------------------------------
|  CHK_SENSOR_STATUS()  - update sensor status
|
|  This routine is called every 50msec from the main task
|  to check & update various sensor status inputs.
|----------------------------------------------------------------
*/
void chk_sensor_status(void)
{
    static xdata BYTE old_estat;
    static xdata BYTE estp_cnt;
    static xdata BYTE sys_estp_cnt;
    static xdata BYTE pwr_cnt;
    static xdata BYTE goto_state;
    static xdata BYTE old_goto_state;
    static xdata BYTE goto_dly;
    static xdata BYTE old_pwr_stat;
    xdata BYTE goto_cmd;

    if(SYS_ENB_MON)   /* System Enable on remote I/F: 0=enable, 1=OFF */
        estat &= ~SYS_ENB;
    else
        estat |= SYS_ENB;

    if(ES_1_MON)     /* ESTOP #1 monitor: 0=fault, 1=OK */
        estat &= ~ESTOP_1;
    else
        estat |= ESTOP_1;

    if(ES_2_MON)     /* Estop #2 monitor: 0=fault, 1=OK*/
        estat &= ~ESTOP_2;
    else
        estat |= ESTOP_2;

    if(ESTOP_RLY)    /* Estop Relay: 0=OK, 1=fault */
        estat |= ESTOP_FAULT;
    else
        estat &= ~ESTOP_FAULT;


    if(ME1_N) {       /* HandControl Motion Enable: 0=enable, 1=no motion */
        estat &= ~MOT_ENB_1;
    }
    else {
        estat |= MOT_ENB_1;
    }
    switch(me1_st){
        case 0:  /* init */
            if((estat & MOT_ENB_1)    /* wake up with enable PRESSED? */
              && (config[CFG_ME_TMOUT] != 0)) {
                me1_tmr++;
                if(me1_tmr > config[CFG_ME_TMOUT]){
                    set_error(TM_STK_HC_ENB_ERR);
                    me1_st = 3;
                    me1_tmr = 0;
                }
            }
            else{
                me1_st = 1;  /* OFF */
            }
            break;

        case 1:  /*  OFF */
            if(estat & MOT_ENB_1){  /* ON */
                me1_tmr = 0;   /* start timeout timer */
                me1_st = 2;
            }
            /* else stay OFF */
            break;

        case 2:  /*   ON */
            if(estat & MOT_ENB_1){  /* ON */
                if(run_cyc_test){  /* ignore timeout in LIFECYCLE mode */
                    me1_tmr = 0;
                }
                else{  /* check for timeout */
                    me1_tmr++;
                    if( (me1_tmr > config[CFG_ME_TMOUT])
                      && (config[CFG_ME_TMOUT] != 0) ){
                        set_error(TM_STK_HC_ENB_ERR);
                        me1_st = 3;
                        me1_tmr = 0;
                    }
                }
            }
            else {   /* OFF */
                me1_st = 1;
            }
            break;

        case 3:   /*  Fault */
            /* wait here until released */
            if(estat & MOT_ENB_1){  /* ON */
                me1_tmr = 0;
            }
            else{  /* OFF */
                me1_tmr++;
                if(me1_tmr > 20){  /* off for 1.0 sec */
                    me1_st = 1;  /* OFF state */
                }
            }
            break;
    }


    /*
    |    ME2_N monitors the hardware motion enable for the remote interface.
    |    This signal will be true when:
    |        a) System Estop is cleared (K6 energized)
    |        b) Safety Module turns on its Enable Relay
    |            i)  TM1 & TM2 must be active
    |            ii)  Neither Table Estop nor System Estop reported (in TM1)
    |            iii) RME is requested (TM2 4.6).
    |                 AC2 Cmd 6 must be sent to set RME.
    |     ** Note **  Safety Module makes this decision, so all we get here is
    |                 a hardware signal on/off (MOT_ENB_2).
    */
    if(ME2_N)        /* Remote Motion Enable: 0=enable, 1=nomotion */
        estat &= ~MOT_ENB_2;
    else
        estat |= MOT_ENB_2;
    switch(me2_st){
        case 0:  /* init */
            if((estat & MOT_ENB_2)    /* wake up with enable PRESSED? */
              && (config[CFG_ME_TMOUT] != 0)) {
                me2_tmr++;
                if(me2_tmr > config[CFG_ME_TMOUT]){
                    set_error(TM_STK_AC_ENB_ERR);
                    me2_st = 3;
                    me2_tmr = 0;
                }
            }
            else{
                me2_st = 1;  /* OFF */
            }
            break;

        case 1:  /*  OFF */
            if(estat & MOT_ENB_2){  /* ON */
                me2_tmr = 0;   /* start timeout timer */
                me2_st = 2;
            }
            /* else stay OFF */
            break;

        case 2:  /*   ON */
            if(estat & MOT_ENB_2){  /* ON */
                if(run_cyc_test){  /* ignore timeout in LIFECYCLE mode */
                    me2_tmr = 0;
                }
                else{
                    me2_tmr++;
                    if( (me2_tmr > config[CFG_ME_TMOUT])
                      && (config[CFG_ME_TMOUT] != 0)){
                        set_error(TM_STK_AC_ENB_ERR);
                        me2_st = 3;
                        me2_tmr = 0;
                    }
                }
            }
            else {  /* OFF */
                me2_st = 1;
            }
            break;

        case 3:   /*  Fault */
            /* wait here until released */
            if(estat & MOT_ENB_2){  /* ON */
                me2_tmr = 0;
            }
            else{  /* OFF */
                me2_tmr++;
                if(me2_tmr > 20){  /* off for 1.0 sec */
                    me2_st = 1;  /* OFF state */
                }
            }
            break;
    }

    if(CN_A_N)      /* HandControl connected: 0=connected, 1=open */
        estat &= ~CON_A;
    else
        estat |= CON_A;

    if(CN_B_N)      /* Remote I/F connected: 0=connected, 1=open */
        estat &= ~CON_B;
    else
        estat |= CON_B;

    /* show any status change */
    if(estat != old_estat){
        printf("\nEstat: %02bXh", estat);
        old_estat = estat;
    }


    /* debounce Estop state */
    if(estat & (ESTOP_FAULT+ESTOP_1+ESTOP_2)){
        tbl_estop = 1;
        estp_cnt = 4;
    }
    else{
        if(estp_cnt)
            estp_cnt--;
        else
            tbl_estop = 0;
    }
    if(tbl_estop != old_tbl_estop){
        old_tbl_estop = tbl_estop;
        printf("\nTable E-Stop:");
        if(tbl_estop){
            if(estat & ESTOP_1)
                printf(" ESTOP #1");
            if(estat & ESTOP_2)
                printf(" ESTOP #2");
            printf(" Activated!");
            set_error(TM_TBL_ESTOP_ERR);
            all_stop();
        }
        else
            printf(" cleared");
    }

    /* Track Motion Enable from either controller */
    /* Note: HC Enable overrides AC Enable */
    if((me1_st == 2)   /* HandControl Enable pressed */
      && can_hc1_ok)         /* HC1 comm OK */
        moten = HC_MOTEN;
    else if((me2_st == 2)  /* Remote Enable Active */
      && can_ac1_ok)         /* AC1 comm OK */
        moten = AC_MOTEN;
    else
        moten = NO_MOTEN;  /* OFF */

    if(moten != old_moten){
        old_moten = moten;
        printf("\nMoten: ");
        if(moten == HC_MOTEN)
            printf(" HC ON");
        else if(moten == AC_MOTEN)
            printf(" AC ON");
        else
            printf(" OFF");

        /* When Motion Enable is pressed check for various fault conditions */
        if(moten){
            if(tbl_estop)
                set_error(TM_TBL_ESTOP_ERR);
            else if((mtr_comm_stat[X_AX] & MTR_COMM_OK)==0)
                set_error(TM_X_COMM_ERR);
            else if((mtr_comm_stat[Y_AX] & MTR_COMM_OK)==0)
                set_error(TM_Y_COMM_ERR);
            else if((mtr_comm_stat[Z_AX] & MTR_COMM_OK)==0)
                set_error(TM_Z_COMM_ERR);
            else if((mtr_comm_stat[P_AX] & MTR_COMM_OK)==0)
                set_error(TM_P_COMM_ERR);
            else if((mtr_comm_stat[R_AX] & MTR_COMM_OK)==0)
                set_error(TM_R_COMM_ERR);
            // In ELCC mode - HC cannot override SYS_ESTOP
            else if((elcc_stat & ELCC_MODE) && sys_estop)
                set_error(TM_SYS_ESTOP_ERR);
        }
    }

    /* If Handcontrol Enable is Pressed but there is NO HC Comm - Error */
    if((estat & MOT_ENB_1)   /* HandControl Enable pressed */
      && !can_hc1_ok)         /* NO HC1 comm  */
        set_error(TM_HC_COMM_ERR);

#if 0
    /* If power is inhibited due to error, wait for Enable to be cleared */
    if(pwr_stat & PWR_ERROR){
        if(moten == 0)
            pwr_stat &= ~PWR_ERROR;
    }
#endif

    /* System E-stop (enable) */
    if(!(estat & SYS_ENB)){
        sys_estop = 1;
        sys_estp_cnt = 4;
    }
    else{
        if(sys_estp_cnt)
            sys_estp_cnt--;
        else
            sys_estop = 0;
    }
    if(sys_estop != old_sys_estop){
        old_sys_estop = sys_estop;
        printf("\nsystem E-Stop:");
        if(sys_estop){
            printf(" Activated!");
            // If Motions are already enabled - declare ESTOP fault
            if((elcc_stat & ELCC_MODE) && moten)
                set_error(TM_SYS_ESTOP_ERR);
        }
        else
            printf(" cleared");
    }


    /* Turn ON/OFF motor power */
    if(tbl_estop 
       || (pwr_stat & PWR_ERROR) 
       || (sys_estop && (elcc_stat & ELCC_MODE))
       ){
        /* ESTOP or ERROR - turn off power immediately */
        mtr_pwr(0);  /* ESTOP or PWR_ERROR */
    }
    else if(moten && (pwr_stat & PWR_DRV_ENB)){
        mtr_pwr(1);
        pwr_cnt = 10;  /* 10x50msec = 1/2 second delay */
    }
    else{  /* MOT Enable just released */
        /* after 1/2 sec delay, turn off power */
        if(pwr_cnt)
            pwr_cnt--;
        else
            mtr_pwr(0);
    }


    /* if -ALL- AMPs are OK then enable drive power */
    if( (mtr_comm_stat[X_AX] & MTR_PWR_OK)
        && (mtr_comm_stat[Y_AX] & MTR_PWR_OK)
        && (mtr_comm_stat[Z_AX] & MTR_PWR_OK)
        && (mtr_comm_stat[P_AX] & MTR_PWR_OK)
        && (mtr_comm_stat[R_AX] & MTR_PWR_OK)
        && (rotsw != 8)  /* don't allow power if CAN comm is disabled */
        && !(pwr_stat & PWR_ERROR)
         )  {  /* no CAN in mode 1 - so disable DRV_EN */
        drv_en_set(1);
    }
    else{
        drv_en_set(0);
    }


    /* Here we handle Remote Motion Enable
     |    Three conditions must be true for Motion Enable from Remote:
     |     1)  Communication OK
     |     2)  Request for MOTEN via AC1 message (ac_moten flag)
     |     3)  Request to ARM moten logic via AC2 cmd type 6 on
     |
     |    Alternately a special simulated MOTEN can be used
     |    ('1' command), but this at least requires a bypass
     |    jumper in J6-2 to J6-7 for SYS_EN true.
     |
     |  Note:  If Safety Module is installed (168-91-036), then
     |         this logic is not used since relay (U5) is not installed.
     |         Rather the Safety Module does effectively the same
     |         logic.
     */
    if( (ac_moten && arm_rem_enable && can_ac_active_flag)
      || sim_moten){  /* simulated ME */
        REM_ME_N = 0;  /* ON */
        pwr_stat |= PWR_REM_ME;   /* 0x20 */
    }
    else{
        REM_ME_N = 1;  /* OFF */
        pwr_stat &= ~PWR_REM_ME;  /* 0x20 */
    }


    /* If remote requests Motion Enable BUT there is a Table or system E-stop condition
    |  then report error
    */
    if(ac_moten != old_ac_moten){
        old_ac_moten = ac_moten;
        if(ac_moten){
            if(tbl_estop)
                set_error(TM_TBL_ESTOP_ERR);
            else if(sys_estop)
                set_error(TM_SYS_ESTOP_ERR);
        }
    }


    // Here we track GoTo moves & beep when done.
    // For AutoCAL cmds, clear active status when all axes have completed.
    // Cmd can be from local debug menu or from CAN user control
    // Resulting value is also sent in TM2
    if(moten){
        if(auto_cal_cmd)  // Debug menu AutoCAL command
            goto_cmd = auto_cal_cmd;
        else
            goto_cmd = user_goto_cmd;     // from HC1/AC1
    }
    else {
        goto_cmd = 0;
    }

    switch(goto_state){
         case  0:  /* OFF */
             if(goto_cmd){
                 goto_state = 1;
                 goto_dly = 10;  /* 500msec start delay */
             }
             act_goto_cmd = goto_cmd;    // report cmd active in TM2
             break;

         case  1:  /* 500msec delay */
             if(goto_cmd == 0){
                 goto_state = 0;   // abort
             }
             else if (--goto_dly == 0){
                 goto_state  = 2;
             }
             act_goto_cmd = goto_cmd;    // report cmd active in TM2
             break;

         case 2:  /* look for all motions done */
             if(goto_cmd == 0) {
                 goto_state = 0;  // abort
             }
             else if((goto_cmd == GOTO_AUTO_TEST)
               || (goto_cmd ==  GOTO_AUTO_CAL)){
                 goto_state = 4;   // AutoCAL in process
             }
             else{
                 if(ax_im == 0){  /* wait until all axes have stopped */
                     if(goto_enb == ax_ip){
                         if((BYTE)config[CFG_BEEP_MSK] & BEEP_GOTO_DONE)
                             beep_cnt++;
                         goto_state = 3;
                     }
                 }
             }
             act_goto_cmd = goto_cmd;    // report cmd active in TM2
             break;

         case 3:  /* Done - wait for cmd released */
             if(goto_cmd == 0)
                 goto_state = 0;
             act_goto_cmd = goto_cmd;    // report cmd active in TM2
             break;

         case 4:  /* AutoCAL in process */
             if(auto_cal_act == 0){  // All axes are now done
                 if(act_goto_cmd){
//                     if(goto_enb == auto_cal_done){
//                         beep_cnt+=2;   // Hurray! Hurray!
//                     }
                     act_goto_cmd = 0;   // tell SGI we're done (via TM2)
                 }
                 auto_cal_cmd = 0;   // stop Debug command (if on)
                 if(bypass_tvl_lmts)
                     set_lmt_bypass(0);  /* on/off */

                 // Wait for AutoCAL command to be released
                 if((goto_cmd != GOTO_AUTO_TEST)
                   && (goto_cmd !=  GOTO_AUTO_CAL))
                     goto_state = 0;

                 // Note: If user aborts AutoCAL before complete, then
                 //       wait for mtr state machines to cleanup before
                 //       exiting here..
                 //
                 //  Releasing MotionEnable during Autocal will abort in
                 //  each axis state machine, then abort here too.

             }
             break;
    }
    if(goto_state != old_goto_state){
        printf("\nGoTo St:%bd  goto_cmd:%02bX goto_enb:%02bX",
            goto_state, goto_cmd, goto_enb);
        old_goto_state = goto_state;
    }

    /* show any status change */
    if(pwr_stat != old_pwr_stat){
        printf("\npwr_stat: %02bXh", pwr_stat);
        old_pwr_stat = pwr_stat;
    }

}


/*
|-----------------------------------------------------------------------------------------
|  DO_CAL_OPER()  -  handle user cal MENU operations
|
|  This routine is called every 50msec from the main task
|  to process user commands for CAL operations by means
|  of user pushbutton operations on the Handcontrol and
|  the status display.
|
|  Most operations are started by pressing and holding a
|  particular button down and also the REL/ABS button together for
|  3 seconds, at which point an alert message is shown on the status
|  display.   At this point if the operator can then release the ABS/REL
|  button (while continuing to hold the JOG button) then pressing the ZERO
|  button on the display, then the action is performed.
|
|  These operations are handled:
|      Hold Pushbutton       Action
|      -----------------------------------------------------------------
|      ABS/REL+ZERO          Enter CAL menu
|      ABS/REL+HOME          Prompt to: store HOME positions with ZERO button
|      ABS/REL+TREAT         Prompt to: store TREAT positions with ZERO button
|      ABS/REL+X UP/DWN      Prompt to: Zero X axis, set low limit, set high limit
|      ABS/REL+Y UP/DWN      Prompt to: Zero Y axis, set low limit, set high limit
|      ABS/REL+Z UP/DWN      Prompt to: Zero Z axis, set low limit, set high limit
|      ABS/REL+P UP/DWN      Prompt to: Zero P axis, set low limit, set high limit
|      ABS/REL+R UP/DWN      Prompt to: Zero R axis, set low limit, set high limit
|
|  After holding the ABS/REL + ZERO buttons for 3 seconds the status display
|  will enter a CAL menu which these choices:
|      Press ZERO to Run Auto CAL
|      Press ZERO to Run Auto TEST
|      Press ZERO to Set All CAL
|      Press ZERO to Set/Clear Limit Bypass
|      Press ZERO to Set/Clear Home Test
|      Press ZERO to Exit CAL Menu
|
|  Each press of the ABS button will advance to the next choice, andn will loop around
|  after all are shown.
|
|  When the desired option is displayed, then pressing ZERO button will execute the
|  particular action.
|
|
|  After holding down any of the XYZPR jog buttons for 3 seconds
|  along with the ABS/REL button the status display prompt for the
|  desired action.   Three different actions can be accomplished, each
|  selected by pressing the ABS/REL button to cycle through the choices.
|      Press ZERO to CAL position
|      Press ZERO to Set Low Limit
|      Press ZERO to Set High Limit
|
|  If at anytime the ENABLE is pressed then operations are
|  cancelled.   If at anytime the original command button
|  is released, then the operations are aborted.
|
|-----------------------------------------------------------------------------------------
*/
void do_cal_oper(void)
{
    static BYTE xdata  cal_st;  /* cal operations state */
    static BYTE xdata  cal_op;  /* what operation to do */
    static WORD xdata  cal_tmr;  /* delay timer */
    static BYTE xdata  old_cal_key;
    static BYTE xdata  old_zpb, old_rpb;

    BYTE cal_key;

    /* Decide what operation to do, based on what buttons are pressed */
    if(moten) {
        cal_key = 0;   /* no CAL operation if Enable pressed */
    }
    else if(can_hc_active_flag){  /* one or more button pressed on HC */
        if(ax_cmd[X_AX] == 0x01)  /* goto HOME */
            cal_key = 2;  /* Store HOME */
        else if(ax_cmd[X_AX] == 0x02)  /* goto TREAT */
            cal_key = 3;  /* Store TREAT */
        else if(ax_cmd[X_AX] != 0)    /* any X jog cmd */
            cal_key = 4;
        else if(ax_cmd[Y_AX] != 0)   /* any Y jog cmd */
            cal_key = 5;
        else if(ax_cmd[Z_AX] != 0)   /* any Z jog cmd */
            cal_key = 6;
        else if(ax_cmd[P_AX] != 0)   /* any P jog cmd */
            cal_key = 7;
        else if(ax_cmd[R_AX] != 0)   /* any R jog cmd */
            cal_key = 8;
        else
            cal_key = 0;
    }
    else if(zpb){   /* ZERO button on Status Display */
        cal_key = 1;   /* CAL Menu */
    }
    else {
        cal_key = 0;
    }

    switch(cal_st){
        default:
        case 0:   /* idle */
            /* wait for REL/ABS pushbutton and one other CAL select button */
            if(rpb  &&  cal_key  /* wait for keypush */
                && (BYTE)config[CFG_ENB_USR_CAL]){  /* optionally disable whole CAL mode */
                cal_st++;
                cal_tmr = 1;
                old_cal_key = cal_key;
                /* setup operation */
                switch(cal_key){
                    case  1:
                        cal_op = ALERT_SHW_MENU;
                        break;
                    case  2:
                        cal_op = ALERT_SET_HOME;
                        break;
                    case  3:
                        cal_op = ALERT_SET_TREAT;
                        break;
                    case  4:
                        cal_op = ALERT_SET_XCAL;
                        break;
                    case  5:
                        cal_op = ALERT_SET_YCAL;
                        break;
                    case  6:
                        cal_op = ALERT_SET_ZCAL;
                        break;
                    case  7:
                        cal_op = ALERT_SET_PCAL;
                        break;
                    case  8:
                        cal_op = ALERT_SET_RCAL;
                        break;
                }
            }
            old_rpb = rpb;
            break;

        case 1:  /* 3.0 second delay */
            /* continue to hold REL/ABS button and one other select key */
            if(rpb && (cal_key == old_cal_key)){
                cal_tmr++;
                if(cal_tmr >= 60){  /* 3.0 sec delay */
                    if(cal_op == ALERT_SHW_MENU)
                        cal_st = 2;  // MENU ops
                    else
                        cal_st = 10;  // XYZPR cal ops
                }
            }
            else{  /* abort */
                cal_st = 0;
            }
            old_rpb = rpb;
            break;

        case 2:   /* CAL Menu Operations */
            // wait for ZERO and ABS release
            if(!zpb && !rpb){
                cal_st = 3;
                cal_tmr = 0;    // reset timeout timer
            }
            cal_op = ALERT_SHW_MENU;
            sys_alert = cal_op;  /* show message */
            break;

        case 3:   /* CAL Menu operations */
            if(moten) {  // ABORT
                cal_st = 0;      // exit CAL menu
                cal_op = 0;
            }
            // REL selects menu choice
            // ZERO executes menu choice
            else if(rpb != old_rpb){
                if(rpb){  // New REL push
                    // select next Menu Choice
                    switch(cal_op){
                        case ALERT_SHW_MENU:
                            // on first push, show first menu item
                            cal_op = ALERT_RUN_AUTOCAL;
                            break;

                        case ALERT_RUN_AUTOCAL:
                            cal_op = ALERT_RUN_AUTOTEST;
                            break;

                        case ALERT_RUN_AUTOTEST:
                            cal_op = ALERT_SET_ALLCAL;
                            break;

                        case ALERT_SET_ALLCAL:
                            if(bypass_tvl_lmts)
                                cal_op = ALERT_CLR_LMTBP;   // Clear Travel Limit Bypass
                            else
                                cal_op = ALERT_SET_LMTBP;   // SET Travel Limit Bypass
                            break;

                        case ALERT_CLR_LMTBP:
                        case ALERT_SET_LMTBP:
                            if(home_test_mode)
                                cal_op = ALERT_CLR_HMTST;   // Clear Home Test mode
                            else
                                cal_op = ALERT_SET_HMTST;   // SET Home Test mode
                            break;

                        case ALERT_CLR_HMTST:
                        case ALERT_SET_HMTST:
                            cal_op = ALERT_CLR_MENU;
                            break;

                        default:
                        case ALERT_CLR_MENU:
                            cal_op = ALERT_RUN_AUTOCAL;  // beginning of menu
                            break;
                    }
                    cal_tmr = 0;    // reset timeout timer
                }
                old_rpb = rpb;
            }
            else if(zpb != old_zpb){
                if(zpb){  // New ZERO push
                    // Execute current menu choice
                    switch(cal_op){
                        case ALERT_RUN_AUTOCAL:
                            cal_op = ALERT_STRT_AUTOCAL;
                            cal_st = 5;   // wait for ENABLE
                            break;

                        case ALERT_RUN_AUTOTEST:
                            cal_op = ALERT_STRT_AUTOTEST;
                            cal_st = 5;   // wait for ENABLE
                            break;

                        case ALERT_SET_ALLCAL:
                            set_x_pos(0);
                            set_y_pos(0);
                            set_z_pos(0);
                            set_p_pos(0);
                            set_r_pos(0);
                            break;

                        case ALERT_CLR_LMTBP:
                            set_lmt_bypass(0);
                            cal_op = ALERT_SET_LMTBP;
                            break;

                        case ALERT_SET_LMTBP:
                            set_lmt_bypass(1);
                            cal_op = ALERT_CLR_LMTBP;
                            break;

                        case ALERT_CLR_HMTST:
                            set_home_test(0);
                            cal_op = ALERT_SET_HMTST;
                            break;

                        case ALERT_SET_HMTST:
                            set_home_test(1);
                            cal_op = ALERT_CLR_HMTST;
                            break;

                        default:
                        case ALERT_CLR_MENU:
                            cal_st = 0;      // exit CAL menu
                            cal_op = 0;
                            break;
                    }
                    if((BYTE)config[CFG_BEEP_MSK] & BEEP_CAL_OP)
                        beep_cnt++;
                    cal_tmr = 0;    // reset timeout timer
                }
                old_zpb = zpb;
            }
            sys_alert = cal_op;  /* show message */
            // Timeout after 60 seconds of no actions
            cal_tmr++;
            if(cal_tmr > 1200){
                cal_st = 0;
                sys_alert = 0;
            }
            break;

        case 5:   /* Wait for ENABLE to start AUTOCAL/AUTOTEST */
            if(moten) {
                // ** add short delay here??? ***
                // Start AUTOCAL sequence
                if(cal_op == ALERT_STRT_AUTOCAL)
                    auto_cal_cmd = GOTO_AUTO_CAL;
                else if(cal_op == ALERT_STRT_AUTOTEST)
                    auto_cal_cmd = GOTO_AUTO_TEST;
                cal_st = 0;
                sys_alert = 0;
            }
            // Allow REL button to cancel and return to menu
            else if(rpb != old_rpb){
                if(rpb){  // New REL push
                    // select next Menu Choice
                    switch(cal_op){
                        case ALERT_STRT_AUTOCAL:
                            cal_op = ALERT_RUN_AUTOTEST;
                            break;

                        case ALERT_STRT_AUTOTEST:
                            cal_op = ALERT_SET_ALLCAL;
                            break;
                    }
                    cal_tmr = 0;    // reset timeout timer
                    cal_st = 4;   // return to menu
                }
                old_rpb = rpb;
                sys_alert = cal_op;  /* show message */
            }
            else{
                sys_alert = cal_op;  /* show message */
                // Timeout after 60 seconds of no actions
                cal_tmr++;
                if(cal_tmr > 1200){
                   cal_st = 0;
                   sys_alert = 0;
                }
            }
            break;


        case 10:   /* XYZPR operations - show message - wait for action */
            if(cal_key == old_cal_key){  // Must continue to hold axis key!
                if(zpb != old_zpb){    // Then press ZERO to execute
                    if(zpb){
                        /* execute CAL operation */
                        switch(cal_op){
                            case ALERT_SET_HOME:
                                store_curr_goto(0);
                                break;
                            case ALERT_SET_TREAT:
                                store_curr_goto(1);
                                break;
                            case ALERT_SET_XCAL:
                                set_x_pos(0);
                                break;
                            case ALERT_SET_YCAL:
                                set_y_pos(0);
                                break;
                            case ALERT_SET_ZCAL:
                                set_z_pos(0);
                                break;
                            case ALERT_SET_PCAL:
                                set_p_pos(0);
                                break;
                            case ALERT_SET_RCAL:
                                set_r_pos(0);
                                break;
                            case ALERT_SET_XLLIM:
                                cal_set_lim(X_AX, 0);
                                break;
                            case ALERT_SET_YLLIM:
                                cal_set_lim(Y_AX, 0);
                                break;
                            case ALERT_SET_ZLLIM:
                                cal_set_lim(Z_AX, 0);
                                break;
                            case ALERT_SET_PLLIM:
                                cal_set_lim(P_AX, 0);
                                break;
                            case ALERT_SET_RLLIM:
                                cal_set_lim(R_AX, 0);
                                break;
                            case ALERT_SET_XHLIM:
                                cal_set_lim(X_AX, 1);
                                break;
                            case ALERT_SET_YHLIM:
                                cal_set_lim(Y_AX, 1);
                                break;
                            case ALERT_SET_ZHLIM:
                                cal_set_lim(Z_AX, 1);
                                break;
                            case ALERT_SET_PHLIM:
                                cal_set_lim(P_AX, 1);
                                break;
                            case ALERT_SET_RHLIM:
                                cal_set_lim(R_AX, 1);
                                break;
                        }

                        if((BYTE)config[CFG_BEEP_MSK] & BEEP_CAL_OP)
                            beep_cnt++;
                        cal_st++;  /* done */
                    }
                    old_zpb = zpb;
                }
                else if(cal_key >= 4){  /* XYZPR actions */
                    /* each press of ABS/REL button will cycle between
                     |  3 choices:  set CAL, set Low Limit, set High Limit */
                    if(rpb != old_rpb){
                        if(rpb){
                            if(cal_op >= 18)
                                cal_op -= 12;
                            else
                                cal_op += 6;
                        }
                        old_rpb = rpb;
                    }
                }
                sys_alert = cal_op;  /* show message */
            }
            else{  /* abort */
                cal_st = 0;
                sys_alert = 0;
            }
            break;

        case 11:   /* operation complete - wait for keys released */
            if(cal_key == 0){
                cal_st = 0;
            }
            sys_alert = 0;  /* release messages */
            break;
    }
}


/*
|----------------------------------------------------------------
|   CAL_SET_LIM()  -  save current position as Low/High Limit
|----------------------------------------------------------------
*/
void cal_set_lim(
   BYTE ax,     /* axis 0..4 */
   BYTE sel     /* 0:low, 1:high */
   )
{
    int pos;

    pos = ax_pos[ax];
    ee_write(CFG_LLMT+ax+(sel*5), pos);

    /* send updates values to DMC */
    mtr_reinit(ax);
    mtr_update_all();

    printf("\nSet Lim: ax:%bd  h/l:%bd  pos:%d",
        ax, sel, pos);
}



/* end TM.C */
