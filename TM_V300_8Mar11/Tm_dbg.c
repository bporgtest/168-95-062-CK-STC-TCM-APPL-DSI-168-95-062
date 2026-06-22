/*  2/29/04
|=========================================================================
|
|  TM_DBG.C
|
|  Debug Routines for Table Module
|
|  Routines in this module:
|    do_debug_menu() - process debug commands
|    SHOW_DEBUG_DATA() - show misc. debug data on debug terminal
|    DO_SW_RESET()  -   execute software reset
|    SHUT_DOWN()  -   turn off everything
|    GET_INT()  -  enter integer value from keyboard
|    SHW_ONOFF()  -  print ON/OFF message
|=========================================================================
*/

#include <stdio.h>       // printf...
#include <ctype.h>       // toupper...
#include "regf040.h"     // SFR declarations
#include "tm_uart.h"     // UART.C defines
#include "tm_can.h"      // CAN.C defines
#include "tm.h"          // project defines
#include "tm_cfg.h"      // CFG defines

bit db_show_flag;

/*** Local Prototypes ***/
void show_debug_data(void);
void dbg_act_cmd(void);


/*
|---------------------------------------------------
|   DO_DEBUG_MENU()  -  handle debug menu tasks
|---------------------------------------------------
*/
void do_debug_menu(void)
{
    char c;
    static BYTE xdata db_timer = 0;
    int xdata stat, itemp;
//    WORD xdata wtemp1, wtemp2;
    char xdata btemp;
    BYTE i, j, n;
    int itemp2, itemp3, itemp4, itemp5;


    if(db_show_flag){
        btemp = LOWBYTE(timer);  /* global 10msec ticker.. */
        if (btemp-db_timer > 50){  /* every 50x10msec = 1/2 second */
            if((BYTE)config[CFG_DB_TERM_TYPE] == 1){  /* ANSI terminal (Hyperterminal) */
                putchar(ESC);
                putchar('H');
            }
            else{   /* TV920 terminal */
                putchar(0x1E);   /* home cursor (no clear screen) */
            }
            show_debug_data();
            db_timer = btemp;
        }
    }

    c = if_getchar();  /* get character (if available) */
    if(c){
        switch(toupper(c)){
            case '?':
                show_vers();
                show_serno();
                printf("\n A - Show debug data ");
                printf("\n C - Enter Config values");
                printf("\n D - show CAN status");
                printf("\n E - send DEBUG Action Message");
                printf("\n G - show GOTO positions");
                printf("\n H - toggle HOME Sensor Test mode");
                printf("\n K - run AutoCAL sequence ");
                printf("\n J - toggle SERVICE mode on/off");
                printf("\n K - start AutoCAL");
                printf("\n L - toggle LIFE CYCLE moves on/off");
//                printf("\n M - toggle MOTOR power on/off");
                printf("\n P - edit current Positions");
                printf("\n R - enter User GoTo positions");
                printf("\n S - show ROTSW");
                printf("\n T - toggle Travel Limit bypass");
                printf("\n U - CFG Utility menu");
                printf("\n V - show Version");
                printf("\n X - Clear screen");
//                printf("\n Z - Zero XYZTR position");
                printf("\n^A - Toggle debug data show");
                printf("\n^R - software RESET");
                printf("\n 1 - toggle ME");
                printf("\n 6 - test BEEP");
                break;

            case 'A':
                show_debug_data();
                break;

            case 'C': /* set Config values */
                printf("\nEnter Config (0=TM, 1=X, 2=Y, 3=Z, 4=P, 5=R): ");
                c = getchar();
                if(c == '0')
                    cfg_enter();
                else if(c >= '1' && c <= '5')
                    mtr_enter(c-'1');  /* 0=X, 1=Y... */
                else  // <ESC>
                    printf("\n");
                break;

            case 'D': /* show CAN data */
                can_show_stat();
                break;

            case 'E':  /* debug ACTION cmd */
                dbg_act_cmd();
                break;

            case 'G': /* show GOTO postions */
                show_goto_positions(0);
                show_goto_positions(1);
                break;

            case 'H':  /* toggle Home Sensor Test mode */
                set_home_test(!home_test_mode);
                break;

            case 'J':  /* Toggle Service Mode */
                set_service_mode(!service_mode);
                break;

            case 'K':   /* Startup AutoCAL sequence */
                if(auto_cal_cmd){  /* if already running, then STOP */
                    auto_cal_cmd = 0;       /* stop */
                }
                else {
                    if(!moten) {
                        printf("\nRequires ENABLE before starting AutoCAL");
                    }
                    else if(!service_mode){
                        printf("\nRequires SERVICE MODE for AutoCAL");
                    }
                    else {
                        printf("\nEnter 0=AutoTEST only, 1=Full AutoCAL: ");
                        c = getchar();
                        if(c == '0')
                            auto_cal_cmd = GOTO_AUTO_TEST;
                        else if(c == '1')
                            auto_cal_cmd = GOTO_AUTO_CAL;
                        /* else ignore */
                    }
                }
                break;

            case 'L':
                /* toggle Life Cycle ON/OFF */
                if(run_cyc_test){
                    run_cyc_test = 0;
                }
                else if((BYTE)config[CFG_CYC_TEST]){  /* must be enabled */
                    if(moten) {
                        run_cyc_test = 1;  /* start */
#if HOME_EV_TEST  // special TEST ONLY
                        for(n=0; n<5; n++){
                            ev_cnt[n] = hm_cnt[n] = 0;
                        }
#endif
                    }
                    else
                        printf("\nRequires ENABLE before starting Lifecycling");
                }
                printf("\nLifeCycle: ");
                shw_onoff(run_cyc_test);
                break;
#if 0
                /* test LUT */
                printf("\nEnter ecnt value: ");
                get_int(&itemp);
                ang_cnv(itemp);
#endif
                break;

#if 0
            case 'M':  /* toggle motor power */
                mtr_pwr(!mtrpsu_cmd);
                break;
#endif

            case 'P':  /* edit POSITIONs */
                btemp = 0;
            xp:
                EA = 0;
                itemp = ax_pos[X_AX];
                EA = 1;
                printf("\nX_POS [%5d]: ", itemp);
                gets(sbuf, SBUFLEN);
                if(sbuf[0] == ESC)  /* abort entry */
                    goto endp;
                else if(sbuf[0] == '\b')   /* backup one parameter */
                    goto xp;
                stat = sscanf(sbuf, "%i", &itemp);
                if(stat == 1)
                   btemp |= 0x01;

            yp:
                EA = 0;
                itemp2 = ax_pos[Y_AX];
                EA = 1;
                printf("Y_POS [%5d]: ", itemp2);
                gets(sbuf, SBUFLEN);
                if(sbuf[0] == ESC)  /* abort entry */
                    goto endp;
                else if(sbuf[0] == '\b')   /* backup one parameter */
                    goto xp;
                stat = sscanf(sbuf, "%i", &itemp2);
                if(stat == 1)
                    btemp |= 0x02;

            zp:
                EA = 0;
                itemp3 = ax_pos[Z_AX];
                EA = 1;
                printf("Z_POS [%5d]: ", itemp3);
                gets(sbuf, SBUFLEN);
                if(sbuf[0] == ESC)  /* abort entry */
                    goto endp;
                else if(sbuf[0] == '\b')   /* backup one parameter */
                     goto yp;
                stat = sscanf(sbuf, "%i", &itemp3);
                if(stat == 1)
                    btemp |= 0x04;

           tp:
                EA = 0;
                itemp4 = ax_pos[P_AX];
                EA = 1;
                printf("P_POS [%5d]: ", itemp4);
                gets(sbuf, SBUFLEN);
                if(sbuf[0] == ESC)  /* abort entry */
                    goto endp;
                else if(sbuf[0] == '\b')   /* backup one parameter */
                    goto zp;
                stat = sscanf(sbuf, "%i", &itemp4);
                if(stat == 1)
                    btemp |= 0x08;

                EA = 0;
                itemp5 = ax_pos[R_AX];
                EA = 1;
                printf("R_POS [%5d]: ", itemp5);
                gets(sbuf, SBUFLEN);
                if(sbuf[0] == ESC)  /* abort entry */
                    goto endp;
                else if(sbuf[0] == '\b')   /* backup one parameter */
                    goto tp;
                stat = sscanf(sbuf, "%i", &itemp5);
                if(stat == 1)
                    btemp |= 0x10;

                endp:
                    if(btemp & 0x01)
                        set_x_pos(itemp);
                    if(btemp & 0x02)
                        set_y_pos(itemp2);
                    if(btemp & 0x04)
                        set_z_pos(itemp3);
                    if(btemp & 0x08)
                        set_p_pos(itemp4);
                    if(btemp & 0x10)
                        set_r_pos(itemp5);
                    /* save values in FLASH */
                break;

            case 'R':
                printf("\nEnter User Positions\n");
                i = 0;
                j = 0;
                n = 0;
                while(j < 8){
                    itemp = config[CFG_GOTO_POS_1_X+n];
                    printf("User Pos %bd %c[%5d]: ", j, ax_nam[i], itemp);
                    gets(sbuf, SBUFLEN);
                    if(sbuf[0] == ESC)  /* abort entry */
                        break;
                    else if(sbuf[0] == '\b'){   /* backup one parameter */
                        if(i > 0){
                           i--;
                           n--;
                        }
                        else if(j > 0){
                            j--;
                            i = 4;
                            n--;
                        }
                        printf("\n");
                    }
                    else{
                        stat = sscanf(sbuf, "%i", &itemp);
                        if(stat == 1)
                            ee_write(CFG_GOTO_POS_1_X+n, itemp);
                        n++;  /* next NV location */
                        i++;  /* next axis */
                        if(i >= 5){
                            i = 0;
                            j++;
                        }
                    }
                }
                break;

            case 'S':  /* show RotSw */
                printf("\n RotSw Usage: ");
                printf("\n  0 = normal mode ");
                printf("\n  1 = Bypass Travel Limits");
                printf("\n  8 = no CAN comm");
                printf("\n  9 = wake up BOOT loader");
                printf("\n (others reserved)");
                printf("\n Current Setting:  %bd", rotsw);
                break;

            case 'T':  /* toggle travel limit bypass */
                set_lmt_bypass(!bypass_tvl_lmts);
                break;

            case 'X':
                clear_screen();
                break;

            case 'U':  /* CFG util */
                cfg_util();
                break;

            case 'V':  /* show Version */
                printf("\nShow Vers> 0=TM, 1=XY, 3=Z, 4=PR, 6=HC, 7=SD: ");
                c = getchar();
                if(c == '0')   /* TM */
                    show_vers();
                else if(c >= '0' && c <= '7'){
                    can_wait_act();  /* wait until OK to send */
                    can_get_vers(c - '0');
                }
                break;

#if 0   /* use P cmd instead */
            case 'Z':
                printf("\nSelect XYZTR to Zero Position(s) or A=all:");
                c = getchar();
                c = toupper(c);
                if(c == 'X')
                    set_x_pos(0);
                else if(c == 'Y')
                    set_y_pos(0);
                else if(c == 'Z')
                    set_z_pos(0);
                else if(c == 'T')
                    set_p_pos(0);
                else if(c == 'R')
                    set_r_pos(0);
                else if(c == 'A'){
                    set_x_pos(0);
                    set_y_pos(0);
                    set_z_pos(0);
                    set_p_pos(0);
                    set_r_pos(0);
                }
                break;
#endif

            case '1':  /* toggle Motion Enable */
                sim_moten = !sim_moten;
                printf("\nSimulated Moten: ");
                shw_onoff((BYTE)sim_moten);
                break;

            case '2':   /* extra motor values */
                mtr_show_vals(1);
                break;

            case '3':   /* Set Error Code */
                printf("\nSys_err[%bu]: ", sys_err);
                get_byte(&sys_err);
                break;

            case '4':   /* Set Alert Code */
                printf("\nSys_Alert[%bu]: ", sys_alert);
                get_byte(&sys_alert);
                break;

            case '6':  /* Test BEEP_CNT */
                printf("\nBeep_Cnt[%bd]: ", beep_cnt);
                get_byte(&beep_cnt);
#if 0
                gets(sbuf, SBUFLEN);
                if(sbuf[0] != ESC){
                    itemp = beep_cnt;
                    stat = sscanf(sbuf, "%d", &itemp);
                    if(stat == 1){
                        if(itemp < 0)
                            beep_cnt = 0;
                        else
                            beep_cnt = itemp;
                    }
                }
#endif
                break;

            case CNTL_A:  /* toggle continuous SHOW status */
                db_show_flag = !db_show_flag;
                if(db_show_flag){
                    clear_screen();
                }
                break;

            case CNTL_R:  /* software RESET */
                printf("\nReset: 0=TM, 1=XY, 3=Z, 4=PR, 6=HC, 7=SD, 8=ALL, 9=TM_BOOT_Loader: ");
                c = getchar();
                if(c == '0')
                    do_sw_reset(0);
                else if(c >= '1' && c <= '7'){
                    can_wait_act();   /* ensure no other ACT messages */
                    can_dev_rst(c-'0');
                }
                else if(c == '8')
                    do_sw_reset(1);  /* Reset ALL devices */
                else if(c == '9')
                    do_debug_exit();
                break;

            default:
                db_show_flag = 0;
                run_cyc_test = 0;
                sim_moten = 0;
                printf("\n");
                break;

        } /* end switch(c) */
        putchar('\n');
    }
}


/*
|-------------------------------------------------------------------------
|   SHOW_DEBUG_DATA() - show Debug data values
|
|  Note: Assuming buffered serial port, this routine requires
|  approximately 5msec to execute (includes mtr data).
|--------------------------------------------------------------------------
*/
void show_debug_data(void)
{


    printf("\n*** Debug Data ***");
    printf("\nrotsw:%2bd  timer:%5u",
        rotsw, timer);

    printf("\nADC0[4]:%5u  [8]:%5u  ADC2[4]:%3bu   [6]:%3bu   [7]:%3bu",
        adc0_val[4], adc0_val[8], adc2_val[4], adc2_val[6], adc2_val[7]);

    printf("\n24V:%2u.%uV  24M:%2u.%uV  24CN:%2u.%uV",
        mon_24/10, mon_24%10,
        mon_24m/10, mon_24m%10,
        mon_24cn/10, mon_24cn%10);
    printf("  BTemp:%2bu DegC", btemp_degc);
    printf("  Sys_Err:%bd", sys_err);

    mtr_show_vals(0);

    printf("\n\n");
}


/*
|--------------------------------------------------------------
|  GET_INT()  -  enter integer value from keyboard
|--------------------------------------------------------------
*/
BYTE get_int(int *val){
    int i_temp;

    i_temp = *val;
    gets(sbuf, SBUFLEN);
    if(sbuf[0] == ESC)
        return(0);  /* abort input */
    if(sscanf(sbuf, "%i", &i_temp)==1)
        *val = i_temp;
    return(1);  /* OK - new value entered or default accepted */
}

/*
|--------------------------------------------------------------
|  GET_BYTE()  -  enter BYTE value from keyboard
|--------------------------------------------------------------
*/
BYTE get_byte(BYTE *val){
    int i_temp;

    i_temp = *val;
    gets(sbuf, SBUFLEN);
    if(sbuf[0] == ESC)
        return(0);  /* abort input */
    if(sscanf(sbuf, "%i", &i_temp)==1)
        *val = i_temp;
    return(1);  /* OK - new value entered or default accepted */
}


#if 0
BYTE get_vel(int *vel)
{
    printf("\nEnter Velocity [%d]: ", *vel);
    return(get_int(vel));
}
#endif


/*
|-------------------------------------------------------------------------
|  DO_SW_RESET()  -   execute software reset
|--------------------------------------------------------------------------
*/
void do_sw_reset(BYTE rst_sys)
{
    printf("\n** Software Reset...");

    /* Optionally send RESET cmd to each system device */
    if(rst_sys){
        can_wait_act();
        can_dev_rst(DEV_X);   /* XY DMC */
        can_wait_act();
        can_dev_rst(DEV_Z);   /* Z DMC */
        can_wait_act();
        can_dev_rst(DEV_P);   /* PR DMC */
        can_wait_act();
        can_dev_rst(DEV_HC);  /* HC */
        can_wait_act();
        can_dev_rst(DEV_SD);  /* SD */
        can_wait_act();
    }
    while(tx_busy){};  /* wait for message to send. */
    shut_down();  /* turn everything off */
    EA = 0;

    SFRPAGE = 0;
    RSTSRC = 0x03;  /* force H/W reset (keep VDDMON enabled) */

}


/*
|-------------------------------------------------------------------------
|  SHUT_DOWN()  -   turn off everything
|
|  This routine will turn off or disable anything needed to ensure
|  a stable condition.  Typically it is used just prior to reset or
|  system shutdown.
|--------------------------------------------------------------------------
*/
void shut_down(void)  /* turn everything off */
{
    CAN_LED = 1;
    BLINK_LED = 1;
}




/*
|-------------------------------------------------------------------------
|   SHW_ONOFF()  -  print ON/OFF message
|--------------------------------------------------------------------------
*/
void shw_onoff(BYTE on)
{
    if(on)
        printf("ON  ");
    else
        printf("OFF ");
}

/*
|-------------------------------------------------------------------------
|  DO_DEBUG_EXIT()  -  Exit to Boot Loader
|--------------------------------------------------------------------------
*/
void do_debug_exit(void)
{
    void (*f)(void);

    printf("\n** Exiting to Boot Loader...");
    while(tx_busy){};  /* wait for message to send. */
    shut_down();  /* turn everything off */
    EA = 0;

    /* jump to absolute addr 0x00AB */
    f = 0x00AB;
    f();

}


/*
|-------------------------------------------------------------------------
|  DBG_ACT_CMD() - send debug ACTION cmd to device
|--------------------------------------------------------------------------
*/
void dbg_act_cmd(void)
{
    BYTE dev;
    BYTE c;

    printf("\nEnter Action Cmd pkt");
    c = get_dev();      printf("\nEnter Device (1=X, 2=Y, 3=Z, 4=P, 5=R, 6=HC, 7=SD): ");
    if(c >= '1' && c <= '7'){
        dev = c - '0';

        printf("\nAct_Cmd[%02bX]: ", act_cmd);
        if(get_byte(&act_cmd)==0)
            return;

        printf("\nAct_Subcmd[%02bX]: ", act_subcmd);
        if(get_byte(&act_subcmd)==0)
            return;

        printf("\nAct_data1[%04X]: ", act_data1);
        if(get_int(&act_data1)==0)
            return;

        printf("\nAct_data2[%04X]: ", act_data2);
        if(get_int(&act_data2)==0)
            return;

        printf("\nAct_data3[%04X]: ", act_data3);
        if(get_int(&act_data3)==0)
            return;

        can_tx_data[0] = act_cmd;
        can_tx_data[1] = act_subcmd;
        can_tx_data[2] = LOWBYTE(act_data1);
        can_tx_data[3] = HIGHBYTE(act_data1);
        can_tx_data[4] = LOWBYTE(act_data2);
        can_tx_data[5] = HIGHBYTE(act_data2);
        can_tx_data[6] = LOWBYTE(act_data3);
        can_tx_data[7] = HIGHBYTE(act_data3);

        can_wait_act();  /* wait for OK to send */
        can_send_act(dev);
    }
}


BYTE get_dev(void)
{
    BYTE c;

    /* Note: X&Y, and P&R go together */
    printf("\nEnter Device: 0=TM, 1=XY, 3=Z, 4=PR, 6=HC, 7=SD: ");
    c = getchar();
    return(c);
}

/* end DBG.C */


