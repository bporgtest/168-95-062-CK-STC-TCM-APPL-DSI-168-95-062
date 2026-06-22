/*
|    Misc Power fail interrupt and NV save routines
|    created for testing.  Not currently used..
*/

/* global variable */
#if ENB_PWR_FAIL
WORD  nv_nxt_ndx;    /* next location to save in FLASH */
#endif


/*  In main after other init, before start of main loop */
#if ENB_PWR_FAIL
    /* Here we wait until 24V supply is fully up, then we enable the
     | power fail interrupt.   Supply has noise and ripple on it, so
     | here wait long enough to ensure it is clean.  Normally power
     | is already up (due to 20msec LED delay above), but check here
     | to be sure.
     */
    wait_cp0();   /* wait for 24V fully up */
    EIP1 |= 0x10;  /* CP1 high priority */
    EIE1 |= 0x10;  /* Enable CPI IRQ */

    /* Restore critical values saved in FLASH */
    nv_restore();
#endif



/* in analog_init() */
    /* Comparators 
     | setup CP0 for power fail interrupt on falling edge.
     */
    SFRPAGE = CPT0_PAGE;   /* 1 */
    CPT0CN = 0x8C;   /* CP0 enabled, max pos hysteresis, no neg hyst */
    CPT0MD = 0x10;   /* falling edge interrupts, 100ns response (fastest) */


#if ENB_PWR_FAIL
/*
|----------------------------------------------------------------
|  CP0_ISR()  -   Comparator 0 interrupt
|
|  Interrupt handler for comparator 0.  Used for power fail
|  interrupt.
|----------------------------------------------------------------
*/
void CP0_ISR (void) interrupt 10
{

    EA = 0;   /* disable all interrupts */
    BLIP_TP21 = 1;

    /* Save critical values in NV */
    nv_save();

    SFRPAGE = CPT0_PAGE;   /* 1 */
    CPT0CN &= ~0x10;  /* clear IRQ flag */

    /* Normally we will loose power soon and we want to stay here 
     | until power has failed completely (voltage monitor will
     | assert reset.   However if the source of this interrupt
     | was a false alarm due to a power glitch, then we need
     | to recover and resume normal operations.
     */
    wait_cp0();
    EA = 1;

    /* resume original operations */
}


void wait_cp0(void)
{
    WORD cnt;

    BLIP_TP21 = 1;
    cnt = 0x8000;   
    SFRPAGE = CPT0_PAGE;   /* 1 */
    /* Wait awhile (~35msec) to ensure power is UP */
    while(cnt > 0){
        if((CPT0CN & 0x40)==0){  /* voltage is still too low */
            cnt = 0x8000;   /* restart timer */
            CPT0CN &= ~0x10;  /* clear IRQ flag */
        }
        else {            /* voltage now OK */
            cnt--;       
        }
    }
    BLIP_TP21 = 0;
}


/* Define magic ptrs to save FLASH values 
 | This uses a full 512 byte FLASH sector
 | from 0xFA00 to 0xFBFF.  This limits the usable
 | code size to areas below this.
*/
//  Values can be READ from this sector
#define  nv_dat_rd ((int code *) 0xFA00)
//  Values can be WRITTEN to this sector (PSWE=1)
#define  nv_dat_wr ((int xdata *) 0xFA00)

/*
|----------------------------------------------------------------
|  NV_RESTORE()  -   restore special NV values from Flash
|
|  This routine is called once during system initialization
|  to restore special non-volatile values from FLASH memory
|  and to setup FLASH memory for later storage.
|
|  Two values are saved/restored:
|      int ax_pos[0]
|      int ax_pos[1]
|  Note: value of 0xFFFF (-1) is not allowed.   
|----------------------------------------------------------------
*/
void nv_restore(void)
{
    WORD i;

    SFRPAGE = 0;

    FLSCL = 0x80;     /* Flash writes disabled (for now) */
    PSCTL = 0x00;     /* access normal CODE space (disable scratchpad) */

    /* find first blank location */
    for(i=0; i<256; i+=2){
        if(nv_dat_rd[i] == 0xFFFF)
            break;
    }

    if(i < 2){
        /* no values found - assume buffer never stored... */
        ax_pos[X_AX] = 0;
        ax_pos[Y_AX] = 0;
    }
    else{
        /* recover NV values */
        ax_pos[X_AX] = nv_dat_rd[i-2];
        ax_pos[Y_AX] = nv_dat_rd[i-1];

        /* sign extend if needed (since only 15-bit values are stored) */
        if(ax_pos[X_AX] & 0x4000)
            ax_pos[X_AX] |= 0x8000;
        if(ax_pos[Y_AX] & 0x4000)
            ax_pos[Y_AX] |= 0x8000;
    }

    if(i < 256){
        /* remember where to store next values */
        nv_nxt_ndx = i;
    }
    else{   /* buffer is full */
        /* erase buffer */
        ea_flg = EA;
        EA = 0;   /* hold off interrupts during this wildness */
        FLSCL = 0x81;   /* enable FLASH erase/writes */
        PSCTL = 0x03;   /* SFLE=0, PSEE=1, PSWE=1 - enable Erase */
        nv_dat_wr[0] = 0x00;   /* dummy write to initiate sector erase */
        PSCTL = 0x00;   /* disable flash erase, write */
        EA = ea_flg;       /* restore EA */

        /* next store will be at beginning */
        nv_nxt_ndx = 0;
    }

    printf("\nX_POS:%d   Y_POS:%d  nv_nxt_ndx:%d",
        ax_pos[X_AX], ax_pos[Y_AX], nv_nxt_ndx);

}

/*
|----------------------------------------------------------------
|  NV_SAVE()  -   save special NV values in Flash
|
|  This routine is called to save special critical values
|  into FLASH memory.   Typically this occurs as part 
|  of the power down handling.
|
|  A 512 byte FLASH sector is used for storage.   Each store
|  operation will store the values in the next free locations.
|  
|----------------------------------------------------------------
*/
void nv_save(void)
{

    BLIP_TP16 = 1;
    SFRPAGE = 0;
    ea_flg = EA;
    EA = 0;   /* hold off interrupts during this wildness */
    FLSCL = 0x81;   /* enable FLASH erase/writes */
    PSCTL = 0x01;   /* SFLE=0, PSEE=0, PSWE=1 - enable writes */

    /* Note: While PSWE is set, we cannot write to any XDATA 
     |       variable.   You can read, but not write.  Its 
     |       OK to access internal DATA type values.
     */

    /* normally buffer is already erased, but include this
     | here to be sure */
    if(nv_nxt_ndx >= 256){
        /* erase buffer */
        PSCTL = 0x03;   /* SFLE=0, PSEE=1, PSWE=1 - enable Erase */
        nv_dat_wr[0] = 0x00;   /* dummy write to initiate sector erase */
        PSCTL = 0x00;   /* disable flash erase, write */
        nv_nxt_ndx = 0;
        PSCTL = 0x01;   /* disable flash erase, enable flash write */
    }

    /* write values (only save 15-bit values) */
    nv_dat_wr[nv_nxt_ndx] = ax_pos[X_AX] & 0x7FFF;
    nv_dat_wr[nv_nxt_ndx+1] = ax_pos[Y_AX] & 0x7FFF;

    PSCTL = 0x00;   /* disable flash write */
    FLSCL = 0x80;   /* disable FLASH erase/writes */

    nv_nxt_ndx += 2;   /* OK to update now */

    EA = ea_flg;       /* restore EA */
    BLIP_TP16 = 0;

}
#endif  // #if ENB_PWR_FAIL


