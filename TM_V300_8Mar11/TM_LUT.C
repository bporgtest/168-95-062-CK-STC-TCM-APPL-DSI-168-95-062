/*  TM_LUT.C  -  12/30/03
|=========================================================================
|
|  TM_LUT.C  
| 
|  Lookup Table routines for Accuray Autocouch.
| 
|  Routines in this module:
|     ANG_CNV()  -   convert Encoder position to Angle using LUT
|
|========================================================================= 
*/

#include <stdio.h>       // printf...
#include "regf040.h"	 // SFR declarations
#include "tm.h"          // project defines


/*** Local Prototypes ***/

/*
|--------------------------------------------------------------
|  ANG_LUT[]  -  Ecount to Angle Look Up Table
|
|  This table provides translation from encoder
|  counts to pitch angle.
|
|  Each table entry represents a step of 32 ecnts.
|  This allows easy shifter calculations.
|
|  The values stored in the table are scaled as
|  x160.   This allows them to be easily rounded
|  down to the nearest 0.1 deg using simple
|  shifters.
|
|  This table was created by doing a poly curve fit
|  on measured data.  The fitted equation is:
|     y = 3.77e-10x^3 + 0x^2 + 0.00530x
|  Then the data was multilpled by x160.
|--------------------------------------------------------------
*/
#define  LUT_SIZ        128     /* Number entries in Table */
#define  LUT_BASE     (-2048)   /* lowest ecnt of table */    
#define  LUT_SHIFTER      5     /* 32 ecnts per table step */

const int code ang_lut[LUT_SIZ] = {

      /* Degrees x 160 */
     -2255, -2204, -2154, -2104, -2055, -2007, -1960, -1913,   /*   0 */
     -1867, -1821, -1777, -1732, -1689, -1646, -1604, -1562,   /*   8 */
     -1521, -1481, -1441, -1401, -1362, -1324, -1286, -1249,   /*  16 */
     -1212, -1176, -1140, -1104, -1069, -1035, -1000,  -967,   /*  24 */
      -933,  -900,  -867,  -835,  -803,  -772,  -740,  -709,   /*  32 */
      -679,  -648,  -618,  -588,  -559,  -529,  -500,  -471,   /*  40 */
      -442,  -414,  -385,  -357,  -329,  -301,  -273,  -246,   /*  48 */
      -218,  -191,  -163,  -136,  -109,   -81,   -54,   -27,   /*  56 */
         0,    27,    54,    81,   109,   136,   163,   191,   /*  64 */
       218,   246,   273,   301,   329,   357,   385,   414,   /*  72 */
       442,   471,   500,   529,   559,   588,   618,   648,   /*  80 */
       679,   709,   740,   772,   803,   835,   867,   900,   /*  88 */
       933,   967,  1000,  1035,  1069,  1104,  1140,  1176,   /*  96 */
      1212,  1249,  1286,  1324,  1362,  1401,  1441,  1481,   /* 104 */
      1521,  1562,  1604,  1646,  1689,  1732,  1777,  1821,   /* 112 */
      1867,  1913,  1960,  2007,  2055,  2104,  2154,  2204    /* 120 */
};



/*
|--------------------------------------------------------------
|   ANG_CNV()  -   convert Encoder position to Angle using LUT
|--------------------------------------------------------------
*/
void ang_cnv(int ecnt)
{
    BYTE indx;
    int  ang, a1, a2;

    /* restrict Ecnt range to min/max supported by table */
    if(ecnt < LUT_BASE){
        ang = ang_lut[0];      /* bottom of table */
        indx = 0;
    }
    else if(ecnt >= LUT_BASE+((LUT_SIZ-1)*(1<<LUT_SHIFTER))){
        ang = ang_lut[LUT_SIZ-1];  /* top of table */
        indx = LUT_SIZ-1;
    }
    else {  /* normal */
        indx = (ecnt-LUT_BASE) >> LUT_SHIFTER;
        a1 = ang_lut[indx];    /* table value just below our value */
        a2 = ang_lut[indx+1];  /* table value just above our value */

        /* interpolate between two table values */
        ang = a1 + ((((ecnt-LUT_BASE) & 0x000F) * (a2-a1)) >> LUT_SHIFTER);
    }


    /* round down to nearest 0.1 deg step */
    /* Values in table are stored with x16, so simple shifter works here */
    if(ang >= 0)
        ang = (ang+8) >> 4;
    else  /* note: truncation only works correctly with positive values */
        ang = -((-ang+8) >> 4);

    printf("\nEcnt:%6d  Ndx:%bd  a1:%d  a2:%d  Ang:%5d",
            ecnt, indx, a1, a2, ang);
}

/* end lut.c */