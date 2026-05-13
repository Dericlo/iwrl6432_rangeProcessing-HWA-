/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <utils/mathutils/mathutils.h>


/* mmWave driver Include Files: */
#include <kernel/dpl/ClockP.h>
#include <ti_drivers_config.h>
//#include <ti_board_config.h>
#include <ti_drivers_open_close.h>
#include <ti_board_open_close.h>
#include <kernel/dpl/AddrTranslateP.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/TaskP.h>
#include <kernel/dpl/SystemP.h>
#include <kernel/dpl/HwiP.h>
#include <kernel/dpl/AddrTranslateP.h>
#include <drivers/hwa.h>
#include <drivers/hw_include/hw_types.h>
#include <drivers/hw_include/cslr_soc.h>
#include <drivers/edma.h>

#include <datapath/dpedma/v0/dpedmahwa.h>
#include <datapath/dpedma/v0/dpedma.h>
#include "mmw_cli.h"
#include "mmw_flash_cal.h"
#include "drivers/power.h"
#include "drivers/power_xwrLx4xx.h"
#include "drivers/prcm.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
/* mmWave SDK Include Files: */
#include <control/mmwave/mmwave.h>
#include <mmwavelink/include/rl_device.h>
#include <mmwavelink/include/rl_sensor.h>
#include <kernel/dpl/CycleCounterP.h>
//#include <utils/testlogger/logger.h>

 #include <kernel/dpl/SystemP.h>
#include <math.h>
#include <stdint.h>
#include <limits.h>
#include <drivers/gpio.h>
/*The following values are DigOutputSampRate values corresponding to ADC sampling rates in MSPS: {1.0, 1.25, 1.667, 2.0, 2.5, 4.0, 5.0, 6.667, 7.692, 10.0, 12.5}*/
const uint8_t ValidDigSampRates[11] = {100,80,60,50,40,25,20,15,13,10,8};

//#define FFT_1D 1



#define PI_F 3.14159265358979323846f

#define FFT_SIZE 128
#define BUFF_SIZE 128


/* FreeRTOS Task declarations. */
#define APP_CTRL_TASK_PRI    (7U)
#define APP_CTRL_TASK_STACK_SIZE (8*1024U)

/**
 * Buffers (src and dest) are needed for mem-2-mem data transfers.
 * This define is for the MAXIMUM size and hence the maximum data
 * which could be transferred using the sample test cases below.
 */
#define hwa_adc     CSL_APP_HWA_DMA0_RAM_BANK0_BASE
//#define hwa_fft     CSL_APP_HWA_DMA0_RAM_BANK1_BASE
#define hwa_stitch    CSL_APP_HWA_DMA0_RAM_BANK2_BASE
#define hwa_cfar    CSL_APP_HWA_DMA0_RAM_BANK3_BASE

#define MMWDEMO_CALIB_STORE_MAGIC            (0x7CB28DF9U)
/* Warning for src/dst from HWA MEM bank */
#define STR(X) #X
#define DEFER(M,...) M(__VA_ARGS__)
#define CUSTOM_WARNING(X) _Pragma(STR(GCC warning(X " at line " DEFER(STR,__LINE__))))
#define abs(x) ((x)<0 ? -(x) : (x))



typedef struct MmwDemo_ProcTiming_t
{
    uint64_t rampTimeUs;
    uint64_t reConfigUs;
    uint64_t edmaUs;
    uint64_t hwaUs;
    uint64_t findMaxUs;
    uint64_t rangeUs;
    uint64_t cloudUs;
    uint64_t txUs;
    uint64_t winUs;
    uint64_t chirpUs;
    uint64_t interFrameUs;  /* processing excluding transmit */
    uint64_t totalUs;       /* processing + transmit */
} MmwDemo_ProcTiming;

volatile MmwDemo_ProcTiming gProcTiming = {0};

typedef union {
  float f;
  uint32_t u;
}distance4bytes;
distance4bytes distance_m;

/*
 * ISR Callback
 */
static void HWAFFT_doneCallback(void *arg);
static void EDMA_regionIsrFxn(Edma_IntrHandle intrHandle, void *args);

/**************************************************************************
 *************************** Global Variables *****************************
 **************************************************************************/

/* Task Stack variables.*/
uint8_t gMmwCtrlTskStack[APP_CTRL_TASK_STACK_SIZE] __attribute__((aligned(32)));
HwiP_Object gHwiChirpAvailableHwiObject;
HwiP_Object gHwirawADCChirpAvailableHwiObject;
HwiP_Object gHwiFrameStartHwiObject;
volatile uint32_t gChirpAvailCnt = 0;
volatile uint32_t frameCntIsr = 0;
volatile uint32_t chirpCntIsr = 0;
volatile uint32_t frameCounter = 0;

int32_t numRangeBins = 0;

/* Global Variable: This is the handle to the mmWave module */
MMWave_Handle     gMMWaveHandle;
HWA_Handle        gHwaHandle;
SemaphoreP_Object gHwaDoneSem;
SemaphoreP_Object frameDoneSem;
SemaphoreP_Object chirpDoneSem;
SemaphoreP_Object gEdmaTestDoneSem;
HWA_CommonConfig  commonCfg;
MmwDemo_calibData gFactoryCalibDataStorage __attribute__((aligned(8))) = {0};

uartCliCfg cliCfg;
//I2C_Handle i2cHandle;

uint32_t numPeaks = 0;

uint32_t peak1DMag[MAX_NUM_PEAKS] = {0};
int16_t peak1DLoc[MAX_NUM_PEAKS] = {-1};
float peak1DDistance[MAX_NUM_PEAKS] = {0};
float peaksSnr[MAX_NUM_PEAKS] = {0};
float peaksNoise[MAX_NUM_PEAKS] = {0};

float rangeResolution = 0;

uint8_t rangeProfile[BUFF_SIZE] = {0};

volatile int16_t refIndex = -1;

Range_Sensing_Output uartTlv;

MmwDemo_output_message_stats statsOutput;

volatile unsigned long long demoStartTime = 0;
volatile unsigned long long demoEndTime = 0;
double demoTimeus,frmPrdus;
volatile unsigned long long slpTimeus;

static uint32_t gGpioBase;
static uint32_t gLedPin;


uint64_t chirp_s;
uint16_t chirp_t;


uint32_t            baseAddr, regionId;
int32_t             status = SystemP_SUCCESS;
uint32_t            loopCnt = 0;
uint32_t            dstBuffPtr;
int16_t             *srcBuffPtr;
EDMACCPaRAMEntry   edmaParam;
Edma_IntrObject     intrObj;
uint32_t            dmaCh, tcc, param;
uint8_t     isSetupedma = 0;


/**************************************************************************
 ************************** Extern Definitions ****************************
 **************************************************************************/
extern void Mmwave_ctrlTask(void* args);
extern void Mmwave_populateDefaultChirpControlCfg (MMWave_CtrlCfg* ptrCtrlCfg);
extern void Mmwave_populateDefaultCalibrationCfg (MMWave_CalibrationCfg* ptrCalibrationCfg);
extern void Mmwave_populateDefaultOpenCfg (MMWave_OpenCfg* ptrOpenCfg);


void UserLed_init(void)
{
    gGpioBase = (uint32_t)AddrTranslateP_getLocalAddr(CSL_APP_GIO_U_BASE);
    gLedPin   = CONFIG_GPIO0_PIN; /* make sure SysConfig maps this to GPIO_5 */

    GPIO_setDirMode(gGpioBase, gLedPin, CONFIG_GPIO0_DIR);
}

static inline void UserLed_on(void)  { GPIO_pinWriteHigh(gGpioBase, gLedPin); }
static inline void UserLed_off(void) { GPIO_pinWriteLow (gGpioBase, gLedPin); }



static void mmwDemoFrameStartISR(void *arg)
{
   SemaphoreP_post(&frameDoneSem);
   frameCntIsr += 1;
}
static void ripple_chirpAvailInterrupCallBackFunc(uintptr_t arg)
{
    SemaphoreP_post(&chirpDoneSem);
    chirpCntIsr += 1;
}


void setupEdma0(){
      baseAddr = EDMA_getBaseAddr(gEdmaHandle[0]);
      DebugP_assert(baseAddr != 0);

      regionId = EDMA_getRegionId(gEdmaHandle[0]);
      DebugP_assert(regionId < SOC_EDMA_NUM_REGIONS);

      dmaCh = EDMA_RESOURCE_ALLOC_ANY;
      status = EDMA_allocDmaChannel(gEdmaHandle[0], &dmaCh);
      DebugP_assert(status == SystemP_SUCCESS);

      tcc = EDMA_RESOURCE_ALLOC_ANY;
      status = EDMA_allocTcc(gEdmaHandle[0], &tcc);
      DebugP_assert(status == SystemP_SUCCESS);

      param = EDMA_RESOURCE_ALLOC_ANY;
      status = EDMA_allocParam(gEdmaHandle[0], &param);
      DebugP_assert(status == SystemP_SUCCESS);


      srcBuffPtr = (int16_t *)(0x55060000);
      dstBuffPtr = hwa_adc;

}
void setupEdma1(void){
      EDMACCPaRAMEntry_init(&edmaParam);
      edmaParam.srcAddr       = (uint32_t) (srcBuffPtr);
      edmaParam.destAddr      = (uint32_t) (dstBuffPtr);
      edmaParam.aCnt          = (uint16_t) (cliCfg.chirpComnCfg.h_NumOfAdcSamples * sizeof(int16_t));
      edmaParam.bCnt          = (uint16_t) 1;
      edmaParam.cCnt          = (uint16_t) 1;
      edmaParam.srcBIdx       = (int16_t) 0;
      edmaParam.destBIdx      = (int16_t) 0;
      edmaParam.linkAddr      = (0xFFFFU);
      edmaParam.opt          =  (EDMA_OPT_TCINTEN_MASK | EDMA_OPT_ITCINTEN_MASK |
              ((((uint32_t)tcc) << EDMA_OPT_TCC_SHIFT) & EDMA_OPT_TCC_MASK));

}

void setupEdma2(){
    intrObj.tccNum = tcc;
    intrObj.cbFxn  = &EDMA_regionIsrFxn;
    intrObj.appData = (void *) &gEdmaTestDoneSem;
}

void edma_interrupt_transfer(void)
{
    if(isSetupedma == 0){
        setupEdma0();
    }
      /* Request channel */
      EDMAConfigureChannelRegion(baseAddr, regionId, EDMA_CHANNEL_TYPE_DMA,
           dmaCh, tcc, param, 0);
      /* Program Param Set */
      if(isSetupedma == 0){

          setupEdma1();
      }
      EDMASetPaRAM(baseAddr, param, &edmaParam);
      status = SemaphoreP_constructBinary(&gEdmaTestDoneSem, 0);
      DebugP_assert(SystemP_SUCCESS == status);
      /* Register interrupt */
      if(isSetupedma == 0){
          setupEdma2();
          isSetupedma = 1;
      }
      status = EDMA_registerIntr(gEdmaHandle[0], &intrObj);
      DebugP_assert(status == SystemP_SUCCESS);

      /*
       * Transfer is done in A sync mode
       * Number of triggers required are B_COUNT * C_COUNT
       */
      for(loopCnt = 0; loopCnt < (1 * 1); loopCnt++)
      {
          EDMAEnableTransferRegion(
              baseAddr, regionId, dmaCh, EDMA_TRIG_MODE_MANUAL);
          SemaphoreP_pend(&gEdmaTestDoneSem, SystemP_WAIT_FOREVER);
      }

      status = EDMA_unregisterIntr(gEdmaHandle[0], &intrObj);
      SemaphoreP_destruct(&gEdmaTestDoneSem);
      DebugP_assert(status == SystemP_SUCCESS);

      /* Free channel */
      EDMAFreeChannelRegion(baseAddr, regionId, EDMA_CHANNEL_TYPE_DMA,
          dmaCh, EDMA_TRIG_MODE_MANUAL, tcc,0);
      status = EDMA_freeDmaChannel(gEdmaHandle[0], &dmaCh);
      DebugP_assert(status == SystemP_SUCCESS);
      status = EDMA_freeTcc(gEdmaHandle[0], &tcc);
      DebugP_assert(status == SystemP_SUCCESS);
      status = EDMA_freeParam(gEdmaHandle[0], &param);
      DebugP_assert(status == SystemP_SUCCESS);

      return;
}

int32_t mmwDemo_registerFrameStartInterrupt(void)
{
    int32_t           retVal = 0;
    int32_t           status = SystemP_SUCCESS;
    HwiP_Params       hwiPrms;

    /* Register interrupt */
    HwiP_Params_init(&hwiPrms);
    hwiPrms.intNum      = 16 + CSL_APPSS_INTR_FECSS_FRAMETIMER_FRAME_START;
    hwiPrms.callback    = mmwDemoFrameStartISR;
    hwiPrms.args        = NULL;
    status              = HwiP_construct(&gHwiFrameStartHwiObject, &hwiPrms);

    if(SystemP_SUCCESS != status)
    {
        retVal = SystemP_FAILURE;
    }
    else
    {
        HwiP_enableInt((uint32_t)CSL_APPSS_INTR_FECSS_FRAMETIMER_FRAME_START);
    }

    return retVal;
}


int32_t ripple_registerChirpAvailInterrupt(void)
{
    int32_t           retVal = 0;
    int32_t           status = SystemP_SUCCESS;
    HwiP_Params       hwiPrms;
    /* Register interrupt */
    HwiP_Params_init(&hwiPrms);
    hwiPrms.intNum      = 16 + CSL_APPSS_INTR_MUXED_FECSS_CHIRP_AVAIL_IRQ_AND_ADC_VALID_START_AND_SYNC_IN;
    hwiPrms.callback    = (void*)ripple_chirpAvailInterrupCallBackFunc;
    hwiPrms.args        = NULL;
    status              = HwiP_construct(&gHwirawADCChirpAvailableHwiObject, &hwiPrms);

    if(SystemP_SUCCESS != status)
    {
        retVal = SystemP_FAILURE;
    }
    else
    {
        HwiP_enableInt((uint32_t)CSL_APPSS_INTR_MUXED_FECSS_CHIRP_AVAIL_IRQ_AND_ADC_VALID_START_AND_SYNC_IN);
    }

    return retVal;
}



static uint32_t gHwaWinQ17[FFT_SIZE/2] __attribute__((aligned(4))); /* enough for max N */

/* HWA window RAM usually expects Q17 (18-bit signed) stored in 32-bit words */
static void buildHannWindowQ17(uint32_t *w, uint32_t N, uint32_t *outCount)
{
    uint64_t win_start = ClockP_getTimeUsec();
    const float PI = 3.14159265358979323846f;
    uint32_t half = N/2U; /* symmetric window uses N/2 coeffs */

    for (uint32_t i = 0; i < half; i++)
    {
        float wf = 0.5f - 0.5f * cosf(2.0f * PI * (float)i / (float)(N - 1U));
        int32_t q17 = (int32_t)lroundf(wf * (float)(1U << 17));  /* Q17 */

        /* store in 32-bit; lower bits used by HWA */
        w[i] = (uint32_t)q17;
    }
    *outCount = half;

    gProcTiming.winUs = ClockP_getTimeUsec() - win_start;
}



static inline uint8_t log2_pow2_u32(uint32_t x)
{
    uint8_t n = 0U;
    while (x > 1U) { x >>= 1U; n++; }
    return n;
}


#define HWA_INTERF_THRESH_16   (30000U)              /* 0..32767, tune */

#define HWA_INTERF_THRESH_24   ((uint32_t)0xFFFFFF)
#define HWA_CFAR_THRESH     10000//0x1FFF


void Mmwave_HwaInitConfig_FFT1D_CFAR(void)
{
    HWA_ParamConfig  fft;
    HWA_CommonConfig commonCfg;
    HWA_ParamConfig cfar;
    int32_t status = SystemP_SUCCESS;

    const uint32_t N = (uint32_t)cliCfg.chirpComnCfg.h_NumOfAdcSamples; /* e.g. 128 */

    /* Open HWA (do this ONCE at init, not every frame) */
    gHwaHandle = HWA_open(0, NULL, &status);
    DebugP_assert(gHwaHandle != NULL);

    /* Window RAM (do this ONCE) */
    {
        uint32_t winCount = 0U;
        buildHannWindowQ17(gHwaWinQ17, N, &winCount);

        status = HWA_configRam(gHwaHandle,
                               HWA_RAM_TYPE_WINDOW_RAM,
                               (uint8_t*)gHwaWinQ17,
                               winCount * sizeof(uint32_t),
                               0U /* startIdx/offset */);
        DebugP_assert(status == SystemP_SUCCESS);
    }

    /* ---------------- ParamSet 0 : RANGE FFT ---------------- */
    memset(&fft, 0, sizeof(fft));

    /* IMPORTANT (M4F): use M4CONTROL if you want to trigger from M4 via HWA_setSoftwareTrigger() */
    fft.triggerMode                 = HWA_TRIG_MODE_IMMEDIATE;
    fft.accelMode                   = HWA_ACCELMODE_FFT;

    fft.source.srcAddr              = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(hwa_adc);
    fft.source.srcSign              = HWA_SAMPLES_SIGNED;
    fft.source.srcWidth             = HWA_SAMPLES_WIDTH_16BIT;
    fft.source.srcRealComplex       = HWA_SAMPLES_FORMAT_REAL;
    fft.source.srcConjugate         = HWA_FEATURE_BIT_DISABLE;
    fft.source.bpmEnable            = HWA_FEATURE_BIT_DISABLE;
    fft.source.srcScale             = 0x8U;
    fft.source.srcAcnt              = (uint16_t)(N - 1U);
    fft.source.srcAIdx              = (uint16_t)sizeof(int16_t);
    fft.source.srcBcnt              = 0U;
    fft.source.srcBIdx              = 0U;

    fft.dest.dstAddr                = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(hwa_stitch);
    fft.dest.dstSkipInit            = 0U;
    fft.dest.dstRealComplex         = HWA_SAMPLES_FORMAT_REAL;     /* COMPLEX16 bins */
    fft.dest.dstWidth               = HWA_SAMPLES_WIDTH_16BIT;
    fft.dest.dstSign                = HWA_SAMPLES_UNSIGNED;
    fft.dest.dstScale               = 8U;
    fft.dest.dstConjugate           = HWA_FEATURE_BIT_DISABLE;
    fft.dest.dstAcnt                = (uint16_t)(N - 1U);
    fft.dest.dstAIdx                = (uint16_t)(2U * sizeof(int16_t)); /* 8 bytes/bin */
    fft.dest.dstBIdx                = 0U;

    fft.accelModeArgs.fftMode.fftEn            = HWA_FEATURE_BIT_ENABLE;
    fft.accelModeArgs.fftMode.fftSize          = mathUtils_ceilLog2(N);
    fft.accelModeArgs.fftMode.butterflyScaling = 0U;
    fft.accelModeArgs.fftMode.windowEn         = HWA_FEATURE_BIT_ENABLE;
    fft.accelModeArgs.fftMode.windowStart      = 0U;
    fft.accelModeArgs.fftMode.winSymm          = HWA_FFT_WINDOW_SYMMETRIC;

    fft.accelModeArgs.fftMode.magLogEn         = HWA_FFT_MODE_MAGNITUDE_LOG2_ENABLED;
    fft.accelModeArgs.fftMode.fftOutMode       = HWA_FFT_MODE_OUTPUT_DEFAULT;
    fft.accelModeArgs.fftMode.interfZeroOutEn  = HWA_FEATURE_BIT_DISABLE;
    fft.complexMultiply.mode                   = HWA_COMPLEX_MULTIPLY_MODE_DISABLE;

    status = HWA_configParamSet(gHwaHandle, 0U, &fft, NULL);
    DebugP_assert(status == SystemP_SUCCESS);

    /* ---- choose positive bins for REAL ADC ---- */
    const uint32_t numBinsPos = (N / 2U);     /* typical for REAL ADC */
    /* ---------------- ParamSet 2 : CFAR on Range Profile (log-magnitude REAL) ---------------- */
    memset(&cfar, 0, sizeof(cfar));

    cfar.triggerMode = HWA_TRIG_MODE_IMMEDIATE;
    cfar.accelMode   = HWA_ACCELMODE_CFAR;

    cfar.source.srcAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(hwa_stitch);
    cfar.source.srcWidth       = HWA_SAMPLES_WIDTH_16BIT;
    cfar.source.srcSign        = HWA_SAMPLES_UNSIGNED;          /* log-mag is unsigned */
    cfar.source.srcRealComplex = HWA_SAMPLES_FORMAT_REAL;
    cfar.source.srcConjugate   = HWA_FEATURE_BIT_DISABLE;
    cfar.source.srcScale       = 0U;
    cfar.source.srcAcnt        = numBinsPos - 1;//(uint16_t)((cfarBins > 0U) ? (cfarBins - 1U) : 0U);
    cfar.source.srcAIdx        = 2 * (uint16_t)sizeof(uint16_t);
    cfar.source.srcBcnt        = 0U;
    cfar.source.srcBIdx        = 0U;

    /* Peak list output: COMPLEX32 (I=peakIdx/iter pack, Q=CUT/noise) => 8 bytes per peak */
    cfar.dest.dstAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(hwa_cfar);
    cfar.dest.dstSkipInit    = 0U;
    cfar.dest.dstRealComplex = HWA_SAMPLES_FORMAT_COMPLEX;
    cfar.dest.dstWidth       = HWA_SAMPLES_WIDTH_32BIT;
    cfar.dest.dstSign        = HWA_SAMPLES_SIGNED;
    cfar.dest.dstScale       = 8U;
    cfar.dest.dstConjugate   = HWA_FEATURE_BIT_DISABLE;

    {
        uint32_t maxPeaks = MAX_NUM_PEAKS;//(uint32_t)cliCfg.rangeSensingCfg.numPeaks;
//        if (maxPeaks == 0U) maxPeaks = 1U;
        cfar.dest.dstAcnt  = (uint16_t)(maxPeaks - 1U);
        cfar.dest.dstAIdx  = (uint16_t)(2U * sizeof(int32_t));  /* 8 bytes/peak */
        cfar.dest.dstBIdx  = 3U; //care mode 3
    }

    /* CFAR parameters (tune these) */
    {
        uint8_t train = 8U;
        uint8_t guard = 4U;
        uint8_t N_gr = 2*train;
        uint8_t k  = (N_gr > guard) ? (N_gr - guard) : 1;
        cfar.accelModeArgs.cfarMode.numNoiseSamplesLeft  = train;
        cfar.accelModeArgs.cfarMode.numNoiseSamplesRight = train;
        cfar.accelModeArgs.cfarMode.numGuardCells        = guard;

        cfar.accelModeArgs.cfarMode.nAvgMode     = HWA_NOISE_AVG_MODE_CFAR_OS;  /* or CFAR_CA */
        cfar.accelModeArgs.cfarMode.cfarOsKvalue = k;

        cfar.accelModeArgs.cfarMode.operMode    = HWA_CFAR_OPER_MODE_LOG_INPUT_REAL;
        cfar.accelModeArgs.cfarMode.outputMode  = HWA_CFAR_OUTPUT_MODE_I_PEAK_IDX_Q_CUT;

        cfar.accelModeArgs.cfarMode.peakGroupEn  = 1;
        cfar.accelModeArgs.cfarMode.cyclicModeEn = 0;

    }
        status = HWA_configParamSet(gHwaHandle, 1U, &cfar, NULL);
        DebugP_assert(status == SystemP_SUCCESS);

    /* ---------------- Common config: run Param0..Param1 once ---------------- */
    memset(&commonCfg, 0, sizeof(commonCfg));
    commonCfg.configMask =
          HWA_COMMONCONFIG_MASK_PARAMSTARTIDX
        | HWA_COMMONCONFIG_MASK_PARAMSTOPIDX
        | HWA_COMMONCONFIG_MASK_NUMLOOPS
        | HWA_COMMONCONFIG_MASK_FFT1DENABLE
        | HWA_COMMONCONFIG_MASK_CFARTHRESHOLDSCALE;

    commonCfg.paramStartIdx = 0U;
    commonCfg.paramStopIdx  = 1U;
    commonCfg.numLoops      = 1U;

    commonCfg.fftConfig.fft1DEnable           = HWA_FEATURE_BIT_ENABLE;
    commonCfg.fftConfig.interferenceThreshold = HWA_INTERF_THRESH_24;
    commonCfg.cfarConfig.cfarThresholdScale   = HWA_CFAR_THRESH;

    status = HWA_configCommon(gHwaHandle, &commonCfg);
    DebugP_assert(status == SystemP_SUCCESS);

    /* Done interrupt (construct ONCE) */
    status = SemaphoreP_constructBinary(&gHwaDoneSem, 0);
    DebugP_assert(status == SystemP_SUCCESS);

    status = HWA_enableDoneInterrupt(gHwaHandle, HWAFFT_doneCallback, &gHwaDoneSem);
    DebugP_assert(status == SystemP_SUCCESS);

    status = HWA_enable(gHwaHandle, 1U);
    DebugP_assert(status == SystemP_SUCCESS);
}


void Hwa_CommonReConfig(void)
{
    int32_t  status = SystemP_SUCCESS;
    status += HWA_enable(gHwaHandle, 0U);
    status = SemaphoreP_constructBinary(&gHwaDoneSem, 0);
    status = HWA_enableDoneInterrupt(gHwaHandle, HWAFFT_doneCallback, &gHwaDoneSem);
    status += HWA_enable(gHwaHandle, 1U);
}


uint32_t detCnt;
uint8_t maxDistance;
uint32_t maxMag;
uint8_t peakCnt = 4;
/* -------- How to RUN and GET PEAK DATA -------- */
void Mmwave_HwaRunAndGetPeaks(void)
{

//    HWA_readCFARPeakCountReg(gHwaHandle, (uint8_t*)&peakCnt, sizeof(peakCnt)); /* :contentReference[oaicite:3]{index=3} */
    maxMag  =0;
    int32_t *cfarres = (int32_t *)hwa_cfar;
    numPeaks = MAX_NUM_PEAKS;
    if (peakCnt > MAX_NUM_PEAKS) peakCnt = MAX_NUM_PEAKS;

    for (uint8_t i = 0; i < peakCnt; i++)
    {
        peak1DMag[i] = cfarres[2U*i + 0U]; /* I32 */
        peak1DLoc[i]     = cfarres[2U*i + 1U]; /* Q32 */

        if(maxMag<peak1DMag[i] && peak1DLoc[i] > 2) {
            maxDistance = peak1DLoc[i];
            maxMag = peak1DMag[i];
        }
        distance_m.f = (float)maxDistance * rangeResolution * 2;
        peak1DDistance[i] = peak1DLoc[i] * rangeResolution * 2;
    }
}

//int16_t realADC[BUFF_SIZE];
//int32_t realCFAR[BUFF_SIZE], imagCFAR[BUFF_SIZE];
int16_t realFFT[BUFF_SIZE];


void findLocalMaxima(void)
{
//    volatile int16_t *adcPtr = (volatile int16_t *)hwa_adc;
    volatile int16_t *stichPtr = (volatile int16_t *)hwa_stitch;  /* [Re0,Im0, Re1,Im1, ...] */
//    volatile int32_t *cfarPtr = (volatile int32_t *)hwa_cfar;  /* [Re0,Im0, Re1,Im1, ...] */


    for (uint32_t i = 0; i < BUFF_SIZE/*FFT_SIZE*/; i++)
    {
//        realADC[i]  = adcPtr[i];
        realFFT[i] = stichPtr[i];
//        realCFAR[i] = cfarPtr[2*i ];
//        imagCFAR[i] = cfarPtr[2U*i + 1];
        rangeProfile[i] = (uint8_t)fabs(sqrt(realFFT[i] * realFFT[i]));
    }
}



void mmw_UartWrite (UART_Handle handle,
                    uint8_t *payload,
                    uint32_t payloadLength)
{
    UART_Transaction trans;

    UART_Transaction_init(&trans);

    trans.buf   = payload;
    trans.count = payloadLength;

    UART_write(handle, &trans);
}



void transmitOutput(void)
{
    UART_Handle uartHandle = gUartHandle[0];
    MmwDemo_output_message_header header;
    uint32_t tlvIdx = 0;
    uint32_t packetLen;

    MmwDemo_output_message_tl tl[10 + 320 - 300 -1];
    tlvIdx = 0;
   /* Clear message header */
    memset((void *)&header, 0, sizeof(MmwDemo_output_message_header));
   /* Header: */
    header.platform =  0xA6432;
    header.magicWord[0] = 0x0102;
    header.magicWord[1] = 0x0304;
    header.magicWord[2] = 0x0506;
    header.magicWord[3] = 0x0708;

    header.numDetectedObj = 1;
    header.version = MMWAVE_SDK_VERSION_BUILD |   //DEBUG_VERSION
            (MMWAVE_SDK_VERSION_BUGFIX << 8) |
            (MMWAVE_SDK_VERSION_MINOR << 16) |
            (MMWAVE_SDK_VERSION_MAJOR << 24);

    packetLen = sizeof(MmwDemo_output_message_header);
    tl[tlvIdx].type =  MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR;
    tl[tlvIdx].length = sizeof(uint8_t) * BUFF_SIZE;
    packetLen += sizeof(MmwDemo_output_message_tl) + tl[tlvIdx].length;
    tlvIdx++;

    //cfar
    tl[tlvIdx].type   = 10011;
    tl[tlvIdx].length = (uint32_t)(2 * sizeof(uint32_t) * (uint32_t)numPeaks);
    packetLen += (uint32_t)sizeof(MmwDemo_output_message_tl) + tl[tlvIdx].length;
    tlvIdx++;

    //adc
    tl[tlvIdx].type   = 10012;
    tl[tlvIdx].length = (uint32_t)(sizeof(int16_t) * (uint32_t)FFT_SIZE);
    packetLen += (uint32_t)sizeof(MmwDemo_output_message_tl) + tl[tlvIdx].length;
    tlvIdx++;
    //detected range

    tl[tlvIdx].type   = 113;
    tl[tlvIdx].length = (uint32_t)(sizeof(uint8_t));
    packetLen += (uint32_t)sizeof(MmwDemo_output_message_tl) + tl[tlvIdx].length;
    tlvIdx++;

    header.numTLVs = tlvIdx;
    header.totalPacketLen = MMWDEMO_OUTPUT_MSG_SEGMENT_LEN *
                    ((packetLen + (MMWDEMO_OUTPUT_MSG_SEGMENT_LEN-1))/MMWDEMO_OUTPUT_MSG_SEGMENT_LEN);
    header.timeCpuCycles =  0;
    header.frameNumber = frameCounter;
    header.subFrameNumber = -1;

    if(tlvIdx != 0)
    {
        mmw_UartWrite(uartHandle, (uint8_t*)&header, sizeof(MmwDemo_output_message_header));
        tlvIdx = 0;
    }

    mmw_UartWrite (uartHandle, (uint8_t*)&tl[tlvIdx], sizeof(MmwDemo_output_message_tl));
    uint16_t *rangePtr = (uint16_t *)(hwa_stitch);
    mmw_UartWrite (uartHandle, (uint8_t*)&rangeProfile, tl[tlvIdx].length);
//    mmw_UartWrite (uartHandle, (uint8_t*)&rangePtr, tl[tlvIdx].length);
    tlvIdx++;

    /*------cfar-----*/
    mmw_UartWrite(uartHandle, (uint8_t*)&tl[tlvIdx], (uint32_t)sizeof(MmwDemo_output_message_tl));
    uint32_t *cfarPtr = (uint32_t *)(hwa_cfar);
    mmw_UartWrite(uartHandle, (uint8_t*)cfarPtr, tl[tlvIdx].length);
    tlvIdx++;
    /*------adc-----*/
    mmw_UartWrite(uartHandle, (uint8_t*)&tl[tlvIdx], (uint32_t)sizeof(MmwDemo_output_message_tl));
    /* FIX: send buffer data, NOT &pointer */
    int16_t *adcPtr = (int16_t *)(hwa_adc);
    mmw_UartWrite(uartHandle, (uint8_t*)adcPtr, tl[tlvIdx].length);
    tlvIdx++;

    /*------detected range-----*/
    mmw_UartWrite(uartHandle, (uint8_t*)&tl[tlvIdx], (uint32_t)sizeof(MmwDemo_output_message_tl));
    uint8_t uDistance = (uint8_t)(distance_m.f*100);
//    mmw_UartWrite(uartHandle, (uint8_t*)&maxDistance, tl[tlvIdx].length);
    mmw_UartWrite(uartHandle, (uint8_t*)uDistance, tl[tlvIdx].length);
    tlvIdx++;
    tlvIdx = 0;

    UART_flushTxFifo(uartHandle);
    return;
}

static int32_t MmwDemo_calibSave(MmwDemo_calibData  *ptrCalibrationData)
{
    uint32_t                flashOffset;
    int32_t                 retVal = 0;

    /* Calculate the read size in bytes */
    flashOffset = cliCfg.factoryCalCfg.flashOffset;
    /* Flash calibration data */
    retVal = mmwDemo_flashWrite(flashOffset, (uint8_t *)ptrCalibrationData, sizeof(MmwDemo_calibData));
    if(retVal < 0)
    {
        /* Flash write failed */
        DebugP_logInfo("Error: MmwDemo failed flashing calibration data with error[%d].\n", retVal);
    }

    return retVal;
}

static int32_t MmwDemo_calibRestore(MmwDemo_calibData  *ptrCalibData)
{
    int32_t    retVal = 0;
    uint32_t   flashOffset;
    /* Get Flash Offset */
    flashOffset = cliCfg.factoryCalCfg.flashOffset;
    /* Read calibration data */
    if(mmwDemo_flashRead(flashOffset, (uint8_t *)ptrCalibData, sizeof(MmwDemo_calibData) )< 0)
    {
        /* Error: Failed to read from Flash */
        DebugP_logInfo("Error: MmwDemo failed when reading Factory calibration data from flash.\r\n");
        return -1;
    }
    /* Validate Calib data Magic number */
    if(ptrCalibData->magic != MMWDEMO_CALIB_STORE_MAGIC)
    {
        /* Header validation failed */
        DebugP_logInfo("Error: MmwDemo Factory calibration data header validation failed.\r\n");
        return -1;
    }

    return retVal;
}

MMWave_calibCfg  factoryCalCfg = {0U};
int32_t mmwDemo_factoryCal(void)
{
    uint16_t         calRfFreq = 0U;
   int32_t          retVal = SystemP_SUCCESS;
   int32_t          errCode;
   MMWave_ErrorLevel   errorLevel;
   int16_t          mmWaveErrorCode;
   int16_t          subsysErrorCode;
   factoryCalCfg.isFactoryCalEnabled = true;

   factoryCalCfg.fecRFFactoryCalCmd.h_CalCtrlBitMask = 0xCEU;
   factoryCalCfg.fecRFFactoryCalCmd.c_MiscCalCtrl = 0x0U;
   factoryCalCfg.fecRFFactoryCalCmd.c_CalRxGainSel = cliCfg.factoryCalCfg.rxGain;
   factoryCalCfg.fecRFFactoryCalCmd.c_CalTxBackOffSel[0] = cliCfg.factoryCalCfg.txBackoffSel;
   factoryCalCfg.fecRFFactoryCalCmd.c_CalTxBackOffSel[1] = cliCfg.factoryCalCfg.txBackoffSel;

   calRfFreq = ((cliCfg.chirpTimingCfg.w_ChirpRfFreqStart * 1000 * 256)/(300)) + \
                   ((((cliCfg.chirpTimingCfg.xh_ChirpRfFreqSlope * 256.0)/300) * (cliCfg.chirpComnCfg.h_ChirpRampEndTime)) / 2);

   factoryCalCfg.fecRFFactoryCalCmd.xh_CalRfSlope = 0x4Du;
   factoryCalCfg.fecRFFactoryCalCmd.h_CalRfFreq = calRfFreq;
   factoryCalCfg.fecRFFactoryCalCmd.c_TxPwrCalTxEnaMask[0] = 0x1;
   factoryCalCfg.fecRFFactoryCalCmd.c_TxPwrCalTxEnaMask[1] = 0x1;
   factoryCalCfg.ptrAteCalibration = NULL;
   factoryCalCfg.isATECalibEfused  = true;

   if(cliCfg.factoryCalCfg.restoreEnable == 1U)
   {
       if(MmwDemo_calibRestore(&gFactoryCalibDataStorage) < 0)
       {
           DebugP_logInfo("Error: MmwDemo failed restoring Factory Calibration data from flash.\r\n");
       }
       factoryCalCfg.ptrFactoryCalibData = &gFactoryCalibDataStorage.calibData;
       factoryCalCfg.isFactoryCalEnabled = false;
   }

   retVal = MMWave_factoryCalibConfig(gMMWaveHandle, &factoryCalCfg, &errCode);

   if(retVal != SystemP_SUCCESS){
       MMWave_decodeError (errCode, &errorLevel, &mmWaveErrorCode, &subsysErrorCode);

      /* Error: Unable to initialize the mmWave control module */
//      ("Error: mmWave Control Initialization failed [Error code %d] [errorLevel %d] [mmWaveErrorCode %d] [subsysErrorCode %d]\n", errCode, errorLevel, mmWaveErrorCode, subsysErrorCode);
      if (mmWaveErrorCode == MMWAVE_ERFSBOOTCAL)
      {
          DebugP_logInfo("Error: Factory Calibration failure\n");
      }
      else
      {
          DebugP_logInfo("Error: Invalid Factory calibration arguments\n");
      }
   }
   if(cliCfg.factoryCalCfg.saveEnable != 0)
   {
       gFactoryCalibDataStorage.magic = MMWDEMO_CALIB_STORE_MAGIC;

       retVal =  rl_fecssRfRxTxCalDataGet(M_DFP_DEVICE_INDEX_0, &gFactoryCalibDataStorage.calibData);

       if(retVal != M_DFP_RET_CODE_OK)
       {
           DebugP_logInfo("MMW demo failed rl_fecssRfFactoryCalDataGet");
           retVal = SystemP_FAILURE;
       }

       retVal = MmwDemo_calibSave(&gFactoryCalibDataStorage);
       if(retVal < 0){
           DebugP_logInfo("Failed Calibration Save");
       }


   }
   return retVal;
}

void mmwDemo_freeDmaChannels(EDMA_Handle edmaHandle)
{
    uint32_t   index;
    uint32_t  dmaCh, tcc, pram, shadow;
    for(index = 0; index < 64; index++)
    {
        dmaCh = index;
        tcc = index;
        pram = index;
        shadow = index;
        DPEDMA_freeEDMAChannel(edmaHandle, &dmaCh, &tcc, &pram, &shadow);
    }
    for(index = 0; index < FFT_SIZE; index++)
    {
        shadow = index;
        DebugP_assert(EDMA_freeParam(edmaHandle, &shadow) == SystemP_SUCCESS);
    }
    return;
}

uint32_t test_mmwave_test, cnt_mmwave_test;
void Mmwave_Test(void)
{
    MMWave_InitCfg        initCfg;
    MMWave_CtrlCfg        ctrlCfg;
    MMWave_OpenCfg        openCfg;
    MMWave_StrtCfg        strtCfg;
    int32_t               errCode;
    MMWave_CalibrationCfg calibrationCfg;
    int32_t               retVal;
    MMWave_ErrorLevel     errorLevel;
    int16_t               mmWaveErrorCode;
    int16_t               subsysErrorCode;
    int32_t               status;
    TaskP_Params          gMmwCtrlTaskParams; /* this need not be global variable */
    TaskP_Object          gMmwCtrlTask;
    uint64_t              tLoopStart, t0, t1, tTxStart, tLoopEnd; /* timing */
    ClockP_init();
    /* Initialize the configuration: */
    memset((void *)&initCfg, 0, sizeof(MMWave_InitCfg));
    cnt_mmwave_test++;
    /* Initialize and setup the mmWave Control module */
    gMMWaveHandle = MMWave_init(&initCfg, &errCode);
    if (gMMWaveHandle == NULL)
    {
        /* Error: Unable to initialize the mmWave control module */
        MMWave_decodeError(errCode, &errorLevel, &mmWaveErrorCode, &subsysErrorCode);

        /* Debug Message: */
        DebugP_logError("Error Level: %s mmWave: %d Subsys: %d\n",
                        (errorLevel == MMWave_ErrorLevel_ERROR) ? "Error" : "Warning",
                        mmWaveErrorCode,
                        subsysErrorCode);
        return;
    }
    cnt_mmwave_test++;
    DebugP_logInfo("MMWave MSS Initialization\n");

    retVal = mmwDemo_flashInit();
    if (retVal < 0)
    {
        DebugP_logInfo("Error: Flash Initialization Failed!\r\n");
        return;
    }
    cnt_mmwave_test++;
    /* Configuring Number of Tx Antennas as 2 and Rx Antennas as 3 */
    initCfg.fecRFPwrCfgCmd.h_RxChCtrlBitMask = 0x1U;
    initCfg.fecRFPwrCfgCmd.h_TxChCtrlBitMask = 0x1U;
    initCfg.fecRFPwrCfgCmd.c_MiscCtrl        = 1U << M_RL_RF_MISC_CTRL_RDIF_CLK;

    /* Configure the FECSS RF block power ON/OFF */
    retVal = rl_fecssRfPwrOnOff(M_DFP_DEVICE_INDEX_0, &initCfg.fecRFPwrCfgCmd);
    if (retVal != M_DFP_RET_CODE_OK)
    {
        return;
    }
    cnt_mmwave_test++;
    retVal = mmwDemo_factoryCal();
    if (retVal != SystemP_SUCCESS)
    {
        DebugP_logInfo("SystemP_FAILURE");
        return;
    }

    cnt_mmwave_test++;
    TaskP_Params_init(&gMmwCtrlTaskParams);
    gMmwCtrlTaskParams.name      = "MMWAVE CTRL TASK";
    gMmwCtrlTaskParams.stackSize = APP_CTRL_TASK_STACK_SIZE;
    gMmwCtrlTaskParams.stack     = gMmwCtrlTskStack;
    gMmwCtrlTaskParams.priority  = APP_CTRL_TASK_PRI;
    gMmwCtrlTaskParams.args      = NULL;
    gMmwCtrlTaskParams.taskMain  = Mmwave_ctrlTask;

    status = TaskP_construct(&gMmwCtrlTask, &gMmwCtrlTaskParams);
    DebugP_assert(status == SystemP_SUCCESS);
    cnt_mmwave_test++;
    Mmwave_populateDefaultOpenCfg(&openCfg);
    Mmwave_populateDefaultChirpControlCfg(&ctrlCfg);
    cnt_mmwave_test++;
    if (MMWave_open(gMMWaveHandle, &openCfg, &errCode) < 0)
    {
        DebugP_logError("Error: mmWave open failed [Error code %d]\n", errCode);
        return;
    }
    cnt_mmwave_test++;
    if (MMWave_config(gMMWaveHandle, &ctrlCfg, &errCode) < 0)
    {
        DebugP_logError("Error: mmWave configuration failed [Error code %d]\n", errCode);
        return;
    }
    cnt_mmwave_test++;
    /* Populate the calibration configuration: */
    memset((void *)&calibrationCfg, 0, sizeof(MMWave_CalibrationCfg));
    Mmwave_populateDefaultCalibrationCfg(&calibrationCfg);
    cnt_mmwave_test++;
    // Configuring the Start Parameter
    strtCfg.frameTrigMode     = M_RL_SENS_FRAME_SW_TRIG; // SW trigger
    strtCfg.chirpStartSigLbEn = M_RL_SENS_CT_START_SIG_LB_DIS; // Disable LoopBack
    strtCfg.frameLivMonEn     = 1; // Disable all Live Monitors
    strtCfg.frameTrigTimerVal = 0;

    if (MMWave_start(gMMWaveHandle, &calibrationCfg, &strtCfg, &errCode) < 0)
    {
        DebugP_logError("Error: mmWave start failed [Error code %d]\n", errCode);
        return;
    }
    cnt_mmwave_test++;
    UserLed_init();
    uint64_t rangeStart;

    while (1)
    {

        cnt_mmwave_test++;
//#define MEASURE_TIME_CLK
//#define FULL_TIME_MEAS
#ifdef MEASURE_TIME_CLK
        #ifdef FULL_TIME_MEAS
            uint64_t chirpStart = ClockP_getTimeUsec();
        #endif
#else
        UserLed_on();
#endif
        UserLed_on();
        /*===================> broke line <=============================*/
        int32_t pending=0;
        SemaphoreP_pend(&chirpDoneSem, SystemP_WAIT_FOREVER);//SystemP_WAIT_FOREVER);
//        pending = SemaphoreP_pend(&chirpDoneSem, 1000U);
        if (pending != SystemP_SUCCESS)
        {
            DebugP_logError("Timeout waiting for chirpDoneSem. chirpCntIsr=%lu frameCntIsr=%lu frameCounter=%lu\r\n",
                            chirpCntIsr, frameCntIsr, frameCounter);

            /* Optional: continue, break, or retry */
//            continue;
        }

//        UserLed_on();
#ifdef MEASURE_TIME_CLK
#ifdef FULL_TIME_MEAS
//        gProcTiming.chirpUs = ClockP_getTimeUsec() - chirpStart;
//        uint64_t edma_start = ClockP_getTimeUsec();
#endif
#else
        UserLed_off();
#endif
        UserLed_off();
        frameCounter += 1;
        edma_interrupt_transfer();

#ifdef MEASURE_TIME_CLK
#ifdef FULL_TIME_MEAS
//        gProcTiming.edmaUs = ClockP_getTimeUsec() - edma_start;
//        uint64_t hwa_start = ClockP_getTimeUsec();
#endif
#else
//        UserLed_off();
        UserLed_on();
#endif
        UserLed_on();
        status += HWA_setSoftwareTrigger(gHwaHandle);
        SemaphoreP_pend(&gHwaDoneSem, SystemP_WAIT_FOREVER);

#ifdef MEASURE_TIME_CLK
#ifdef FULL_TIME_MEAS
//        gProcTiming.hwaUs = ClockP_getTimeUsec() - hwa_start;
#endif
#else
        UserLed_off();
//        UserLed_on();
#endif
#ifdef MEASURE_TIME_CLK
#ifdef FULL_TIME_MEAS
//        uint64_t det_start = ClockP_getTimeUsec();
#endif
#else

#endif
        UserLed_off();
        Mmwave_HwaRunAndGetPeaks();

#ifdef MEASURE_TIME_CLK
        gProcTiming.rangeUs = ClockP_getTimeUsec() - rangeStart;
#ifdef FULL_TIME_MEAS
//        gProcTiming.cloudUs = ClockP_getTimeUsec() - det_start;

#endif
        uint64_t findMaxStart = ClockP_getTimeUsec();
#else
//        UserLed_off();
        UserLed_on();
#endif
        UserLed_on();
        findLocalMaxima();

#ifdef MEASURE_TIME_CLK
        gProcTiming.findMaxUs = ClockP_getTimeUsec() - findMaxStart;
        uint64_t det_transmit = ClockP_getTimeUsec();
#else
        UserLed_off();
//        UserLed_on();
#endif
        UserLed_off();
        transmitOutput();

#ifdef MEASURE_TIME_CLK
        gProcTiming.txUs = ClockP_getTimeUsec() - det_transmit;
        uint64_t ReConfigStart = ClockP_getTimeUsec();
        rangeStart = ClockP_getTimeUsec();

#else
//        UserLed_off();
        UserLed_on();
#endif
        UserLed_on();
        Hwa_CommonReConfig();
#ifdef MEASURE_TIME_CLK
#ifdef FULL_TIME_MEAS
//        gProcTiming.reConfigUs = ClockP_getTimeUsec() - ReConfigStart;
#endif
#else
        UserLed_off();
#endif

        UserLed_off();
    }
    status += HWA_enable(gHwaHandle, 0U);
    DebugP_assert(SystemP_SUCCESS == status);

    status += HWA_close(gHwaHandle);
    DebugP_assert(SystemP_SUCCESS == status);

    MMWave_stop(gMMWaveHandle, &errCode);
    MMWave_close (gMMWaveHandle, &errCode);
    MMWave_deinit(gMMWaveHandle, &errCode);
    UserLed_off();
    return;
}

uint8_t gIsDownChirp;
void CLI_task(void)
{
        cliCfg.channelCfg.h_RxChCtrlBitMask         = (0x001b);
        cliCfg.channelCfg.h_TxChCtrlBitMask         = (0x001b);
        cliCfg.channelCfg.c_MiscCtrl                = (0);
        cliCfg.chirpComnCfg.c_DigOutputSampRate     = (40);
        cliCfg.chirpComnCfg.c_DigOutputBitsSel      = (0);
        cliCfg.chirpComnCfg.c_DfeFirSel             = (0);
        cliCfg.chirpComnCfg.h_NumOfAdcSamples       = (FFT_SIZE);
        cliCfg.chirpComnCfg.c_ChirpTxMimoPatSel     = (0);      // 0 - TX BPM MIMO pattern disabled;    1 - TDMA_2TX pattern;  4 - BPM_2TX pattern
        cliCfg.chirpComnCfg.h_ChirpRampEndTime      = (float)(55.2);
        cliCfg.chirpComnCfg.c_ChirpRxHpfSel         = (1); // 0 - 175kHz; 1 - 350kHz; 2 - 700kHz; 3 - 1400kHz HPF corner frequency
        cliCfg.chirpTimingCfg.h_ChirpIdleTime       = (6);
        cliCfg.chirpTimingCfg.h_ChirpAdcStartTime   = (17);
        cliCfg.chirpTimingCfg.xh_ChirpTxStartTime   = (0);
        cliCfg.chirpTimingCfg.xh_ChirpRfFreqSlope   = (-70);
        cliCfg.chirpTimingCfg.w_ChirpRfFreqStart    = (float)(63.95);
        cliCfg.frameCfg.h_NumOfChirpsInBurst        = (1);
        cliCfg.frameCfg.c_NumOfChirpsAccum          = (0);
        cliCfg.frameCfg.w_BurstPeriodicity          = (180); //180
        cliCfg.frameCfg.h_NumOfBurstsInFrame        = (1);
        cliCfg.frameCfg.w_FramePeriodicity          = (1);
        cliCfg.frameCfg.h_NumOfFrames               = (0);
        cliCfg.factoryCalCfg.saveEnable             = (uint32_t) (0);
        cliCfg.factoryCalCfg.restoreEnable          = (uint32_t) (1);
        cliCfg.factoryCalCfg.rxGain                 = (uint8_t) (40); // 30~40db
        cliCfg.factoryCalCfg.txBackoffSel           = (uint32_t)(2 * (26));
        sscanf("0x1ff000", "0x%x", &cliCfg.factoryCalCfg.flashOffset);
        cliCfg.rangeSensingCfg.numPeaks             = (FFT_SIZE);
        cliCfg.rangeSensingCfg.rangeOffset          = (0.00);
        cliCfg.rangeSensingCfg.guardCells           = (4);
        cliCfg.rangeSensingCfg.trainingCells        = (8);
        cliCfg.rangeSensingCfg.distanceThreshold    = (0.08);
        cliCfg.guiMonitorCfg.pointCloud             = (1);
        cliCfg.guiMonitorCfg.rangeProfile           = (1);
        cliCfg.guiMonitorCfg.stats                  = (1);
        cliCfg.lowPowerCfg.isLowPower               = (0);

        float slope = (float)cliCfg.chirpTimingCfg.xh_ChirpRfFreqSlope;
        float slopeAbs = (slope < 0.0f) ? -slope : slope;

        /* optional: remember chirp direction */
        gIsDownChirp = (slope < 0.0f) ? 1U : 0U;

        /* keep your original formula, but with slopeAbs */
        rangeResolution =
            (3e8f * ((100.0f/(float)cliCfg.chirpComnCfg.c_DigOutputSampRate) * 1.e6f)) /
            (2.0f * (slopeAbs * 1.e12f) * 2 * cliCfg.chirpComnCfg.h_NumOfAdcSamples);

}


void Mmwave_1DSensing(void* args)
{
    int32_t status = SystemP_SUCCESS;

    Drivers_open();
    Board_driversOpen();
    test_mmwave_test++;
    CLI_task();
    test_mmwave_test++;
    status = SemaphoreP_constructBinary(&frameDoneSem,0);
    DebugP_assert(SystemP_SUCCESS == status);
    test_mmwave_test++;
    status = SemaphoreP_constructBinary(&chirpDoneSem,0);
    DebugP_assert(SystemP_SUCCESS == status);
    test_mmwave_test++;
    if(ripple_registerChirpAvailInterrupt() != 0){
            DebugP_log("Failed to register Chirp Available interrupt\n");
            DebugP_assert(0);
    }
    test_mmwave_test++;
    if(mmwDemo_registerFrameStartInterrupt() != 0)
    {
            DebugP_log("Failed to register frame start interrupts\n");
            DebugP_assert(0);
    }
    test_mmwave_test++;
    /*=============================it works always high power mode!!!============================*/
    Mmwave_HwaInitConfig_FFT1D_CFAR();
    Mmwave_Test();

    Board_driversClose();
    Drivers_close();

}

/*
 * ISR Callback
 */
static void HWAFFT_doneCallback(void *arg)
{
    SemaphoreP_Object *doneSem;

    if(arg != NULL)
    {
        doneSem = (SemaphoreP_Object *)arg;
        SemaphoreP_post(doneSem);
    }

    return;
}
static void EDMA_regionIsrFxn(Edma_IntrHandle intrHandle, void *args)
{
    SemaphoreP_Object *semObjPtr = (SemaphoreP_Object *)args;
    DebugP_assert(semObjPtr != NULL);
    SemaphoreP_post(semObjPtr);
}


