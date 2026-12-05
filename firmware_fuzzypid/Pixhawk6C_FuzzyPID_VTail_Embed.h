/*
 * File: Pixhawk6C_FuzzyPID_VTail_Embed.h
 *
 * Code generated for Simulink model 'Pixhawk6C_FuzzyPID_VTail_Embed'.
 *
 * Model version                  : 1.1
 * Simulink Coder version         : 23.2 (R2023b) 01-Aug-2023
 * C/C++ source code generated on : Fri Nov 27 01:02:08 2026
 *
 * Target selection: ert.tlc
 * Embedded hardware selection: ARM Compatible->ARM Cortex-M
 * Code generation objectives: Unspecified
 * Validation result: Not run
 */

#ifndef RTW_HEADER_Pixhawk6C_FuzzyPID_VTail_Embed_h_
#define RTW_HEADER_Pixhawk6C_FuzzyPID_VTail_Embed_h_
#ifndef Pixhawk6C_FuzzyPID_VTail_Embed_COMMON_INCLUDES_
#define Pixhawk6C_FuzzyPID_VTail_Embed_COMMON_INCLUDES_
#include "rtwtypes.h"
#endif                     /* Pixhawk6C_FuzzyPID_VTail_Embed_COMMON_INCLUDES_ */

#include "Pixhawk6C_FuzzyPID_VTail_Embed_types.h"
#include <stddef.h>
#include <string.h>

/* Macros for accessing real-time model data structure */
#ifndef rtmGetErrorStatus
#define rtmGetErrorStatus(rtm)         ((rtm)->errorStatus)
#endif

#ifndef rtmSetErrorStatus
#define rtmSetErrorStatus(rtm, val)    ((rtm)->errorStatus = (val))
#endif

#define Pixhawk6C_FuzzyPID_VTail_Embed_M (Pixhawk6C_FuzzyPID_VTail_Emb_M)

/* Block signals for system '<S3>/Evaluate Rule Consequents' */
typedef struct {
  real_T outputMFCache[909];
  real_T rtu_samplePoints[101];
  real_T dv[101];
  real_T TmpSignalConversionAtSFunctionI[2];/* '<S3>/Evaluate Rule Consequents' */
} B_EvaluateRuleConsequents_Pix_T;

/* Block signals (default storage) */
typedef struct {
  real_T Sat_Err;                      /* '<S5>/Sat_Err' */
  real_T Gain_Tau;                     /* '<S5>/Gain_Tau' */
  real_T Sat_dErr;                     /* '<S5>/Sat_dErr' */
  real_T Sat_Err_c;                    /* '<S6>/Sat_Err' */
  real_T Gain_Tau_p;                   /* '<S6>/Gain_Tau' */
  real_T Sat_dErr_p;                   /* '<S6>/Sat_dErr' */
  real_T Gain_D_Tau;                   /* '<S2>/Gain_D_Tau' */
  real_T Sum_I_In;                     /* '<S2>/Sum_I_In' */
  real_T Gain_D_Tau_o;                 /* '<S1>/Gain_D_Tau' */
  real_T Sum_I_In_d;                   /* '<S1>/Sum_I_In' */
  real_T antecedentOutputs[25];        /* '<S4>/Evaluate Rule Antecedents' */
  real_T sumAntecedentOutputs;         /* '<S4>/Evaluate Rule Antecedents' */
  real_T defuzzifiedOutputs[3];        /* '<S4>/Defuzzify Outputs' */
  real_T antecedentOutputs_a[25];      /* '<S3>/Evaluate Rule Antecedents' */
  real_T sumAntecedentOutputs_o;       /* '<S3>/Evaluate Rule Antecedents' */
  real_T defuzzifiedOutputs_a[3];      /* '<S3>/Defuzzify Outputs' */
  real_T Int_I;                        /* '<S2>/Int_I' */
  real_T Int_LPF;                      /* '<S5>/Int_LPF' */
  real_T Int_D_LPF;                    /* '<S2>/Int_D_LPF' */
  real_T Max_Kp;                       /* '<S1>/Max_Kp' */
  real_T Int_LPF_e;                    /* '<S6>/Int_LPF' */
  real_T Sum_PID;                      /* '<S1>/Sum_PID' */
  real_T Max_Ki;                       /* '<S1>/Max_Ki' */
  real_T aggregatedOutputs[303];       /* '<S4>/Evaluate Rule Consequents' */
  real_T Max_Kd;                       /* '<S1>/Max_Kd' */
  real_T Int_I_b;                      /* '<S1>/Int_I' */
  real_T Prod_I;                       /* '<S1>/Prod_I' */
  real_T Gain_Kb;                      /* '<S1>/Gain_Kb' */
  real_T Int_D_LPF_o;                  /* '<S1>/Int_D_LPF' */
  real_T Min_Ki;                       /* '<S1>/Min_Ki' */
  B_EvaluateRuleConsequents_Pix_T sf_EvaluateRuleConsequents_c;/* '<S4>/Evaluate Rule Consequents' */
  B_EvaluateRuleConsequents_Pix_T sf_EvaluateRuleConsequents;/* '<S3>/Evaluate Rule Consequents' */
} B_Pixhawk6C_FuzzyPID_VTail_Em_T;

/* Block states (default storage) for system '<Root>' */
typedef struct {
  real_T Int_LPF_DSTATE;               /* '<S5>/Int_LPF' */
  real_T Int_LPF_DSTATE_i;             /* '<S6>/Int_LPF' */
  real_T Int_I_DSTATE;                 /* '<S2>/Int_I' */
  real_T Int_D_LPF_DSTATE;             /* '<S2>/Int_D_LPF' */
  real_T Int_I_DSTATE_n;               /* '<S1>/Int_I' */
  real_T Int_D_LPF_DSTATE_n;           /* '<S1>/Int_D_LPF' */
} DW_Pixhawk6C_FuzzyPID_VTail_E_T;

/* Constant parameters (default storage) */
typedef struct {
  /* Pooled Parameter (Expression: fis.outputSamplePoints)
   * Referenced by:
   *   '<S3>/Output Sample Points'
   *   '<S4>/Output Sample Points'
   */
  real_T pooled2[303];
} ConstP_Pixhawk6C_FuzzyPID_VTa_T;

/* External inputs (root inport signals with default storage) */
typedef struct {
  real_T R_Pitch;                      /* '<Root>/R_Pitch' */
  real_T R_Yaw;                        /* '<Root>/R_Yaw' */
  real_T Meas_Pitch_Rad;               /* '<Root>/Meas_Pitch_Rad' */
  real_T Meas_Yaw_Rad;                 /* '<Root>/Meas_Yaw_Rad' */
} ExtU_Pixhawk6C_FuzzyPID_VTail_T;

/* External outputs (root outports fed by signals with default storage) */
typedef struct {
  real_T RV_L;                         /* '<Root>/RV_L' */
  real_T RV_R;                         /* '<Root>/RV_R' */
  real_T Gains_Pitch[3];               /* '<Root>/Gains_Pitch' */
  real_T Gains_Yaw[3];                 /* '<Root>/Gains_Yaw' */
} ExtY_Pixhawk6C_FuzzyPID_VTail_T;

/* Real-time Model Data Structure */
struct tag_RTM_Pixhawk6C_FuzzyPID_VT_T {
  const char_T * volatile errorStatus;
};

/* Block signals (default storage) */
extern B_Pixhawk6C_FuzzyPID_VTail_Em_T Pixhawk6C_FuzzyPID_VTail_Embe_B;

/* Block states (default storage) */
extern DW_Pixhawk6C_FuzzyPID_VTail_E_T Pixhawk6C_FuzzyPID_VTail_Emb_DW;

/* External inputs (root inport signals with default storage) */
extern ExtU_Pixhawk6C_FuzzyPID_VTail_T Pixhawk6C_FuzzyPID_VTail_Embe_U;

/* External outputs (root outports fed by signals with default storage) */
extern ExtY_Pixhawk6C_FuzzyPID_VTail_T Pixhawk6C_FuzzyPID_VTail_Embe_Y;

/* Constant parameters (default storage) */
extern const ConstP_Pixhawk6C_FuzzyPID_VTa_T Pixhawk6C_FuzzyPID_VTail_ConstP;

/* Model entry point functions */
extern void Pixhawk6C_FuzzyPID_VTail_Embed_initialize(void);
extern void Pixhawk6C_FuzzyPID_VTail_Embed_step(void);
extern void Pixhawk6C_FuzzyPID_VTail_Embed_terminate(void);
extern void Pixhawk6C_FuzzyPID_VTail_Embed_reset_states(real_T pitch_rad, real_T yaw_rad);

/* Real-time Model object */
extern RT_MODEL_Pixhawk6C_FuzzyPID_V_T *const Pixhawk6C_FuzzyPID_VTail_Emb_M;

/*-
 * These blocks were eliminated from the model due to optimizations:
 *
 * Block '<S3>/InputConversion' : Eliminate redundant data type conversion
 * Block '<S4>/InputConversion' : Eliminate redundant data type conversion
 */

/*-
 * The generated code includes comments that allow you to trace directly
 * back to the appropriate location in the model.  The basic format
 * is <system>/block_name, where system is the system number (uniquely
 * assigned by Simulink) and block_name is the name of the block.
 *
 * Use the MATLAB hilite_system command to trace the generated code back
 * to the model.  For example,
 *
 * hilite_system('<S3>')    - opens system 3
 * hilite_system('<S3>/Kp') - opens and selects block Kp which resides in S3
 *
 * Here is the system hierarchy for this model
 *
 * '<Root>' : 'Pixhawk6C_FuzzyPID_VTail_Embed'
 * '<S1>'   : 'Pixhawk6C_FuzzyPID_VTail_Embed/Ctrl_Pitch'
 * '<S2>'   : 'Pixhawk6C_FuzzyPID_VTail_Embed/Ctrl_Yaw'
 * '<S3>'   : 'Pixhawk6C_FuzzyPID_VTail_Embed/FLC_P'
 * '<S4>'   : 'Pixhawk6C_FuzzyPID_VTail_Embed/FLC_Y'
 * '<S5>'   : 'Pixhawk6C_FuzzyPID_VTail_Embed/FuzzyPrep_P'
 * '<S6>'   : 'Pixhawk6C_FuzzyPID_VTail_Embed/FuzzyPrep_Y'
 * '<S7>'   : 'Pixhawk6C_FuzzyPID_VTail_Embed/VTail_Mixer'
 * '<S8>'   : 'Pixhawk6C_FuzzyPID_VTail_Embed/FLC_P/Defuzzify Outputs'
 * '<S9>'   : 'Pixhawk6C_FuzzyPID_VTail_Embed/FLC_P/Evaluate Rule Antecedents'
 * '<S10>'  : 'Pixhawk6C_FuzzyPID_VTail_Embed/FLC_P/Evaluate Rule Consequents'
 * '<S11>'  : 'Pixhawk6C_FuzzyPID_VTail_Embed/FLC_Y/Defuzzify Outputs'
 * '<S12>'  : 'Pixhawk6C_FuzzyPID_VTail_Embed/FLC_Y/Evaluate Rule Antecedents'
 * '<S13>'  : 'Pixhawk6C_FuzzyPID_VTail_Embed/FLC_Y/Evaluate Rule Consequents'
 */
#endif                        /* RTW_HEADER_Pixhawk6C_FuzzyPID_VTail_Embed_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
