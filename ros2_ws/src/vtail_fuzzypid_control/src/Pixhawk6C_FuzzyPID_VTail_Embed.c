/*
 * File: Pixhawk6C_FuzzyPID_VTail_Embed.c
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

#include "Pixhawk6C_FuzzyPID_VTail_Embed.h"
#include "rtwtypes.h"
#include "Pixhawk6C_FuzzyPID_VTail_Embed_private.h"
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wfloat-equal"
#pragma GCC diagnostic ignored "-Wdouble-promotion"
#pragma GCC diagnostic ignored "-Wmissing-declarations"
#endif

#include <string.h>
#include <math.h>

/* Block signals (default storage) */
B_Pixhawk6C_FuzzyPID_VTail_Em_T Pixhawk6C_FuzzyPID_VTail_Embe_B;

/* Block states (default storage) */
DW_Pixhawk6C_FuzzyPID_VTail_E_T Pixhawk6C_FuzzyPID_VTail_Emb_DW;

/* External inputs (root inport signals with default storage) */
ExtU_Pixhawk6C_FuzzyPID_VTail_T Pixhawk6C_FuzzyPID_VTail_Embe_U;

/* External outputs (root outports fed by signals with default storage) */
ExtY_Pixhawk6C_FuzzyPID_VTail_T Pixhawk6C_FuzzyPID_VTail_Embe_Y;

/* Real-time model */
static RT_MODEL_Pixhawk6C_FuzzyPID_V_T Pixhawk6C_FuzzyPID_VTail_Emb_M_;
RT_MODEL_Pixhawk6C_FuzzyPID_V_T *const Pixhawk6C_FuzzyPID_VTail_Emb_M =
  &Pixhawk6C_FuzzyPID_VTail_Emb_M_;

/* Forward declaration for local functions */
static void Pixhawk6C_FuzzyPID_VTail__trimf(const real_T x[101], const real_T
  params[3], real_T y[101]);

/* Forward declaration for local functions */
static real_T Pixhawk6C_FuzzyPID_VTail_trapmf(real_T x, const real_T params[4]);
static real_T Pixhawk6C_FuzzyPID_VTai_trimf_k(real_T x, const real_T params[3]);

/* Function for MATLAB Function: '<S3>/Evaluate Rule Consequents' */
static void Pixhawk6C_FuzzyPID_VTail__trimf(const real_T x[101], const real_T
  params[3], real_T y[101])
{
  real_T a;
  real_T b;
  real_T c;
  int32_T i;
  a = params[0];
  b = params[1];
  c = params[2];
  for (i = 0; i < 101; i++) {
    real_T x_0;
    y[i] = 0.0;
    if (fabs(a - b) > 1e-12) {
      x_0 = x[i];
      if ((a < x_0) && (x_0 < b)) {
        y[i] = 1.0 / (b - a) * (x_0 - a);
      }
    }

    if (fabs(b - c) > 1e-12) {
      x_0 = x[i];
      if ((b < x_0) && (x_0 < c)) {
        y[i] = 1.0 / (c - b) * (c - x_0);
      }
    }

    if (fabs(x[i] - b) <= 1e-12) {
      y[i] = 1.0;
    }
  }
}

/*
 * Output and update for atomic system:
 *    '<S3>/Evaluate Rule Consequents'
 *    '<S4>/Evaluate Rule Consequents'
 */
void Pixhawk_EvaluateRuleConsequents(real_T rtu_inputs, real_T rtu_inputs_d,
  const real_T rtu_antecedentOutputs[25], const real_T rtu_samplePoints[303],
  real_T rty_aggregatedOutputs[303], B_EvaluateRuleConsequents_Pix_T *localB)
{
  real_T tmp[3];
  real_T x_idx_0;
  real_T x_idx_1;
  int32_T i;
  int32_T ruleID;
  int32_T sampleID;
  int32_T x_idx_0_tmp;
  static const real_T b[3] = { -0.25, -0.25, 0.0 };

  static const real_T c[3] = { 0.0, 0.25, 0.25 };

  static const real_T d[3] = { -2.0, -2.0, 0.0 };

  static const real_T e[3] = { 0.0, 2.0, 2.0 };

  static const real_T f[3] = { -0.02, -0.02, 0.0 };

  static const real_T g[3] = { 0.0, 0.02, 0.02 };

  static const int8_T h[75] = { 3, 3, 3, 2, 1, 3, 3, 2, 2, 1, 2, 2, 1, 2, 2, 1,
    2, 2, 3, 3, 1, 2, 3, 3, 3, 1, 1, 1, 2, 3, 1, 1, 2, 2, 3, 1, 2, 3, 2, 1, 3, 2,
    2, 1, 1, 3, 2, 1, 1, 1, 2, 3, 3, 3, 2, 2, 3, 3, 2, 2, 3, 3, 1, 3, 3, 2, 2, 3,
    3, 2, 2, 3, 3, 3, 2 };

  /* SignalConversion generated from: '<S10>/ SFunction ' */
  localB->TmpSignalConversionAtSFunctionI[0] = rtu_inputs;
  localB->TmpSignalConversionAtSFunctionI[1] = rtu_inputs_d;
  memset(&rty_aggregatedOutputs[0], 0, 303U * sizeof(real_T));
  for (i = 0; i < 101; i++) {
    localB->rtu_samplePoints[i] = rtu_samplePoints[3 * i];
  }

  Pixhawk6C_FuzzyPID_VTail__trimf(localB->rtu_samplePoints, b, localB->dv);
  for (i = 0; i < 101; i++) {
    localB->outputMFCache[9 * i] = localB->dv[i];
  }

  for (i = 0; i < 101; i++) {
    localB->rtu_samplePoints[i] = rtu_samplePoints[3 * i];
  }

  tmp[0] = -0.125;
  tmp[1] = 0.0;
  tmp[2] = 0.125;
  Pixhawk6C_FuzzyPID_VTail__trimf(localB->rtu_samplePoints, tmp, localB->dv);
  for (i = 0; i < 101; i++) {
    localB->outputMFCache[9 * i + 1] = localB->dv[i];
  }

  for (i = 0; i < 101; i++) {
    localB->rtu_samplePoints[i] = rtu_samplePoints[3 * i];
  }

  Pixhawk6C_FuzzyPID_VTail__trimf(localB->rtu_samplePoints, c, localB->dv);
  for (i = 0; i < 101; i++) {
    localB->outputMFCache[9 * i + 2] = localB->dv[i];
  }

  for (i = 0; i < 101; i++) {
    localB->rtu_samplePoints[i] = rtu_samplePoints[3 * i + 1];
  }

  Pixhawk6C_FuzzyPID_VTail__trimf(localB->rtu_samplePoints, d, localB->dv);
  for (i = 0; i < 101; i++) {
    localB->outputMFCache[9 * i + 3] = localB->dv[i];
  }

  for (i = 0; i < 101; i++) {
    localB->rtu_samplePoints[i] = rtu_samplePoints[3 * i + 1];
  }

  tmp[0] = -1.0;
  tmp[1] = 0.0;
  tmp[2] = 1.0;
  Pixhawk6C_FuzzyPID_VTail__trimf(localB->rtu_samplePoints, tmp, localB->dv);
  for (i = 0; i < 101; i++) {
    localB->outputMFCache[9 * i + 4] = localB->dv[i];
  }

  for (i = 0; i < 101; i++) {
    localB->rtu_samplePoints[i] = rtu_samplePoints[3 * i + 1];
  }

  Pixhawk6C_FuzzyPID_VTail__trimf(localB->rtu_samplePoints, e, localB->dv);
  for (i = 0; i < 101; i++) {
    localB->outputMFCache[9 * i + 5] = localB->dv[i];
  }

  for (i = 0; i < 101; i++) {
    localB->rtu_samplePoints[i] = rtu_samplePoints[3 * i + 2];
  }

  Pixhawk6C_FuzzyPID_VTail__trimf(localB->rtu_samplePoints, f, localB->dv);
  for (i = 0; i < 101; i++) {
    localB->outputMFCache[9 * i + 6] = localB->dv[i];
  }

  for (i = 0; i < 101; i++) {
    localB->rtu_samplePoints[i] = rtu_samplePoints[3 * i + 2];
  }

  tmp[0] = -0.01;
  tmp[1] = 0.0;
  tmp[2] = 0.01;
  Pixhawk6C_FuzzyPID_VTail__trimf(localB->rtu_samplePoints, tmp, localB->dv);
  for (i = 0; i < 101; i++) {
    localB->outputMFCache[9 * i + 7] = localB->dv[i];
  }

  for (i = 0; i < 101; i++) {
    localB->rtu_samplePoints[i] = rtu_samplePoints[3 * i + 2];
  }

  Pixhawk6C_FuzzyPID_VTail__trimf(localB->rtu_samplePoints, g, localB->dv);
  for (i = 0; i < 101; i++) {
    localB->outputMFCache[9 * i + 8] = localB->dv[i];
  }

  for (i = 0; i < 3; i++) {
    for (ruleID = 0; ruleID < 25; ruleID++) {
      for (sampleID = 0; sampleID < 101; sampleID++) {
        x_idx_0 = localB->outputMFCache[((h[25 * i + ruleID] + 3 * i) + 9 *
          sampleID) - 1];
        x_idx_1 = rtu_antecedentOutputs[ruleID];
        x_idx_0_tmp = 101 * i + sampleID;
        if (x_idx_0 <= x_idx_1) {
          x_idx_1 = x_idx_0;
        }

        if (rty_aggregatedOutputs[x_idx_0_tmp] < x_idx_1) {
          rty_aggregatedOutputs[x_idx_0_tmp] = x_idx_1;
        }
      }
    }
  }
}

/* Function for MATLAB Function: '<S3>/Evaluate Rule Antecedents' */
static real_T Pixhawk6C_FuzzyPID_VTail_trapmf(real_T x, const real_T params[4])
{
  real_T b_x;
  real_T b_y;
  b_x = 0.0;
  b_y = 0.0;
  if (x >= params[1]) {
    b_x = 1.0;
  }

  if (x < params[0]) {
    b_x = 0.0;
  }

  if ((params[0] <= x) && (x < params[1]) && (fabs(params[0] - params[1]) > 1e-12)) {
    b_x = 1.0 / (params[1] - params[0]) * (x - params[0]);
  }

  if (x <= params[2]) {
    b_y = 1.0;
  }

  if (x > params[3]) {
    b_y = 0.0;
  }

  if ((params[2] < x) && (x <= params[3]) && (fabs(params[2] - params[3]) > 1e-12)) {
    b_y = 1.0 / (params[3] - params[2]) * (params[3] - x);
  }

  return fmin(b_x, b_y);
}

/* Function for MATLAB Function: '<S3>/Evaluate Rule Antecedents' */
static real_T Pixhawk6C_FuzzyPID_VTai_trimf_k(real_T x, const real_T params[3])
{
  real_T y;
  y = 0.0;
  if ((fabs(params[0] - params[1]) > 1e-12) && (params[0] < x) && (x < params[1])) {
    y = 1.0 / (params[1] - params[0]) * (x - params[0]);
  }

  if ((fabs(params[1] - params[2]) > 1e-12) && (params[1] < x) && (x < params[2])) {
    y = 1.0 / (params[2] - params[1]) * (params[2] - x);
  }

  if (fabs(x - params[1]) <= 1e-12) {
    y = 1.0;
  }

  return y;
}

/* Model step function */
void Pixhawk6C_FuzzyPID_VTail_Embed_step(void)
{
  static real_T inputMFCache[10];
  real_T tmp[3];
  real_T Int_LPF_tmp;
  real_T area;
  real_T x_idx_1;
  int32_T i;
  int32_T ruleID;
  static const real_T f[4] = { -0.45, -0.45, -0.27, -0.135 };

  static const real_T e[4] = { 0.135, 0.27, 0.45, 0.45 };

  static const real_T d[4] = { -1.8, -1.8, -1.08, -0.54 };

  static const real_T c[4] = { 0.54, 1.08, 1.8, 1.8 };

  static const int8_T b[50] = { 1, 1, 1, 1, 1, 2, 2, 2, 2, 2, 3, 3, 3, 3, 3, 4,
    4, 4, 4, 4, 5, 5, 5, 5, 5, 1, 2, 3, 4, 5, 1, 2, 3, 4, 5, 1, 2, 3, 4, 5, 1, 2,
    3, 4, 5, 1, 2, 3, 4, 5 };

  /* Sum: '<S5>/Sum_Err' incorporates:
   *  Inport: '<Root>/Meas_Pitch_Rad'
   *  Inport: '<Root>/R_Pitch'
   *  Sum: '<S1>/Sum_Err'
   */
  Int_LPF_tmp = Pixhawk6C_FuzzyPID_VTail_Embe_U.R_Pitch -
    Pixhawk6C_FuzzyPID_VTail_Embe_U.Meas_Pitch_Rad;

  /* DiscreteIntegrator: '<S5>/Int_LPF' incorporates:
   *  Sum: '<S5>/Sum_Err'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF = Int_LPF_tmp;

  /* Saturate: '<S5>/Sat_Err' */
  if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF > 0.45) {
    /* Saturate: '<S5>/Sat_Err' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_Err = 0.45;
  } else if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF < -0.45) {
    /* Saturate: '<S5>/Sat_Err' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_Err = -0.45;
  } else {
    /* Saturate: '<S5>/Sat_Err' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_Err =
      Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF;
  }

  /* End of Saturate: '<S5>/Sat_Err' */

  /* DiscreteIntegrator: '<S5>/Int_LPF' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF =
    Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_LPF_DSTATE;

  /* DiscreteIntegrator: '<S6>/Int_LPF' incorporates:
   *  Inport: '<Root>/Meas_Pitch_Rad'
   *  Sum: '<S5>/Sum_LPF'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e =
    Pixhawk6C_FuzzyPID_VTail_Embe_U.Meas_Pitch_Rad -
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF;

  /* Gain: '<S5>/Gain_Tau' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Tau = 34.4828 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e;

  /* DiscreteIntegrator: '<S6>/Int_LPF' incorporates:
   *  Gain: '<S5>/Gain_Neg'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e =
    -Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Tau;

  /* Saturate: '<S5>/Sat_dErr' */
  if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e > 1.8) {
    /* Saturate: '<S5>/Sat_dErr' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_dErr = 1.8;
  } else if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e < -1.8) {
    /* Saturate: '<S5>/Sat_dErr' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_dErr = -1.8;
  } else {
    /* Saturate: '<S5>/Sat_dErr' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_dErr =
      Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e;
  }

  /* End of Saturate: '<S5>/Sat_dErr' */

  /* Outputs for Atomic SubSystem: '<Root>/FLC_P' */
  /* SignalConversion generated from: '<S9>/ SFunction ' incorporates:
   *  MATLAB Function: '<S3>/Evaluate Rule Antecedents'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0] =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_Err;
  Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1] =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_dErr;

  /* MATLAB Function: '<S3>/Evaluate Rule Antecedents' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.sumAntecedentOutputs_o = 0.0;
  inputMFCache[0] = Pixhawk6C_FuzzyPID_VTail_trapmf
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0], f);
  tmp[0] = -0.27;
  tmp[1] = -0.135;
  tmp[2] = 0.0;
  inputMFCache[1] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0], tmp);
  tmp[0] = -0.135;
  tmp[1] = 0.0;
  tmp[2] = 0.135;
  inputMFCache[2] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0], tmp);
  tmp[0] = 0.0;
  tmp[1] = 0.135;
  tmp[2] = 0.27;
  inputMFCache[3] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0], tmp);
  inputMFCache[4] = Pixhawk6C_FuzzyPID_VTail_trapmf
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0], e);
  inputMFCache[5] = Pixhawk6C_FuzzyPID_VTail_trapmf
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1], d);
  tmp[0] = -1.08;
  tmp[1] = -0.54;
  tmp[2] = 0.0;
  inputMFCache[6] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1], tmp);
  tmp[0] = -0.54;
  tmp[1] = 0.0;
  tmp[2] = 0.54;
  inputMFCache[7] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1], tmp);
  tmp[0] = 0.0;
  tmp[1] = 0.54;
  tmp[2] = 1.08;
  inputMFCache[8] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1], tmp);
  inputMFCache[9] = Pixhawk6C_FuzzyPID_VTail_trapmf
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1], c);
  for (ruleID = 0; ruleID < 25; ruleID++) {
    x_idx_1 = inputMFCache[b[ruleID] - 1];
    if (x_idx_1 < 1.0) {
      area = x_idx_1;
    } else {
      area = 1.0;
    }

    x_idx_1 = inputMFCache[b[ruleID + 25] + 4];
    if (area > x_idx_1) {
      area = x_idx_1;
    }

    Pixhawk6C_FuzzyPID_VTail_Embe_B.antecedentOutputs_a[ruleID] = area;
    Pixhawk6C_FuzzyPID_VTail_Embe_B.sumAntecedentOutputs_o += area;
  }

  /* MATLAB Function: '<S3>/Evaluate Rule Consequents' incorporates:
   *  Constant: '<S3>/Output Sample Points'
   */
  Pixhawk_EvaluateRuleConsequents(Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_Err,
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_dErr,
    Pixhawk6C_FuzzyPID_VTail_Embe_B.antecedentOutputs_a,
    Pixhawk6C_FuzzyPID_VTail_ConstP.pooled2,
    Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs,
    &Pixhawk6C_FuzzyPID_VTail_Embe_B.sf_EvaluateRuleConsequents);

  /* MATLAB Function: '<S3>/Defuzzify Outputs' incorporates:
   *  Constant: '<S3>/Output Sample Points'
   */
  if (Pixhawk6C_FuzzyPID_VTail_Embe_B.sumAntecedentOutputs_o == 0.0) {
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs_a[0] = 0.0;
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs_a[1] = 0.0;
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs_a[2] = 0.0;
  } else {
    for (ruleID = 0; ruleID < 3; ruleID++) {
      x_idx_1 = 0.0;
      area = 0.0;
      for (i = 0; i < 101; i++) {
        area += Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[101 * ruleID +
          i];
      }

      if (area == 0.0) {
        Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs_a[ruleID] =
          (Pixhawk6C_FuzzyPID_VTail_ConstP.pooled2[ruleID + 300] +
           Pixhawk6C_FuzzyPID_VTail_ConstP.pooled2[ruleID]) / 2.0;
      } else {
        for (i = 0; i < 101; i++) {
          x_idx_1 += Pixhawk6C_FuzzyPID_VTail_ConstP.pooled2[3 * i + ruleID] *
            Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[101 * ruleID + i];
        }

        Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs_a[ruleID] = 1.0 /
          area * x_idx_1;
      }
    }
  }

  /* End of MATLAB Function: '<S3>/Defuzzify Outputs' */
  /* End of Outputs for SubSystem: '<Root>/FLC_P' */

  /* Sum: '<S6>/Sum_Err' incorporates:
   *  Inport: '<Root>/Meas_Yaw_Rad'
   *  Inport: '<Root>/R_Yaw'
   *  Sum: '<S2>/Sum_Err'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kd = Pixhawk6C_FuzzyPID_VTail_Embe_U.R_Yaw
    - Pixhawk6C_FuzzyPID_VTail_Embe_U.Meas_Yaw_Rad;

  /* DiscreteIntegrator: '<S6>/Int_LPF' incorporates:
   *  Sum: '<S6>/Sum_Err'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kd;

  /* Saturate: '<S6>/Sat_Err' */
  if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e > 0.45) {
    /* Saturate: '<S6>/Sat_Err' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_Err_c = 0.45;
  } else if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e < -0.45) {
    /* Saturate: '<S6>/Sat_Err' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_Err_c = -0.45;
  } else {
    /* Saturate: '<S6>/Sat_Err' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_Err_c =
      Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e;
  }

  /* End of Saturate: '<S6>/Sat_Err' */

  /* DiscreteIntegrator: '<S6>/Int_LPF' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e =
    Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_LPF_DSTATE_i;

  /* DiscreteIntegrator: '<S1>/Int_D_LPF' incorporates:
   *  Inport: '<Root>/Meas_Yaw_Rad'
   *  Sum: '<S6>/Sum_LPF'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o =
    Pixhawk6C_FuzzyPID_VTail_Embe_U.Meas_Yaw_Rad -
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_LPF_e;

  /* Gain: '<S6>/Gain_Tau' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Tau_p = 34.4828 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o;

  /* DiscreteIntegrator: '<S1>/Int_D_LPF' incorporates:
   *  Gain: '<S6>/Gain_Neg'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o =
    -Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Tau_p;

  /* Saturate: '<S6>/Sat_dErr' */
  if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o > 1.8) {
    /* Saturate: '<S6>/Sat_dErr' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_dErr_p = 1.8;
  } else if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o < -1.8) {
    /* Saturate: '<S6>/Sat_dErr' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_dErr_p = -1.8;
  } else {
    /* Saturate: '<S6>/Sat_dErr' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_dErr_p =
      Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o;
  }

  /* End of Saturate: '<S6>/Sat_dErr' */

  /* Outputs for Atomic SubSystem: '<Root>/FLC_Y' */
  /* SignalConversion generated from: '<S12>/ SFunction ' incorporates:
   *  MATLAB Function: '<S4>/Evaluate Rule Antecedents'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0] =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_Err_c;
  Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1] =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_dErr_p;

  /* MATLAB Function: '<S4>/Evaluate Rule Antecedents' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.sumAntecedentOutputs = 0.0;
  inputMFCache[0] = Pixhawk6C_FuzzyPID_VTail_trapmf
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0], f);
  tmp[0] = -0.27;
  tmp[1] = -0.135;
  tmp[2] = 0.0;
  inputMFCache[1] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0], tmp);
  tmp[0] = -0.135;
  tmp[1] = 0.0;
  tmp[2] = 0.135;
  inputMFCache[2] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0], tmp);
  tmp[0] = 0.0;
  tmp[1] = 0.135;
  tmp[2] = 0.27;
  inputMFCache[3] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0], tmp);
  inputMFCache[4] = Pixhawk6C_FuzzyPID_VTail_trapmf
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[0], e);
  inputMFCache[5] = Pixhawk6C_FuzzyPID_VTail_trapmf
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1], d);
  tmp[0] = -1.08;
  tmp[1] = -0.54;
  tmp[2] = 0.0;
  inputMFCache[6] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1], tmp);
  tmp[0] = -0.54;
  tmp[1] = 0.0;
  tmp[2] = 0.54;
  inputMFCache[7] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1], tmp);
  tmp[0] = 0.0;
  tmp[1] = 0.54;
  tmp[2] = 1.08;
  inputMFCache[8] = Pixhawk6C_FuzzyPID_VTai_trimf_k
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1], tmp);
  inputMFCache[9] = Pixhawk6C_FuzzyPID_VTail_trapmf
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[1], c);
  for (ruleID = 0; ruleID < 25; ruleID++) {
    x_idx_1 = inputMFCache[b[ruleID] - 1];
    if (x_idx_1 < 1.0) {
      area = x_idx_1;
    } else {
      area = 1.0;
    }

    x_idx_1 = inputMFCache[b[ruleID + 25] + 4];
    if (area > x_idx_1) {
      area = x_idx_1;
    }

    Pixhawk6C_FuzzyPID_VTail_Embe_B.antecedentOutputs[ruleID] = area;
    Pixhawk6C_FuzzyPID_VTail_Embe_B.sumAntecedentOutputs += area;
  }

  /* MATLAB Function: '<S4>/Evaluate Rule Consequents' incorporates:
   *  Constant: '<S4>/Output Sample Points'
   */
  Pixhawk_EvaluateRuleConsequents(Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_Err_c,
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sat_dErr_p,
    Pixhawk6C_FuzzyPID_VTail_Embe_B.antecedentOutputs,
    Pixhawk6C_FuzzyPID_VTail_ConstP.pooled2,
    Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs,
    &Pixhawk6C_FuzzyPID_VTail_Embe_B.sf_EvaluateRuleConsequents_c);

  /* MATLAB Function: '<S4>/Defuzzify Outputs' incorporates:
   *  Constant: '<S4>/Output Sample Points'
   */
  if (Pixhawk6C_FuzzyPID_VTail_Embe_B.sumAntecedentOutputs == 0.0) {
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs[0] = 0.0;
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs[1] = 0.0;
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs[2] = 0.0;
  } else {
    for (ruleID = 0; ruleID < 3; ruleID++) {
      x_idx_1 = 0.0;
      area = 0.0;
      for (i = 0; i < 101; i++) {
        area += Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[101 * ruleID +
          i];
      }

      if (area == 0.0) {
        Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs[ruleID] =
          (Pixhawk6C_FuzzyPID_VTail_ConstP.pooled2[ruleID + 300] +
           Pixhawk6C_FuzzyPID_VTail_ConstP.pooled2[ruleID]) / 2.0;
      } else {
        for (i = 0; i < 101; i++) {
          x_idx_1 += Pixhawk6C_FuzzyPID_VTail_ConstP.pooled2[3 * i + ruleID] *
            Pixhawk6C_FuzzyPID_VTail_Embe_B.aggregatedOutputs[101 * ruleID + i];
        }

        Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs[ruleID] = 1.0 / area *
          x_idx_1;
      }
    }
  }

  /* End of MATLAB Function: '<S4>/Defuzzify Outputs' */
  /* End of Outputs for SubSystem: '<Root>/FLC_Y' */

  /* DiscreteIntegrator: '<S1>/Int_D_LPF' incorporates:
   *  Constant: '<Root>/G0_Y'
   *  MinMax: '<S2>/Max_Kp'
   *  Sum: '<S2>/Sum_Kp'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs[0] + 0.9;
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o = fmax
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o, 0.18000000000000002);

  /* DiscreteIntegrator: '<S1>/Int_I' incorporates:
   *  Product: '<S2>/Prod_P'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kd;

  /* DiscreteIntegrator: '<S2>/Int_I' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I =
    Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_I_DSTATE;

  /* Sum: '<S1>/Sum_PID' incorporates:
   *  Constant: '<Root>/G0_Y'
   *  MinMax: '<S2>/Max_Kd'
   *  Sum: '<S2>/Sum_Kd'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs[2] + 0.048;
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID = fmax
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID, 0.0048000000000000004);

  /* DiscreteIntegrator: '<S2>/Int_D_LPF' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF =
    Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_D_LPF_DSTATE;

  /* Gain: '<S1>/Min_Ki' incorporates:
   *  Inport: '<Root>/Meas_Yaw_Rad'
   *  Sum: '<S2>/Sum_D_LPF'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki =
    Pixhawk6C_FuzzyPID_VTail_Embe_U.Meas_Yaw_Rad -
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF;

  /* Gain: '<S2>/Gain_D_Tau' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_D_Tau = 52.6316 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki;

  /* Gain: '<S1>/Min_Ki' incorporates:
   *  Product: '<S2>/Prod_D'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_D_Tau;

  /* DiscreteIntegrator: '<S1>/Int_I' incorporates:
   *  Sum: '<S2>/Sum_PID'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b =
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b +
     Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I) -
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki;

  /* Saturate: '<S2>/Sat_Out' */
  if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b > 1.0) {
    /* Gain: '<S1>/Min_Ki' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki = 1.0;
  } else if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b < -1.0) {
    /* Gain: '<S1>/Min_Ki' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki = -1.0;
  } else {
    /* Gain: '<S1>/Min_Ki' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki =
      Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b;
  }

  /* End of Saturate: '<S2>/Sat_Out' */

  /* DiscreteIntegrator: '<S1>/Int_I' incorporates:
   *  Gain: '<S2>/Gain_Kb'
   *  Sum: '<S2>/Sum_AW'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki -
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b;
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b *= 12.0;

  /* Product: '<S1>/Prod_I' incorporates:
   *  Constant: '<Root>/G0_Y'
   *  MinMax: '<S2>/Max_Ki'
   *  Sum: '<S2>/Sum_Ki'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Prod_I =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs[1] + 2.45;
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Prod_I = fmax
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.Prod_I, 0.24500000000000002);

  /* Sum: '<S6>/Sum_Err' incorporates:
   *  MinMax: '<S1>/Max_Kd'
   *  Product: '<S2>/Prod_I'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kd *=
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Prod_I;

  /* Sum: '<S2>/Sum_I_In' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_I_In =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kd +
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b;

  /* Outport: '<Root>/Gains_Yaw' */
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Yaw[0] =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o;
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Yaw[1] =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Prod_I;
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Yaw[2] =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID;

  /* Gain: '<S1>/Min_Ki' incorporates:
   *  Gain: '<S7>/Gain_sinG'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki *= 0.58779;

  /* MinMax: '<S1>/Max_Kp' incorporates:
   *  Constant: '<Root>/G0_P'
   *  Sum: '<S1>/Sum_Kp'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kp =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs_a[0] + 1.15;
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kp = fmax
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kp, 0.22999999999999998);

  /* Product: '<S1>/Prod_I' incorporates:
   *  Sum: '<S1>/Sum_Err'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Prod_I = Int_LPF_tmp;

  /* Sum: '<S1>/Sum_PID' incorporates:
   *  Product: '<S1>/Prod_P'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kp *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Prod_I;

  /* DiscreteIntegrator: '<S1>/Int_I' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b =
    Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_I_DSTATE_n;

  /* Sum: '<S6>/Sum_Err' incorporates:
   *  Constant: '<Root>/G0_P'
   *  MinMax: '<S1>/Max_Kd'
   *  Sum: '<S1>/Sum_Kd'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kd =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs_a[2] + 0.058;
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kd = fmax
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kd, 0.0058000000000000005);

  /* DiscreteIntegrator: '<S1>/Int_D_LPF' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o =
    Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_D_LPF_DSTATE_n;

  /* Gain: '<S1>/Gain_Kb' incorporates:
   *  Inport: '<Root>/Meas_Pitch_Rad'
   *  Sum: '<S1>/Sum_D_LPF'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb =
    Pixhawk6C_FuzzyPID_VTail_Embe_U.Meas_Pitch_Rad -
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_D_LPF_o;

  /* Gain: '<S1>/Gain_D_Tau' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_D_Tau_o = 52.6316 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb;

  /* Gain: '<S1>/Gain_Kb' incorporates:
   *  Product: '<S1>/Prod_D'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kd *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_D_Tau_o;

  /* Sum: '<S1>/Sum_PID' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID =
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID +
     Pixhawk6C_FuzzyPID_VTail_Embe_B.Int_I_b) -
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb;

  /* Saturate: '<S1>/Sat_Out' */
  if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID > 1.0) {
    /* Gain: '<S1>/Gain_Kb' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb = 1.0;
  } else if (Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID < -1.0) {
    /* Gain: '<S1>/Gain_Kb' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb = -1.0;
  } else {
    /* Gain: '<S1>/Gain_Kb' */
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb =
      Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID;
  }

  /* End of Saturate: '<S1>/Sat_Out' */

  /* Outport: '<Root>/RV_R' incorporates:
   *  Gain: '<S7>/Gain_cosG'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_R = 0.80902 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb;

  /* Outport: '<Root>/RV_L' incorporates:
   *  Outport: '<Root>/RV_R'
   *  Sum: '<S7>/Sum_L'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_L = Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_R -
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki;

  /* MinMax: '<S1>/Max_Ki' incorporates:
   *  Abs: '<S7>/Abs_L'
   *  Outport: '<Root>/RV_L'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Ki = fabs
    (Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_L);

  /* Outport: '<Root>/RV_R' incorporates:
   *  Sum: '<S7>/Sum_R'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_R += Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki;

  /* Gain: '<S1>/Min_Ki' incorporates:
   *  Abs: '<S7>/Abs_R'
   *  Outport: '<Root>/RV_R'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki = fabs
    (Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_R);

  /* MinMax: '<S1>/Max_Ki' incorporates:
   *  Constant: '<S7>/Const_One'
   *  MinMax: '<S7>/Max_Desat'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Ki = fmax(fmax
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Ki,
     Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki), 1.0);

  /* Outport: '<Root>/RV_L' incorporates:
   *  Gain: '<Root>/Scale_AP_L'
   *  Product: '<S7>/Div_L'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_L /= Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Ki;
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_L *= 4500.0;

  /* Outport: '<Root>/RV_R' incorporates:
   *  Gain: '<Root>/Scale_AP_R'
   *  Product: '<S7>/Div_R'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_R /= Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Ki;
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.RV_R *= 4500.0;

  /* Gain: '<S1>/Gain_Kb' incorporates:
   *  Sum: '<S1>/Sum_AW'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb -=
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_PID;
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb *= 12.0;

  /* MinMax: '<S1>/Max_Ki' incorporates:
   *  Constant: '<Root>/G0_P'
   *  Sum: '<S1>/Sum_Ki'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Ki =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.defuzzifiedOutputs_a[1] + 3.1;

  /* Gain: '<S1>/Min_Ki' incorporates:
   *  Constant: '<Root>/G0_P'
   */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Min_Ki = 0.31000000000000005;

  /* MinMax: '<S1>/Max_Ki' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Ki = fmax
    (Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Ki, 0.31000000000000005);

  /* Product: '<S1>/Prod_I' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Prod_I *=
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Ki;

  /* Sum: '<S1>/Sum_I_In' */
  Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_I_In_d =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Prod_I +
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Kb;

  /* Outport: '<Root>/Gains_Pitch' */
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[0] =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kp;
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[1] =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Ki;
  Pixhawk6C_FuzzyPID_VTail_Embe_Y.Gains_Pitch[2] =
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Max_Kd;

  /* Update for DiscreteIntegrator: '<S5>/Int_LPF' */
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_LPF_DSTATE += 0.004 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Tau;

  /* Update for DiscreteIntegrator: '<S6>/Int_LPF' */
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_LPF_DSTATE_i += 0.004 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_Tau_p;

  /* Update for DiscreteIntegrator: '<S2>/Int_I' */
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_I_DSTATE += 0.004 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_I_In;

  /* Update for DiscreteIntegrator: '<S2>/Int_D_LPF' */
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_D_LPF_DSTATE += 0.004 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_D_Tau;

  /* Update for DiscreteIntegrator: '<S1>/Int_I' */
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_I_DSTATE_n += 0.004 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Sum_I_In_d;

  /* Update for DiscreteIntegrator: '<S1>/Int_D_LPF' */
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_D_LPF_DSTATE_n += 0.004 *
    Pixhawk6C_FuzzyPID_VTail_Embe_B.Gain_D_Tau_o;
}

/* Model initialize function */
void Pixhawk6C_FuzzyPID_VTail_Embed_initialize(void)
{
  /* Registration code */

  /* initialize error status */
  rtmSetErrorStatus(Pixhawk6C_FuzzyPID_VTail_Emb_M, (NULL));

  /* block I/O */
  (void) memset(((void *) &Pixhawk6C_FuzzyPID_VTail_Embe_B), 0,
                sizeof(B_Pixhawk6C_FuzzyPID_VTail_Em_T));

  /* states (dwork) */
  (void) memset((void *)&Pixhawk6C_FuzzyPID_VTail_Emb_DW, 0,
                sizeof(DW_Pixhawk6C_FuzzyPID_VTail_E_T));

  /* external inputs */
  (void)memset(&Pixhawk6C_FuzzyPID_VTail_Embe_U, 0, sizeof
               (ExtU_Pixhawk6C_FuzzyPID_VTail_T));

  /* external outputs */
  (void)memset(&Pixhawk6C_FuzzyPID_VTail_Embe_Y, 0, sizeof
               (ExtY_Pixhawk6C_FuzzyPID_VTail_T));
}

/* Model terminate function */
void Pixhawk6C_FuzzyPID_VTail_Embed_terminate(void)
{
  /* (no terminate code required) */
}

/*
 * File trailer for generated code.
 *
 * [EOF]
 */

/* Bumpless-transfer & safety state reset helper for ArduPlane */
void Pixhawk6C_FuzzyPID_VTail_Embed_reset_states(real_T pitch_rad, real_T yaw_rad)
{
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_LPF_DSTATE = pitch_rad;
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_LPF_DSTATE_i = yaw_rad;
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_I_DSTATE = 0.0;
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_D_LPF_DSTATE = yaw_rad;
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_I_DSTATE_n = 0.0;
  Pixhawk6C_FuzzyPID_VTail_Emb_DW.Int_D_LPF_DSTATE_n = pitch_rad;
}

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
