/*
 * File: Pixhawk6C_FuzzyPID_VTail_Embed_private.h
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

#ifndef RTW_HEADER_Pixhawk6C_FuzzyPID_VTail_Embed_private_h_
#define RTW_HEADER_Pixhawk6C_FuzzyPID_VTail_Embed_private_h_
#include "rtwtypes.h"
#include "Pixhawk6C_FuzzyPID_VTail_Embed.h"
#include "Pixhawk6C_FuzzyPID_VTail_Embed_types.h"

extern void Pixhawk_EvaluateRuleConsequents(real_T rtu_inputs, real_T
  rtu_inputs_d, const real_T rtu_antecedentOutputs[25], const real_T
  rtu_samplePoints[303], real_T rty_aggregatedOutputs[303],
  B_EvaluateRuleConsequents_Pix_T *localB);

#endif                /* RTW_HEADER_Pixhawk6C_FuzzyPID_VTail_Embed_private_h_ */

/*
 * File trailer for generated code.
 *
 * [EOF]
 */
