#pragma once
#include <stdint.h>
typedef struct { uint16_t numRows, numCols; float *pData; } arm_matrix_instance_f32;
void arm_mat_init_f32(arm_matrix_instance_f32*,uint16_t,uint16_t,float*);
int arm_mat_add_f32(const arm_matrix_instance_f32*,const arm_matrix_instance_f32*,arm_matrix_instance_f32*);
int arm_mat_sub_f32(const arm_matrix_instance_f32*,const arm_matrix_instance_f32*,arm_matrix_instance_f32*);
int arm_mat_mult_f32(const arm_matrix_instance_f32*,const arm_matrix_instance_f32*,arm_matrix_instance_f32*);
int arm_mat_trans_f32(const arm_matrix_instance_f32*,arm_matrix_instance_f32*);
int arm_mat_inverse_f32(const arm_matrix_instance_f32*,arm_matrix_instance_f32*);
