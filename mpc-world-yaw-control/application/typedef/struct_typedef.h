#ifndef STRUCT_TYPEDEF_H
#define STRUCT_TYPEDEF_H

#define M_E 2.7182818284590452354f
#define M_LOG2E 1.4426950408889634074f
#define M_LOG10E 0.43429448190325182765f
#define M_LN2 0.69314718055994530942f
#define M_LN10 2.30258509299404568402f
#define M_PI 3.14159265358979323846f
#define M_PI_2 1.57079632679489661923f
#define M_PI_4 0.78539816339744830962f
#define M_1_PI 0.31830988618379067154f
#define M_2_PI 0.63661977236758134308f
#define M_2_SQRTPI 1.12837916709551257390f
#define M_SQRT2 1.41421356237309504880f
#define M_SQRT1_2 0.70710678118654752440f

#define GRAVITY 9.8f

/* 定宽整数类型统一使用编译器自带的 <stdint.h>：
 * ARMCC 与 GCC(arm-none-eabi) 下 int32_t 的底层类型并不相同（GCC 下是 long int），
 * 手写 typedef 会与 <stdint.h> 冲突（error: conflicting types for 'int32_t'）。 */
#include <stdint.h>

typedef unsigned char bool_t;
typedef float fp32;
typedef double fp64;

#endif
