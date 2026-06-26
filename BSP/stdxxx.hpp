/**
 * @file stdxxx.hpp
 * @brief 工程通用头文件聚合
 *
 * 统一引入标准类型、数学、字符串等常用库，避免各文件重复包含。
 * C++ 文件使用 using namespace std 方便嵌入式开发。
 */
#pragma once
#include <stdint.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef __cplusplus
using namespace std;
#endif
