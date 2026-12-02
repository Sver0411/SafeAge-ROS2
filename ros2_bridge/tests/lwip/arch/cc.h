// Host ABI for the isolated lwIP 1.3.2 loopback test.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
typedef uint8_t u8_t;
typedef int8_t s8_t;
typedef uint16_t u16_t;
typedef int16_t s16_t;
typedef uint32_t u32_t;
typedef int32_t s32_t;
typedef uintptr_t mem_ptr_t;
#define PACK_STRUCT_BEGIN
#define PACK_STRUCT_END
#define PACK_STRUCT_FIELD(x) x
#define PACK_STRUCT_STRUCT __attribute__((packed))
#define LWIP_PLATFORM_DIAG(args) printf args
#define LWIP_PLATFORM_ASSERT(msg) do { fprintf(stderr, "%s\n", msg); abort(); } while (0)
#ifndef BYTE_ORDER
#define BYTE_ORDER __BYTE_ORDER__
#endif
