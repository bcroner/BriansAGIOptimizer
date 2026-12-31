// BriansAGIOptimizer accelerator registers (rtl/agi/agi_ctrl.sv).
#pragma once
#include <stdint.h>

#define AGI_REGS        0x20000000UL
#define AREG(off)       ((volatile uint64_t*)(AGI_REGS + (off)))
#define AGI_INFO        AREG(0x000)
#define AGI_IRQ_EN      AREG(0x010)     // bit 0 build done, bit 1 search done
#define AGI_IRQ_PEND    AREG(0x018)
#define AGI_HART_IRQ    AREG(0x020)
#define KB_BUCKETS      AREG(0x100)
#define KB_PRIME        AREG(0x108)
#define KB_ENTRIES      AREG(0x110)
#define KB_CAPACITY     AREG(0x118)
#define KB_USED         AREG(0x120)
#define B_RECORDS       AREG(0x200)
#define B_COUNT         AREG(0x208)
#define B_CMD           AREG(0x210)     // write 1 build, 2 clear; read bit 0 busy, bit 1 done
#define B_NEW           AREG(0x218)
#define B_UPDATED       AREG(0x220)
#define B_REMOVED       AREG(0x228)
#define B_DROPPED       AREG(0x230)
#define G_START         AREG(0x300)
#define G_GOAL          AREG(0x308)
#define G_PATH          AREG(0x310)
#define G_CMD           AREG(0x318)     // write 1 search; read busy, done, found, overflow
#define G_LEN           AREG(0x320)
#define G_VISITED       AREG(0x328)

#define KB_LEARN        0
#define KB_FORGET       1

// one learned transition (16 bytes, 16-byte aligned)
typedef struct {
    int32_t  init_state, action, vect_state;
    uint32_t op;
} kb_record_t;

// one Knowledge Bank entry (16 bytes, 16-byte aligned); entry 0 is unused
typedef struct {
    int32_t  init_state, action, vect_state;
    uint32_t next;
} kb_entry_t;
