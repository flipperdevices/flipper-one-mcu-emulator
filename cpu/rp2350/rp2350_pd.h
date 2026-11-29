/* m33mu -- an ARMv8-M Emulator
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef M33MU_CPU_RP2350_PD_H
#define M33MU_CPU_RP2350_PD_H

#include <stddef.h>
#include "m33mu/types.h"

/* USB PD frames as they travel the CC wire between the port controller model
 * and the partner model (rp2350_typec.c), and helpers both use. */

enum mm_pd_sop {
    MM_PD_SOP = 0,
    MM_PD_SOP1,      /* SOP' */
    MM_PD_SOP2,      /* SOP'' */
    MM_PD_SOP1_DBG,  /* SOP'_Debug */
    MM_PD_SOP2_DBG,  /* SOP''_Debug */
    MM_PD_HARD_RESET,
    MM_PD_CABLE_RESET
};

#define MM_PD_MAX_BYTES 34u /* header, extended header and 7 objects */

struct mm_pd_frame {
    enum mm_pd_sop sop;
    mm_u8 b[MM_PD_MAX_BYTES]; /* header and data objects, little-endian */
    mm_u32 n;
    mm_bool crc_ok;           /* the CRC the receiver computes matches */
};

/* header fields (PD R3.2 6.2.1.1) */
#define MM_PD_HDR_TYPE(h) ((mm_u32)(h) & 0x1fu)
#define MM_PD_HDR_ID(h) (((mm_u32)(h) >> 9) & 7u)
#define MM_PD_HDR_NDO(h) (((mm_u32)(h) >> 12) & 7u)
#define MM_PD_HDR_EXT(h) (((mm_u32)(h) >> 15) & 1u)
#define MM_PD_HDR_REV(h) (((mm_u32)(h) >> 6) & 3u)

/* control message types */
#define MM_PD_GOODCRC 0x01u
#define MM_PD_ACCEPT 0x03u
#define MM_PD_REJECT 0x04u
#define MM_PD_PS_RDY 0x06u
#define MM_PD_GET_SOURCE_CAP 0x07u
#define MM_PD_GET_SINK_CAP 0x08u
#define MM_PD_SOFT_RESET 0x0du
#define MM_PD_NOT_SUPPORTED 0x10u
#define MM_PD_GET_SOURCE_CAP_EXT 0x11u
/* data message types */
#define MM_PD_SOURCE_CAP 0x01u
#define MM_PD_REQUEST 0x02u
#define MM_PD_SINK_CAP 0x04u
#define MM_PD_VENDOR_DEFINED 0x0fu

static inline mm_u16 mm_pd_header(const struct mm_pd_frame *f)
{
    return (mm_u16)(f->b[0] | ((mm_u16)f->b[1] << 8));
}

static inline mm_u32 mm_pd_object(const struct mm_pd_frame *f, mm_u32 i)
{
    const mm_u8 *p = &f->b[2u + 4u * i];
    return (mm_u32)p[0] | ((mm_u32)p[1] << 8) | ((mm_u32)p[2] << 16) | ((mm_u32)p[3] << 24);
}

/* The PD CRC-32 of the header and data (PD R3.2 5.6.2). */
mm_u32 mm_pd_crc32(const mm_u8 *b, size_t n);
/* Time on the wire, us: preamble, SOP*, 4b5b payload, CRC, EOP at 300 kbit/s;
 * an ordered set alone (Hard/Cable Reset) for n == 0. */
mm_u32 mm_pd_frame_us(mm_u32 n);
/* "Source_Capabilities", "GoodCRC", ... for logs; ext for extended ones. */
const char *mm_pd_msg_name(mm_u16 header);
const char *mm_pd_sop_name(enum mm_pd_sop sop);

#endif /* M33MU_CPU_RP2350_PD_H */
