/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */

#ifndef _DT_BINDINGS_NVMEM_MEDIATEK_MT6765_EFUSE_H
#define _DT_BINDINGS_NVMEM_MEDIATEK_MT6765_EFUSE_H

/* CPU segments, decoded from the segment fuse at 0x7e0 */
#define MT6765_CPU_SEG_MT6762		0	/* 0x01, 0x07, 0x08, 0x09, 0x0f, 0x19 */
#define MT6765_CPU_SEG_MT6765T		1	/* 0x02, 0x05 */
#define MT6765_CPU_SEG_MT6765		2	/* 0x03, 0x04 */
#define MT6765_CPU_SEG_MT6762D		3	/* 0x20 */
#define MT6765_CPU_SEG_MT6765R		4	/* 0x14 */
#define MT6765_CPU_SEG_MT6765X		5	/* 0x24 */
#define MT6765_CPU_SEG_NONE		6	/* 0x00 */
#define MT6765_CPU_SEG_OTHER		7	/* anything else */

/* The "cpu-speedbin" cell value for a segment, with or without the LY flag */
#define MT6765_CPU_BIN(seg, ly)		(1 << (2 * (seg) + (ly)))

#endif /* _DT_BINDINGS_NVMEM_MEDIATEK_MT6765_EFUSE_H */
