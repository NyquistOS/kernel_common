/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6765 audio front end interconnect inputs
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 *
 * Output Oxx is routed through register AFE_CONNxx: bit n there connects
 * input In. These are the inputs the driver routes.
 */

#ifndef _MT6765_INTERCONNECTION_H_
#define _MT6765_INTERCONNECTION_H_

#define I_ADDA_UL_CH1	3
#define I_ADDA_UL_CH2	4
#define I_DL1_CH1	5
#define I_DL1_CH2	6
#define I_DL2_CH1	7
#define I_DL2_CH2	8

#endif
