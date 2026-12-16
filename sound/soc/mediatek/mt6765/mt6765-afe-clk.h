/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6765 audio front end clocks
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 */

#ifndef _MT6765_AFE_CLK_H_
#define _MT6765_AFE_CLK_H_

struct mtk_base_afe;

int mt6765_init_clock(struct mtk_base_afe *afe);
int mt6765_afe_enable_bus(struct mtk_base_afe *afe);
void mt6765_afe_disable_bus(struct mtk_base_afe *afe);
int mt6765_afe_enable_gates(struct mtk_base_afe *afe);
void mt6765_afe_disable_gates(struct mtk_base_afe *afe);
int mt6765_apll_set_rate(struct mtk_base_afe *afe, unsigned int rate);
int mt6765_apll_enable(struct mtk_base_afe *afe);
void mt6765_apll_disable(struct mtk_base_afe *afe);

#endif
