/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _EASEL_TRIAL_FRONTEND_H
#define _EASEL_TRIAL_FRONTEND_H
int easelcomm_start(void);
void easelcomm_exit(void);
int easel_finish_receive(void *data);
int easel_transfer_list(void *context, u64 addr, bool upload);
#endif
