/* SPDX-License-Identifier: GPL-2.0 */
/*
  early_kdump_data includes a crash kernel that can be run at early boot stage
  Copyright (C) 2026 SUSE
  Authors: Matthias Brugger <matthias.bgg@kernel.org>
 */

.section .init.early_kdump,"a"
__ekd_start:
.incbin "usr/early_kdump_inc_data"
__ekd_end:
.section .init.early_kdump.info,"a"
.globl __early_kdump_size
__early_kdump_size:
#ifdef CONFIG_64BIT
  .quad __ekd_end - __ekd_start
#else
  .long __ekd_end - __ekd_start
#endif
