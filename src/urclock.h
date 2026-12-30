/*
 * avrdude - A Downloader/Uploader for AVR device programmers
 * Copyright (C) 2022 Stefan Rueger <stefan.rueger@urclocks.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef urclock_h__
#define urclock_h__

#ifdef __cplusplus
extern "C" {
#endif

extern const char urclock_desc[];
void urclock_initpgm (PROGRAMMER *pgm);
int urclock_data_mem(const PROGRAMMER *pgm, const AVRPART *p, const AVRMEM *m);
int urboot_modern_footer(const AVRMEM *flash, const uint8_t *footer, int size);

#ifdef __cplusplus
}
#endif

#endif


