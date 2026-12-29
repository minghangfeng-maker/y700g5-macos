/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Minimal MMU-off FDT /chosen/bootargs classifier for Stage 0.
 * Uses byte loads only so it runs safely on Device-nGnRnE memory before MMU on.
 *
 * Adapted from onepluspad-2pro-macos/boot/stage0/stage0_fdt.h.
 */
#ifndef BOOT_STAGE0_FDT_H
#define BOOT_STAGE0_FDT_H

#include "handoff.h"

#define STAGE0_FDT_MAX (64u << 20)

static inline unsigned stage0_fdt_u32(const stage0_u8 *p)
{
	return ((unsigned)p[0] << 24) | ((unsigned)p[1] << 16) |
	       ((unsigned)p[2] << 8) | (unsigned)p[3];
}

static inline unsigned stage0_fdt_strlen(const stage0_u8 *p, unsigned max_bytes)
{
	unsigned i = 0u;

	while (i < max_bytes && p[i])
		++i;
	return i;
}

static inline int stage0_fdt_has_token(
	const stage0_u8 *bootargs,
	unsigned bootargs_len,
	const char *token,
	unsigned token_len)
{
	unsigned i = 0u, end, j;

	if (!token_len)
		return 0;
	while (i < bootargs_len) {
		while (i < bootargs_len && (bootargs[i] == ' ' || bootargs[i] == '\t'))
			++i;
		end = i;
		while (end < bootargs_len && bootargs[end] != ' ' && bootargs[end] != '\t')
			++end;
		if (end - i == token_len) {
			for (j = 0u; j < token_len && bootargs[i + j] == (stage0_u8)token[j]; ++j)
				;
			if (j == token_len)
				return 1;
		}
		i = end;
	}
	return 0;
}

static inline int stage0_fdt_matches_any(
	const stage0_u8 *bootargs,
	unsigned bootargs_len,
	const char *pattern_list,
	unsigned pattern_cap)
{
	unsigned limit = stage0_fdt_strlen((const stage0_u8 *)pattern_list, pattern_cap);
	unsigned i = 0u, end;

	if (limit == pattern_cap)
		return 0;
	while (i < limit) {
		while (i < limit && (pattern_list[i] == ' ' || pattern_list[i] == '\t'))
			++i;
		end = i;
		while (end < limit && pattern_list[end] != ' ' && pattern_list[end] != '\t')
			++end;
		if (end > i && stage0_fdt_has_token(bootargs, bootargs_len, pattern_list + i, end - i))
			return 1;
		i = end;
	}
	return 0;
}

/*
 * Inspect /chosen/bootargs in `fdt` and return STAGE0_MODE_NORMAL,
 * STAGE0_MODE_CHARGER, STAGE0_MODE_RECOVERY, or STAGE0_MODE_INVALID when the
 * FDT header, structure or /chosen/bootargs property is malformed.
 */
static inline unsigned stage0_fdt_bootmode(
	const stage0_u8 *fdt,
	unsigned available,
	const char *charger_args,
	unsigned charger_cap,
	const char *recovery_args,
	unsigned recovery_cap)
{
	unsigned total, pos, end, strings, strings_size, structure_size, depth = 0u;
	int root = 0, chosen = 0, seen_chosen = 0, seen_bootargs = 0;
	unsigned mode = STAGE0_MODE_NORMAL;

	if (!fdt || available < 40u || stage0_fdt_u32(fdt) != 0xd00dfeedu)
		return STAGE0_MODE_INVALID;
	total = stage0_fdt_u32(fdt + 4u);
	pos = stage0_fdt_u32(fdt + 8u);
	strings = stage0_fdt_u32(fdt + 12u);
	if (total < 40u || total > available || total > STAGE0_FDT_MAX ||
	    stage0_fdt_u32(fdt + 20u) < 17u || stage0_fdt_u32(fdt + 24u) > 17u)
		return STAGE0_MODE_INVALID;
	strings_size = stage0_fdt_u32(fdt + 32u);
	structure_size = stage0_fdt_u32(fdt + 36u);
	if (pos < 40u || (pos % 4u) || (structure_size % 4u) || strings < pos ||
	    strings > total || structure_size > strings - pos || strings_size > total - strings)
		return STAGE0_MODE_INVALID;

	end = pos + structure_size;
	while (pos < end) {
		unsigned token = stage0_fdt_u32(fdt + pos);

		pos += 4u;
		if (token == 1u) { /* FDT_BEGIN_NODE */
			unsigned n = stage0_fdt_strlen(fdt + pos, end - pos);

			if (n == end - pos || (!depth && (root || n)))
				return STAGE0_MODE_INVALID;
			root = 1;
			++depth;
			if (depth == 2u) {
				chosen = (n == 6u && fdt[pos] == 'c' && fdt[pos + 1u] == 'h' &&
					  fdt[pos + 2u] == 'o' && fdt[pos + 3u] == 's' &&
					  fdt[pos + 4u] == 'e' && fdt[pos + 5u] == 'n');
				if (chosen && seen_chosen)
					return STAGE0_MODE_INVALID;
				seen_chosen |= chosen;
			}
			pos += (n + 4u) & ~3u;
		} else if (token == 2u) { /* FDT_END_NODE */
			if (!depth)
				return STAGE0_MODE_INVALID;
			if (depth == 2u)
				chosen = 0;
			--depth;
		} else if (token == 3u) { /* FDT_PROP */
			unsigned n, name;

			if (!depth || end - pos < 8u)
				return STAGE0_MODE_INVALID;
			n = stage0_fdt_u32(fdt + pos);
			name = stage0_fdt_u32(fdt + pos + 4u);
			pos += 8u;
			if (n > end - pos || name >= strings_size)
				return STAGE0_MODE_INVALID;
			if (chosen && depth == 2u && strings_size - name >= 9u) {
				const stage0_u8 *s = fdt + strings + name;

				if (s[0] == 'b' && s[1] == 'o' && s[2] == 'o' && s[3] == 't' &&
				    s[4] == 'a' && s[5] == 'r' && s[6] == 'g' && s[7] == 's' && !s[8]) {
					if (seen_bootargs || !n || stage0_fdt_strlen(fdt + pos, n) != n - 1u)
						return STAGE0_MODE_INVALID;
					seen_bootargs = 1;
					if (stage0_fdt_matches_any(fdt + pos, n - 1u, recovery_args, recovery_cap))
						mode = STAGE0_MODE_RECOVERY;
					else if (stage0_fdt_matches_any(fdt + pos, n - 1u, charger_args, charger_cap))
						mode = STAGE0_MODE_CHARGER;
				}
			}
			pos += (n + 3u) & ~3u;
		} else if (token == 9u) { /* FDT_END */
			return (root && !depth) ? mode : STAGE0_MODE_INVALID;
		} else if (token != 4u) { /* FDT_NOP */
			return STAGE0_MODE_INVALID;
		}
	}
	return STAGE0_MODE_INVALID;
}

#endif /* BOOT_STAGE0_FDT_H */
