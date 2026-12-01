// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

// Test-only C oracle for zig/verstable.zig, linked into box3d-zig-test and never
// into libbox3d.a. src/verstable.h instantiated under its own NAME with hull.c's
// key, value, hash, compare and allocator, so the Zig generic is still checked
// against C once hull.c itself is ported.

#include "core.h"
#include "hull.h"

#define NAME b3RefHullMap
#define KEY_TY const b3HullData*
#define VAL_TY int
#define HEADER_MODE
#include "verstable.h"

#define NAME b3RefHullMap
#define KEY_TY const b3HullData*
#define VAL_TY int
#define HASH_FN b3HashHullData
#define CMPR_FN b3CompareHullData
#define MALLOC_FN b3Alloc
#define FREE_FN b3Free
#define IMPLEMENTATION_MODE
#include "verstable.h"

// NAME_erase_itr is a static inline in verstable.h: give the test a symbol.
b3RefHullMap_itr b3RefHullMap_erase_itr_extern( b3RefHullMap* table, b3RefHullMap_itr itr )
{
	return b3RefHullMap_erase_itr( table, itr );
}
