/*
 * Minimal QEMU compatibility surface for the vendored DSP56300 interpreter.
 * The interpreter itself is retained from xemu; host and APU facilities come
 * from this runtime's existing shim layer.
 */
#pragma once

#include "../../apu_shim.h"
#include <assert.h>
#include <ctype.h>
#include <errno.h>
#include <inttypes.h>
#include <limits.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif

#ifndef MIN
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#endif
