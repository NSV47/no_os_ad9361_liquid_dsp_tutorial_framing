#ifndef __MSEQUENCE_H__
#define __MSEQUENCE_H__

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "liquid.internal.h"

#define LIQUID_MIN_MSEQUENCE_M  2
#define LIQUID_MAX_MSEQUENCE_M  31

// maximal-length sequence
struct msequence_s {
    unsigned int m;     // length generator polynomial, shift register
    unsigned int g;     // generator polynomial, form: { x^m + ... + 1 }
    unsigned int a;     // initial shift register state, default: 1

    // derived values
    unsigned int n;     // length of sequence, n = (2^m)-1
    unsigned int state; // shift register
};

#endif // __MSEQUENCE_H__