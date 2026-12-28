/*
 * avatar_code.c: see avatar_code.h.
 *
 * The decoder is service/ar8030_ldpc.c's at rate 1/2, which is derived from apoorv1in/fpvDROID native/ar8030/ldpc.cpp (GPL-2.0-or-later).
 *
 * The odd checks: a fixed word with just these odd turns the code into the plain one, and with data 0 that is every parity bit 1 (include/avatar_ldpc.h).
 * So the parity half's soft values change sign on the way in, and its bits on the way out. The DSP kernel does the same.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "avatar_code.h"

#include <string.h>

enum { Z = AVATAR_CODE_Z, N = AVATAR_CODE_N, K = AVATAR_CODE_K, ROWS = AVATAR_CODE_ROWS, COLS = AVATAR_CODE_COLS, MOST = 8 /* columns a row has */ };

/* IEEE 802.16e rate-1/2 base matrix (z = 96; -1 = zero block) */
static const int8_t k_base[AVATAR_CODE_ROWS][AVATAR_CODE_COLS] = {
    {-1, 94, 73, -1, -1, -1, -1, -1, 55, 83, -1, -1,  7,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, 27, -1, -1, -1, 22, 79,  9, -1, -1, -1, 12, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, -1, -1, 24, 22, 81, -1, 33, -1, -1, -1,  0, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1},
    {61, -1, 47, -1, -1, -1, -1, -1, 65, 25, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1},
    {-1, -1, 39, -1, -1, -1, 84, -1, -1, 41, 72, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1},
    {-1, -1, -1, -1, 46, 40, -1, 82, -1, -1, -1, 79,  0, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    {-1, -1, 95, 53, -1, -1, -1, -1, -1, 14, 18, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    {-1, 11, 73, -1, -1, -1,  2, -1, -1, 47, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1},
    {12, -1, -1, -1, 83, 24, -1, 43, -1, -1, -1, 51, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1},
    {-1, -1, -1, -1, -1, 94, -1, 59, -1, -1, 70, 72, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    {-1, -1,  7, 65, -1, -1, -1, -1, 39, 49, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0},
    {43, -1, -1, -1, -1, 66, -1, 41, -1, -1, -1, 26,  7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0},
};

/* Place in a third of a transmitted bit's code bit, by its place on air. Worked out from recordings by the fpvOS mod's authors: no rule is known */
static const uint16_t k_in_third[768] = {
    395,  30, 241,  72, 127, 646, 297, 540, 523, 614, 441, 168, 227,  18, 749, 320,  39,  14, 229, 592, 239, 406, 469, 220,
    139, 234, 137, 488, 403, 678, 637, 272, 427, 334, 289,  80, 495, 634,  85, 620, 707, 522, 193, 632,  87, 422, 541, 480,
    375, 558, 209, 180, 639, 438, 449,  44, 283, 102, 381, 404, 439, 586, 473, 136, 599, 574, 329, 328, 511, 198, 153, 572,
    667, 506, 141, 736, 475, 218, 417, 296, 183, 254, 657, 740, 655, 578, 705, 204, 339,  90, 733, 184, 179, 250, 361, 376,
    551, 214, 489, 648, 207, 602, 257,  92, 443, 710, 365, 432, 323, 398, 145, 672, 163, 566, 277, 720, 367, 518, 425, 508,
    167, 742,  45, 688,  83, 158, 213, 352, 363,  82, 681, 148, 111,  42, 697, 668, 471, 138, 653,  36, 615, 670, 641, 336,
    399, 342, 693, 324, 675, 394, 677, 588, 311, 682, 445, 440, 407, 494, 433, 128, 607, 482,  65,  48, 195, 538, 369,  76,
    307,  26, 525, 756,  19, 270, 553,   0, 255, 242, 341, 760, 563, 594, 737, 140, 379, 130, 557, 564, 103, 638, 561, 112,
     95,  58, 741, 316,  43, 310, 373, 544, 507,  22, 429, 536,  35, 382, 457, 436, 287, 426, 169, 364, 459, 754, 761, 340,
    731, 410, 685, 528, 247, 366, 501, 280, 351, 698, 597, 268, 571, 762, 581,   8, 647, 246,  13,   4, 387, 702,   9, 472,
    671, 106, 177, 636, 423,  66, 157,  20, 631, 114, 273, 356,  11, 622, 665, 408, 687, 662, 601, 172, 135,  86, 477, 744,
    119, 434, 105,  24, 499, 302, 485, 144, 415, 454, 465, 348, 359, 618, 589, 344, 295, 554, 101, 548, 259, 462,  89, 456,
    623, 370,  17, 236, 131, 186, 173, 752,  27, 606,  53, 640, 503, 450, 709, 224, 591, 598, 293, 700, 635, 294, 509, 704,
    727, 206, 225, 372, 467,  34, 421, 400, 431, 498,  49, 156, 455, 658, 413, 256,  67, 190,  97, 596, 327, 546, 725, 552,
    347, 706, 325, 460, 759,  98, 669, 288, 107, 350, 537, 160,  15, 282,  69,  64, 743, 418, 713, 524, 275, 514, 269, 696,
    659, 430, 409, 512, 303, 274, 753, 152, 343, 470,  33, 396, 267, 122, 461, 692, 155, 126, 337, 452, 143,  50, 513, 228,
    371, 362,  41, 196,  23, 210, 205, 312, 451,  78, 533, 676, 383, 486, 357, 716, 683, 610, 245, 660, 171, 534, 765, 176,
    315, 526,   5, 712, 223, 338, 645,  12, 679, 626, 745, 576, 215, 650, 493, 388, 519, 510, 649,  52,  31, 642, 161, 476,
    587,  38, 237, 120, 619, 170, 721, 644, 539, 238, 181, 560, 767,   6, 265, 252,  75,  70, 109, 104, 263, 550, 505,  16,
    187, 446, 377, 192, 191,   2, 673, 124, 535, 306, 189, 516,  91, 314, 729, 532, 583, 414, 497, 212, 527, 150, 401, 604,
    411, 354,  93, 260, 723, 750, 565,  56, 211, 194, 309, 200, 751, 162, 121,  60, 699, 502, 333, 728, 331, 734, 585, 504,
    651, 466, 661,  40, 575, 146, 393, 428, 555, 582, 253, 132, 603,  46, 481, 680, 115, 666, 529, 384, 447, 330, 233, 284,
    487, 346, 701,  68,  59, 686, 613, 600, 271, 690, 437, 484, 747, 202, 625, 188, 491, 562, 125, 496, 219, 590,  25, 580,
    175,  10, 545, 100,  99, 134, 113, 444,   7, 570, 621, 612, 531, 766, 281, 248, 479,  74, 345, 724, 663, 326, 549, 732,
    711, 722, 349, 500, 299, 318, 149, 216,  63, 458, 305, 652, 147, 154, 313, 664,  51, 178, 397, 116, 203,  94, 689, 656,
    543, 322, 389, 332, 763, 726,   1, 448, 579,  54, 285, 420, 567, 174, 593,  96, 559, 358,  37,  28, 595, 266, 609, 164,
    695, 674,  57, 392, 355, 654, 757,  84, 463, 278, 405, 412, 435, 694,  77, 208, 755, 390, 569, 616, 243, 222, 577, 568,
    159, 298, 249, 684, 391, 378,  61, 264, 279, 166, 385, 468,   3, 286,  73, 292, 703, 530, 197, 764, 123, 262, 301, 464,
    643, 142, 201, 276, 235, 490, 165, 360,  79, 386, 217, 108, 251, 442, 573, 416, 419, 478, 117, 424, 611, 758, 129, 240,
     47, 402,  21, 380, 715, 226, 717, 628, 231,  62, 517, 584, 691, 714, 633,  32, 719, 374, 185, 748, 739, 738, 605, 232,
    199, 110, 453, 308, 735, 258, 353,  88, 547, 118, 261, 556, 483, 474,  29, 520, 291, 542, 521, 368, 335, 290,  81, 708,
    151, 730, 617, 492,  55, 630, 221, 304,  71, 718, 629, 244, 319, 230, 321, 608, 627, 182, 133, 300, 515, 746, 317, 624,
};

void avatar_code_order(uint16_t order[AVATAR_CODE_THIRD]) { memcpy(order, k_in_third, sizeof k_in_third); }

static void turned_by(const int16_t *in, int by, int16_t *out) {
    memcpy(out, in + by, (size_t)(Z - by) * sizeof *out);
    memcpy(out + Z - by, in, (size_t)by * sizeof *out);
}

/* The plain code's checks, `odd` of block row AVATAR_CODE_ODD_ROW */
static int failing(const uint8_t *bits, int odd) {
    int sum = 0;
    for (int r = 0; r < ROWS; r++) {
        uint8_t x[Z];
        memset(x, odd && r == AVATAR_CODE_ODD_ROW, sizeof x);
        for (int c = 0; c < COLS; c++) {
            if (k_base[r][c] < 0) continue;
            for (int i = 0; i < Z; i++) x[i] ^= bits[c * Z + (i + k_base[r][c]) % Z];
        }
        for (int i = 0; i < Z; i++) sum += x[i];
    }
    return sum;
}

int avatar_code_failing(const uint8_t bits[AVATAR_CODE_N]) { return failing(bits, 1); }

static int16_t clamp(int v, int most) { return (int16_t)(v > most ? most : v < -most ? -most : v); }

int avatar_code_decode(const int16_t soft[AVATAR_CODE_N], int passes, uint8_t bits[AVATAR_CODE_N], int *turned) {
    int16_t llr[N], said[ROWS][MOST][Z];
    uint8_t hard[N];
    int at[ROWS][MOST], by[ROWS][MOST], degree[ROWS], now[COLS] = { 0 }; /* a column stays as the last row turned it */
    for (int i = 0; i < N; i++) {
        const int16_t v = i < K ? soft[i] : (int16_t)(soft[i] == INT16_MIN ? INT16_MAX : -soft[i]);
        llr[i] = clamp(v, 8000);
        hard[i] = v < 0;
    }
    memcpy(bits, hard, sizeof hard);
    memset(said, 0, sizeof said);
    for (int r = 0; r < ROWS; r++) {
        degree[r] = 0;
        for (int c = 0; c < COLS; c++) if (k_base[r][c] >= 0) at[r][degree[r]] = c, by[r][degree[r]++] = k_base[r][c];
    }
    int left = failing(bits, 0);
    for (int pass = 0; left && pass < passes; pass++) {
        for (int r = 0; r < ROWS; r++) {
            int16_t in[MOST][Z], least[Z], next[Z], sign[Z];
            for (int i = 0; i < Z; i++) least[i] = next[i] = 32000, sign[i] = 0;
            for (int j = 0; j < degree[r]; j++) {
                const int c = at[r][j];
                turned_by(llr + c * Z, (by[r][j] - now[c] + Z) % Z, in[j]);
                now[c] = by[r][j];
                for (int i = 0; i < Z; i++) {
                    /* 16 bits hold it all: |llr| <= 8000 after the first pass, |said| <= 3500 */
                    int16_t t = (int16_t)(in[j][i] - said[r][j][i]);
                    t = t < -4001 ? (int16_t)-4001 : t;
                    t = t > 4000 ? (int16_t)4000 : t;
                    in[j][i] = t;
                    const int16_t a = (int16_t)(t ^ (t >> 15)); /* a negative one's is 1 less: saves the DSP an operation */
                    const int16_t up = a > least[i] ? a : least[i];
                    next[i] = up < next[i] ? up : next[i];
                    least[i] = a < least[i] ? a : least[i];
                    sign[i] = (int16_t)(sign[i] ^ (t >> 15));
                }
            }
            for (int j = 0; j < degree[r]; j++) {
                int16_t *out = llr + at[r][j] * Z;
                for (int i = 0; i < Z; i++) {
                    const int16_t t = in[j][i], a = (int16_t)(t ^ (t >> 15));
                    int16_t m = a == least[i] ? next[i] : least[i];
                    m = (int16_t)(m - (m >> 3));
                    said[r][j][i] = (int16_t)(m ^ (sign[i] ^ (t >> 15)));
                    out[i] = (int16_t)(t + said[r][j][i]);
                }
            }
        }
        for (int c = 0; c < COLS; c++) {
            int16_t col[Z];
            turned_by(llr + c * Z, (Z - now[c]) % Z, col);
            for (int i = 0; i < Z; i++) bits[c * Z + i] = col[i] < 0;
        }
        left = failing(bits, 0);
    }
    int changed = 0;
    for (int i = 0; i < N; i++) changed += bits[i] != hard[i];
    if (turned) *turned = changed;
    for (int i = K; i < N; i++) bits[i] ^= 1u;
    return left;
}
