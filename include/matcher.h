#ifndef MATCHER_H
#define MATCHER_H

#include "image.h"
#include "detector.h"
#include <stdint.h>

typedef struct {
    uint64_t bits[4]; 
} BriefDescriptor;

typedef struct {
    int idx1; 
    int idx2; 
    int hamming_distance; 
} Match;

BriefDescriptor compute_brief(const Image *image, int row, int col);

Match *match_features(const BriefDescriptor *a, int na, const BriefDescriptor *b, int nb, int *num_matches);

#endif