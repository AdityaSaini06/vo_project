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

int save_matches_ppm(const Image *img1, const Image *img2, const Keypoint *kps1, const Keypoint *kps2, const Match *matches, int num_matches, const char *path);

Match *match_features(const BriefDescriptor *a, int na, const BriefDescriptor *b, int nb, int *num_matches);

#endif