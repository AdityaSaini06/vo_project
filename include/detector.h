#ifndef DETECTOR_H
#define DETECTOR_H

#include "image.h"
#include "matcher.h"

typedef struct {
    int row;
    int col;
    float score;
} Keypoint;

Keypoint *detect_keypoints(const Image *image,int threshold, int *num_keypoints);

int save_keypoints_ppm(const Image *image, const Keypoint *kps, int num_kps, const char *path);

Keypoint *nms_keypoints(const Keypoint *kps, int num_kps, int radius, int *num_out);

int save_matches_ppm(const Image *img1, const Image *img2, const Keypoint *kps1, const Keypoint *kps2, const Match *matches, int num_matches, const char *path);

#endif