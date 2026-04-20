#ifndef DETECTOR_H
#define DETECTOR_H

#include "image.h"

typedef struct {
    int row;
    int col;
    float score;
} Keypoint;

Keypoint *detect_keypoints(const Image *image,int threshold, int *num_keypoints);

int save_keypoints_ppm(const Image *image, const Keypoint *kps, int num_kps, const char *path);

Keypoint *nms_keypoints(const Keypoint *kps, int num_kps, int radius, int *num_out);


#endif