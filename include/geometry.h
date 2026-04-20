#ifndef GEOMETRY_H
#define GEOMETRY_H

#include "image.h"
#include "matcher.h"

typedef struct{
    double fx;
    double fy;
    double cx;
    double cy;
} CameraIntrinsics;

typedef struct{
    double R[3][3];
    double t[3];
} Pose;   

CameraIntrinsics load_intrinsics(const char *path);

void save_intrinsics(const CameraIntrinsics *k, const char *path);

/* Point normalization */
void normalize_points(const Match *matches,
                      const Keypoint *kps1, const Keypoint *kps2,
                      int num_matches, const CameraIntrinsics *K,
                      double *pts1, double *pts2);

/* Essential matrix estimation */
int compute_essential(const double *pts1, const double *pts2,
                      int num_points, double E[3][3]);

/* RANSAC */
int ransac_essential(const double *pts1, const double *pts2,
                     int num_points, double threshold,
                     int max_iterations, double E[3][3]);

/* Pose recovery */
int recover_pose(const double E[3][3], const double *pts1,
                 const double *pts2, int num_points,
                 double R[3][3], double t[3]);

/* Sanity check */
int sanity_check(const double R[3][3], const double t[3],
                 int inlier_count, int total_matches);

#endif