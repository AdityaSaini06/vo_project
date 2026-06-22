#include <stdio.h>
#include <stdlib.h>
#include "image.h"
#include "detector.h"
#include "matcher.h"
#include "geometry.h"

int main(int argc, char *argv[]) {
    if(argc < 4) {
        printf("Usage: ./vo image1.pgm image2.pgm camera.txt\n");
        return 1;
    }

    Image *img1 = NULL, *img2 = NULL;
    Keypoint *kps1 = NULL, *kps2 = NULL;
    Keypoint *kps1_nms = NULL, *kps2_nms = NULL;
    BriefDescriptor *desc1 = NULL, *desc2 = NULL;
    Match *matches = NULL;
    double *pts1 = NULL, *pts2 = NULL;
    int ret = 0;

    img1 = image_load(argv[1]);
    img2 = image_load(argv[2]);
    if(!img1 || !img2) {
        printf("Failed to load images\n");
        ret = 1; goto cleanup;
    }

    CameraIntrinsics K = load_intrinsics(argv[3]);
    printf("Intrinsics: fx=%.1f fy=%.1f cx=%.1f cy=%.1f\n",
           K.fx, K.fy, K.cx, K.cy);

    int n1=0, n2=0;
    kps1 = detect_keypoints(img1, 20, &n1);
    kps2 = detect_keypoints(img2, 20, &n2);

    int nms1=0, nms2=0;
    kps1_nms = nms_keypoints(kps1, n1, 5, &nms1);
    kps2_nms = nms_keypoints(kps2, n2, 5, &nms2);
    printf("Image1: %d keypoints after NMS\n", nms1);
    printf("Image2: %d keypoints after NMS\n", nms2);

    desc1 = malloc(nms1 * sizeof(BriefDescriptor));
    desc2 = malloc(nms2 * sizeof(BriefDescriptor));
    for(int i=0;i<nms1;i++)
        desc1[i] = compute_brief(img1, kps1_nms[i].row, kps1_nms[i].col);
    for(int i=0;i<nms2;i++)
        desc2[i] = compute_brief(img2, kps2_nms[i].row, kps2_nms[i].col);

    int num_matches=0;
    matches = match_features(desc1, nms1, desc2, nms2, &num_matches);
    printf("Matches: %d\n", num_matches);

    save_matches_ppm(img1, img2, kps1_nms, kps2_nms,matches, num_matches, "matches.ppm");

    if(num_matches < 8) {
        printf("Not enough matches\n");
        ret = 1; goto cleanup;
    }

    pts1 = malloc(num_matches * 2 * sizeof(double));
    pts2 = malloc(num_matches * 2 * sizeof(double));
    normalize_points(matches, kps1_nms, kps2_nms, num_matches, &K, pts1, pts2);

    double E[3][3];
    int inliers = ransac_essential(pts1, pts2, num_matches, 0.1, 1000, E);
    printf("RANSAC inliers: %d / %d\n", inliers, num_matches);

    double R[3][3], t[3];
    if(!recover_pose(E, pts1, pts2, num_matches, R, t)) {
        printf("Failed to recover pose\n");
        ret = 1; goto cleanup;
    }

    if(!sanity_check(R, t, inliers, num_matches)) {
        printf("Sanity check failed\n");
        ret = 1; goto cleanup;
    }

    printf("Rotation:\n");
    for(int i=0;i<3;i++)
        printf("  [%.4f %.4f %.4f]\n", R[i][0], R[i][1], R[i][2]);
    printf("Translation: [%.4f %.4f %.4f]\n", t[0], t[1], t[2]);

cleanup:
    free(pts1); free(pts2);
    free(matches);
    free(desc1); free(desc2);
    free(kps1); free(kps2);
    free(kps1_nms); free(kps2_nms);
    image_free(img1);
    image_free(img2);
    return ret;
}