#include <stdio.h>
#include <stdlib.h>
#include "image.h"
#include "detector.h"
#include "matcher.h"

int main(int argc, char *argv[]) {
    if(argc < 3) {
        printf("Usage: ./vo image.pgm image2.pgm\n");
        return 1;
    }
    Image *img = image_load(argv[1]);
    Image *img2 = image_load(argv[2]);
    if(!img || !img2) {
        printf("Failed to load image(s)\n");
        return 1;
    }
    // printf("Loaded: %dx%d\n", img->width, img->height);

    // int num_keypoints = 0;
    // Keypoint *kps = detect_keypoints(img, 50, &num_keypoints);
    // printf("Found %d keypoints\n", num_keypoints);

    // int num_after_nms = 0;
    // Keypoint *kps_nms = nms_keypoints(kps, num_keypoints, 5, &num_after_nms);
    // printf("After NMS: %d keypoints\n", num_after_nms);

    // // compute descriptors
    // BriefDescriptor *descs = malloc(num_after_nms * sizeof(BriefDescriptor));
    // for(int i = 0; i < num_after_nms; i++)
    //     descs[i] = compute_brief(img, kps_nms[i].row, kps_nms[i].col);

    // // match against itself
    // int num_matches = 0;
    // Match *matches = match_features(descs, num_after_nms, descs, num_after_nms, &num_matches);
    // printf("Matches: %d / %d keypoints\n", num_matches, num_after_nms);

    // save_keypoints_ppm(img, kps_nms, num_after_nms, "output.ppm");

    // free(descs);
    // free(matches);
    // free(kps);
    // free(kps_nms);
    // image_free(img);

    // --- image 1 ---
    int num_kps1 = 0;
    Keypoint *kps1 = detect_keypoints(img, 50, &num_kps1);
    int num_nms1 = 0;
    Keypoint *kps1_nms = nms_keypoints(kps1, num_kps1, 5, &num_nms1);
    BriefDescriptor *descs1 = malloc(num_nms1 * sizeof(BriefDescriptor));
    for(int i = 0; i < num_nms1; i++)
        descs1[i] = compute_brief(img, kps1_nms[i].row, kps1_nms[i].col);
    printf("Image1: %d keypoints after NMS\n", num_nms1);


    // --- image 2 ---
    int num_kps2 = 0;
    Keypoint *kps2 = detect_keypoints(img2, 50, &num_kps2);
    int num_nms2 = 0;
    Keypoint *kps2_nms = nms_keypoints(kps2, num_kps2, 5, &num_nms2);
    BriefDescriptor *descs2 = malloc(num_nms2 * sizeof(BriefDescriptor));
    for(int i = 0; i < num_nms2; i++)
        descs2[i] = compute_brief(img2, kps2_nms[i].row, kps2_nms[i].col);
    printf("Image2: %d keypoints after NMS\n", num_nms2);

     // --- match ---
    int num_matches = 0;
    Match *matches = match_features(descs1, num_nms1, descs2, num_nms2, &num_matches);
    printf("Matches: %d\n", num_matches);

    save_matches_ppm(img, img2, kps1_nms, kps2_nms, matches, num_matches, "matches.ppm");

    free(descs1); free(descs2);
    free(matches);
    free(kps1); free(kps1_nms);
    free(kps2); free(kps2_nms);
    image_free(img);
    image_free(img2);
    return 0;
}