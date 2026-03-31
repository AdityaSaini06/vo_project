#include <stdio.h>
#include <stdlib.h>
#include "image.h"
#include "detector.h"

int main(int argc, char *argv[]) {
    if(argc < 2) {
        printf("Usage: ./vo image.pgm\n");
        return 1;
    }
    Image *img = image_load(argv[1]);
    if(!img) {
        printf("Failed to load image\n");
        return 1;
    }
    printf("Loaded: %dx%d\n", img->width, img->height);
    int num_keypoints = 0;

    Keypoint *kps = detect_keypoints(img, 50, &num_keypoints);
    printf("Found %d keypoints\n", num_keypoints);

    int num_after_nms = 0;
    Keypoint *kps_nms = nms_keypoints(kps, num_keypoints, 5, &num_after_nms);
printf("After NMS: %d keypoints\n", num_after_nms);

    save_keypoints_ppm(img, kps_nms, num_after_nms, "output.ppm");
    free(kps);
    free(kps_nms);
    image_free(img);
    return 0;
}