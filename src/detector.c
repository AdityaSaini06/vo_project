#include "detector.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "matcher.h"

#define FAST_CONSECUTIVE 9
#define FAST_INITIAL     3

static const int CIRCLE[16][2] = {
    {0, 3}, {1, 3}, {2, 2}, {3, 1}, {3, 0}, {3, -1}, {2, -2}, {1, -3},
    {0, -3}, {-1, -3}, {-2, -2}, {-3, -1}, {-3, 0}, {-3, 1}, {-2, 2}, {-1, 3}
};

static int is_corner(const Image *image,int row,int col,int threshold){
    int center=PIXEL(image,row,col);
    int bright=0,dark=0;
    int cidx[4]={0,4,8,12};
    for(int i=0;i<4;i++){
        int r=row+CIRCLE[cidx[i]][0];
        int c=col+CIRCLE[cidx[i]][1];
        int pixel=PIXEL(image,r,c);
        if(pixel>=center+threshold) bright++;
        else if(pixel<=center-threshold) dark++;
    }
    if(bright<FAST_INITIAL && dark<FAST_INITIAL) return 0;

    int mx_bright=0,mx_dark=0;
    int consecutive_bright=0,consecutive_dark=0;
    for(int i=0;i<32;i++){
        int idx=(i%16);
        int r=row+CIRCLE[idx][0];
        int c=col+CIRCLE[idx][1];
        int pixel=PIXEL(image,r,c);
        if(pixel>=center+threshold){
            consecutive_bright++;
            if(consecutive_bright>mx_bright)mx_bright=consecutive_bright;
            consecutive_dark=0;
        } 
        else if(pixel<=center-threshold){
            consecutive_dark++;
            if(consecutive_dark>mx_dark)mx_dark=consecutive_dark;
            consecutive_bright=0;
        } 
        else {
            consecutive_bright=0;
            consecutive_dark=0;
        }
    }

    return mx_bright>=FAST_CONSECUTIVE || mx_dark>=FAST_CONSECUTIVE;
}


static float compute_score(const Image *image,int row,int col){

    float score=0.0;
    int center=PIXEL(image,row,col);
    for(int i=0;i<16;i++){
        int r=row+CIRCLE[i][0];
        int c=col+CIRCLE[i][1];
        int pixel=PIXEL(image,r,c);
        score+=abs(pixel-center);
    }

    return score;
}

Keypoint *detect_keypoints(const Image *image,int threshold,int *num_keypoints){
    //initially count keypoints to allocate memory
    //we could also just allocate max possible i.e width*height but this is more memory efficient
    *num_keypoints=0;
    for(int row=3;row<image->height-3;row++){
        for(int col=3;col<image->width-3;col++){
            if(is_corner(image,row,col,threshold)) (*num_keypoints)++;
        }
    }
    
    if(*num_keypoints==0) return NULL;

    Keypoint *keypoint=malloc(*num_keypoints*sizeof(Keypoint));

    if(!keypoint) return NULL;

    int idx=0;
    for(int row=3;row<image->height-3;row++){
        for(int col=3;col<image->width-3;col++){
            if(is_corner(image,row,col,threshold)){
                keypoint[idx].row=row;
                keypoint[idx].col=col;
                keypoint[idx].score=compute_score(image,row,col);
                idx++;
            }
        }
    }

    return keypoint;

}

int save_keypoints_ppm(const Image *image, const Keypoint *kps,int num_kps, const char *path) {
    FILE *fp = fopen(path, "wb");
    if(!fp) return 0;

    // build lookup array fpr faster keypoint checking
    unsigned char *is_kp = calloc(image->width * image->height, 1);
    if(!is_kp) { fclose(fp); return 0; }
    for(int k = 0; k < num_kps; k++)
        is_kp[kps[k].row * image->width + kps[k].col] = 1;

    fprintf(fp, "P6\n%d %d\n255\n", image->width, image->height);

    for(int r = 0; r < image->height; r++) {
        for(int c = 0; c < image->width; c++) {
            unsigned char pixel = PIXEL(image, r, c);
            unsigned char rgb[3] = {pixel, pixel, pixel}; // default gray

                if(is_kp[r * image->width + c]){
                    rgb[0] = 255; // red
                    rgb[1] = 0;   // green
                    rgb[2] = 0;   // blue
                }
            fwrite(rgb, 1, 3, fp);
        }
    }
    free(is_kp);
    fclose(fp);
    return 1;
}

static int compare_keypoints(const void *a, const void *b) {
    const Keypoint *ka = a;
    const Keypoint *kb = b;
    if(kb->score > ka->score) return 1;
    if(kb->score < ka->score) return -1;
    return 0;
}

Keypoint *nms_keypoints(const Keypoint *kps,int num_kps,int r,int *num_out){
    *num_out=0;
    if(num_kps==0) return NULL;

    Keypoint *sorted_kps=malloc(num_kps*sizeof(Keypoint));
    if(!sorted_kps) return NULL;
    for(int i=0;i<num_kps;i++) sorted_kps[i]=kps[i];

    qsort(sorted_kps,num_kps,sizeof(Keypoint),compare_keypoints);

    unsigned char *suppressed=calloc(num_kps,1);
    if(!suppressed) { free(sorted_kps); return NULL; }  

    for(int i=0;i<num_kps;i++){
        if(suppressed[i])continue;
        for(int j=i+1;j<num_kps;j++){
            int dr=sorted_kps[i].row-sorted_kps[j].row;
            int dc=sorted_kps[i].col-sorted_kps[j].col;
            if(dr*dr+dc*dc<=r*r) suppressed[j]=1;
        }
    }

    for(int i=0;i<num_kps;i++){
        if(!suppressed[i]) (*num_out)++;
    }

    Keypoint *out_kps=malloc(*num_out*sizeof(Keypoint));
    if(!out_kps) { free(sorted_kps); free(suppressed); return NULL; }

    int idx=0;
    for(int i=0;i<num_kps;i++){
        if(!suppressed[i]){
            out_kps[idx++]=sorted_kps[i];
        }
    }

    free(sorted_kps);
    free(suppressed);
    return out_kps;
}
