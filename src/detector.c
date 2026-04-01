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

static void draw_line(unsigned char *buf, int buf_width, int buf_height,
                      int r1, int c1, int r2, int c2,
                      unsigned char R, unsigned char G, unsigned char B) {
    int dr = abs(r2 - r1);
    int dc = abs(c2 - c1);
    int sr = r1 < r2 ? 1 : -1;
    int sc = c1 < c2 ? 1 : -1;
    int err = dr - dc;

    while(1) {
        if(r1 >= 0 && r1 < buf_height && c1 >= 0 && c1 < buf_width) {
            int idx = (r1 * buf_width + c1) * 3;
            buf[idx]   = R;
            buf[idx+1] = G;
            buf[idx+2] = B;
        }
        if(r1 == r2 && c1 == c2) break;
        int e2 = 2 * err;
        if(e2 > -dc) { err -= dc; r1 += sr; }
        if(e2 <  dr) { err += dr; c1 += sc; }
    }
}

int save_matches_ppm(const Image *img1, const Image *img2,
                     const Keypoint *kps1, const Keypoint *kps2,
                     const Match *matches, int num_matches,
                     const char *path) {
    int width = img1->width + img2->width +20;
    int height = img1->height > img2->height ? img1->height : img2->height;

    unsigned char *buf = calloc(width * height * 3, 1);
    if(!buf) return 0;

    // copy img1 into left side
    for(int r = 0; r < img1->height; r++) {
        for(int c = 0; c < img1->width; c++) {
            unsigned char px = PIXEL(img1, r, c);
            int idx = (r * width + c) * 3;
            buf[idx] = buf[idx+1] = buf[idx+2] = px;
        }
    }

    // copy img2 into right side 
    for(int r = 0; r < img2->height; r++) {
        for(int c = 0; c < img2->width; c++) {
            unsigned char px = PIXEL(img2, r, c);
            int idx = (r * width + (c + img1->width+20)) * 3;
            buf[idx] = buf[idx+1] = buf[idx+2] = px;
        }
    }

    for(int r = 0; r < height; r++) {
        for(int c = img1->width; c < img1->width + 20; c++) {
            int idx = (r * width + c) * 3;
            buf[idx] = buf[idx+1] = buf[idx+2] = 255;
        }
    }

    for(int i = 0; i < num_matches; i++) {
        int r1 = kps1[matches[i].idx1].row;
        int c1 = kps1[matches[i].idx1].col;
        int r2 = kps2[matches[i].idx2].row;
        int c2 = kps2[matches[i].idx2].col + img1->width + 20; // offset
        unsigned char R = rand() % 256;
        unsigned char G = rand() % 256;
        unsigned char B = rand() % 256;

        draw_line(buf, width, height, r1, c1, r2, c2, R, G, B);
    }

    // write to file
    FILE *fp = fopen(path, "wb");
    if(!fp) { free(buf); return 0; }
    fprintf(fp, "P6\n%d %d\n255\n", width, height);
    fwrite(buf, 1, width * height * 3, fp);
    fclose(fp);
    free(buf);
    return 1;
}