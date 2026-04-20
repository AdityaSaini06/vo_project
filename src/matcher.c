#include "matcher.h"
#include <stdlib.h>
#include <stdio.h>

#define PATCH_SIZE 25
#define HALF_PATCH 12
#define NUM_PAIRS  256

static int BRIEF_PAIRS[NUM_PAIRS][4]; // {row_a, col_a, row_b, col_b}
static int brief_initialized = 0;

static void init_brief_pattern(void) {
    srand(42); // fixed seed 
    for(int i = 0; i < NUM_PAIRS; i++) {
        BRIEF_PAIRS[i][0] = (rand() % PATCH_SIZE) - HALF_PATCH; // row_a offset
        BRIEF_PAIRS[i][1] = (rand() % PATCH_SIZE) - HALF_PATCH; // col_a offset
        BRIEF_PAIRS[i][2] = (rand() % PATCH_SIZE) - HALF_PATCH; // row_b offset
        BRIEF_PAIRS[i][3] = (rand() % PATCH_SIZE) - HALF_PATCH; // col_b offset
    }
    brief_initialized = 1;
}

// Computes the BRIEF descriptor for a keypoint at (row, col)
BriefDescriptor compute_brief(const Image *image,int row,int col) {
    if(!brief_initialized) init_brief_pattern();
    
    BriefDescriptor descriptor = {0};
    for(int i = 0; i < NUM_PAIRS; i++) {
        int ra = row + BRIEF_PAIRS[i][0];
        int ca = col + BRIEF_PAIRS[i][1];
        int rb = row + BRIEF_PAIRS[i][2];
        int cb = col + BRIEF_PAIRS[i][3];

        if(ra<0)ra=0;
        if(ca<0)ca=0;
        if(rb<0)rb=0;
        if(cb<0)cb=0;
        if(ra>=image->height)ra=image->height-1;
        if(ca>=image->width)ca=image->width-1;
        if(rb>=image->height)rb=image->height-1;
        if(cb>=image->width)cb=image->width-1;

        unsigned char val_a = image->pixels[ra * image->width + ca];
        unsigned char val_b = image->pixels[rb * image->width + cb];
        if(val_a < val_b) {
            int bit_idx = i / 64;
            int bit_offset = i % 64;
            descriptor.bits[bit_idx] |= ((uint64_t)1 << bit_offset);
        }
    }
    return descriptor;
}

static int hamming_distance(const BriefDescriptor *a,const BriefDescriptor *b){
    int dist=0;
    for(int i=0;i<4;i++){
        uint64_t xorr=a->bits[i]^b->bits[i];
        dist+=__builtin_popcountll(xorr);
    }
    return dist;
}

Match *match_features(const BriefDescriptor *a,int na,const BriefDescriptor *b ,int nb,int *num_matches){
    *num_matches=0;

    Match *temp=malloc(na*sizeof(Match));
    if(!temp)return NULL;

    for(int i=0;i<na;i++){
        int best_dist=256;
        int best_idx=-1;
        int sec_best_dist=256;
        for(int j=0;j<nb;j++){
            int dist=hamming_distance(&a[i],&b[j]);
            if(dist<best_dist){
                sec_best_dist=best_dist;
                best_dist=dist;
                best_idx=j;
            }
            else if(dist<sec_best_dist){
                sec_best_dist=dist;             
            }
        }
        if(best_idx!=-1 && (float)best_dist/(float)sec_best_dist < 0.75f){
            temp[*num_matches].idx1=i;
            temp[*num_matches].idx2=best_idx;
            temp[*num_matches].hamming_distance=best_dist;
            (*num_matches)++;
        }

    }
    Match *result=malloc(*num_matches*sizeof(Match));
    if(!result){
        free(temp);
        return NULL;    
    }

    for(int i=0;i<*num_matches;i++){
        result[i]=temp[i];
    }
    free(temp);
    return result;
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