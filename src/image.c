#include "image.h"
#include <stdlib.h>
#include <stdio.h>

Image *image_create(int width,int height){
    Image *image = malloc(sizeof(Image));
    if(!image) return NULL;
    image->width=width;
    image->height=height;
    image->pixels= malloc(width*height);
    if(!image->pixels){
        free(image);
        return NULL;
    }
    return image;
}

Image *image_load(const char *path){
    FILE *fp=fopen(path,"rb");
    if(!fp) return NULL;
    char arr[3];
    int width,height,maxval;
    fscanf(fp,"%s %d %d %d",arr,&width,&height,&maxval);
    if(arr[0]!='P' || arr[1]!='5' || maxval!=255){
        fclose(fp);
        return NULL;
    }   
    Image *image=image_create(width,height);
     if(!image){
        fclose(fp);
        return NULL;
    }
    size_t read=fread(image->pixels,1,width*height,fp);
    if(read!=(size_t)(width*height)){
        image_free(image);
        fclose(fp);
        return NULL;
    }
    fclose(fp);
    return image;
}

int image_save(const Image *image,const char *path){
    FILE *fp=fopen(path,"wb");
    if(!fp) return 0;

    fprintf(fp,"P5\n%d %d\n255\n",image->width,image->height);
    fwrite(image->pixels,1,image->width*image->height,fp);
    fclose(fp);
    return 1;
}

void image_free(Image *image){
    if(image){
        free(image->pixels);
        free(image);
    }
}

void draw_line(unsigned char *buf, int buf_width, int buf_height,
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
