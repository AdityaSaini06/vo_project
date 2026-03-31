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