#ifndef IMAGE_H
#define IMAGE_H

typedef struct Image Image;

struct Image {
    int width;
    int height;
    unsigned char *pixels;
};

#define PIXEL(img, r, c) ((img)->pixels[(r)*(img)->width+(c)])

Image *image_create(int width, int height);

Image *image_load(const char *path);

int image_save(const Image *image,const char *path);

void image_free(Image *image);

void draw_line(unsigned char *buf, int buf_width, int buf_height,
               int r1, int c1, int r2, int c2,
               unsigned char R, unsigned char G, unsigned char B);

#endif 