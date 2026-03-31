CC = gcc
CFLAGS = -Wall -Wextra -g -Iinclude
VPATH = src include
OBJECTS = main.o image.o detector.o matcher.o geometry.o

vo: $(OBJECTS)
	$(CC) $(CFLAGS) $(OBJECTS) -o vo

image.o: image.c image.h
	$(CC) $(CFLAGS) -c $<

detector.o: detector.c detector.h 
	$(CC) $(CFLAGS) -c $<

matcher.o: matcher.c matcher.h
	$(CC) $(CFLAGS) -c $<

geometry.o: geometry.c geometry.h
	$(CC) $(CFLAGS) -c $<

main.o: main.c 
	$(CC) $(CFLAGS) -c $<

clean:
	rm -f $(OBJECTS) vo
