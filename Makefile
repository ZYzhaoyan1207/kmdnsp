CC      = g++
INCLUDES = -I/usr/include
LIBDIRS = -L/usr/lib64
LIBS = -lboost_thread -lboost_system -lpthread

CFLAGS  = -g -fmessage-length=0 -c -Wall -Wextra -pedantic \
          -Wredundant-decls -Wdisabled-optimization \
          -Wctor-dtor-privacy -Wnon-virtual-dtor -Woverloaded-virtual \
          -Wsign-promo -Wold-style-cast -Werror=return-type \
          -DLINUX -std=c++11 -Ofast $(INCLUDES)

LDFLAGS = $(LIBDIRS) $(LIBS)

MODEL = model/graph.cpp
ALGORITHMS = algorithms/direct.cpp
SOURCES = $(MODEL) $(ALGORITHMS) main.cpp

OBJECTS = $(SOURCES:.cpp=.o)

all: $(OBJECTS)
	$(CC) $(OBJECTS) -o ./run.exec $(LDFLAGS)

.cpp.o:
	$(CC) $(CFLAGS) $< -o $@ 

.cc.o:
	$(CC) $(CFLAGS) $< -o $@

clean:
	rm -rf *.o
	rm -rf model/*.o
	rm -rf algorithms/*.o
	rm -f ./run.exec