CC      = gcc
CFLAGS  = -Wall -Wextra -pthread -g -O0
LIBS    = -lSDL2 -lSDL2_image -lSDL2_ttf -lm
SRC_DIR = src
SRCS    = $(SRC_DIR)/main.c \
          $(SRC_DIR)/vehicle.c \
          $(SRC_DIR)/intersection.c \
          $(SRC_DIR)/parking.c \
          $(SRC_DIR)/controller.c \
          $(SRC_DIR)/renderer.c \
          $(SRC_DIR)/utils.c
TARGET  = sim

all: $(TARGET)

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET) $(LIBS)

clean:
	rm -f $(TARGET)

run: all
	./$(TARGET)

run-20: all
	./$(TARGET) 20

valgrind: all
	valgrind --leak-check=full --track-origins=yes ./$(TARGET) 5

.PHONY: all clean run run-20 valgrind
