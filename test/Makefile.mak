CC      := gcc
CFLAGS  := -Wall -Wextra -Werror -std=c99 -pedantic -O2 -I../firmware/Core/Inc
LDFLAGS := -lm

SRCS    := test_foc.c \
           ../firmware/Core/Src/foc_math.c \
           ../firmware/Core/Src/pmsm_plant.c

TARGET  := test_foc

.PHONY: all test clean

all: $(TARGET)

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) $(SRCS) -o $(TARGET) $(LDFLAGS)

test: $(TARGET)
	./$(TARGET) ../simulink/foc_ref_trace.csv ../evidence/c_closed_loop_trace.csv

clean:
	rm -f $(TARGET) $(TARGET).exe