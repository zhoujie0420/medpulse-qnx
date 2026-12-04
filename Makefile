CC ?= cc
QNX_CC ?= qcc
CFLAGS = -std=c11 -O2 -Wall -Wextra
LDFLAGS = -lm
TARGET = build/medpulse_qnx
SRC = src/medpulse_qnx.c

.PHONY: all qnx test clean

all: $(TARGET)

$(TARGET): $(SRC) src/medpulse_qnx.h
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRC) $(LDFLAGS) -o $(TARGET)

qnx: $(SRC) src/medpulse_qnx.h
	@mkdir -p build
	$(QNX_CC) -Vgcc_ntox86_64 $(CFLAGS) $(SRC) $(LDFLAGS) -o $(TARGET)

test: $(TARGET)
	./$(TARGET) --self-test

clean:
	rm -rf build *.o
