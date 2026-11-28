#include "../src/fpga_bitstream.h"
#include <stdio.h>
#include <stdlib.h>

static void emit(uint8_t value) { putchar(value); }

int main(int argc, char **argv) {
    static uint8_t input[128 * 1024];
    if (argc != 2) return 2;
    unsigned size = (unsigned)fread(input, 1, sizeof(input), stdin);
    return fpga_stream_image(input, size, (unsigned)strtoul(argv[1], NULL, 10), emit) ? 0 : 1;
}
