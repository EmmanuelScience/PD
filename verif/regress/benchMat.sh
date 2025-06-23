#!/bin/bash

# This script can be run from anywhere in the cva6 directory
# Find the cva6 root directory
CVA6_ROOT="$( cd "$( dirname "${BASH_SOURCE[0]}" )/../.." && pwd )"
cd "$CVA6_ROOT/verif/sim" || { echo "Error: Cannot find verif/sim directory"; exit 1; }

echo "Working directory: $(pwd)"

# Adjust the path to your Multithreaded_cva6 directory
MATRIX_BASE="/mnt/c/chomsky/Academics/Spring-2025/PD/Multithreaded_cva6/Multithreaded_cva6"

# Set up CVA6 environment
export RISCV=~/riscv-toolchain.bare/riscv
export RISCV_CC=~/riscv-toolchain.bare/riscv/bin/riscv64-unknown-elf-gcc
export DV_TARGET=cv32a60x  # Use cv64a6_imafdc_sv39 for 64-bit
export DV_SIMULATORS=veri-testharness

# Source the setup script if it exists
if [ -f "./setup-env.sh" ]; then
    source ./setup-env.sh
fi

# CVA6 build flags
CVA6_FLAGS="--target $DV_TARGET --iss=$DV_SIMULATORS --iss_yaml cva6.yaml --linker ../../config/gen_from_riscv_config/linker/link.ld"

# Compiler flags matching your original setup but adapted for CVA6
GCC_CFLAGS=(
    -fno-tree-loop-distribute-patterns
    -static
    -mcmodel=medany
    -fvisibility=hidden
    -nostdlib
    -nostartfiles
    -lgcc
    -O2
    --no-inline
    -DNOPRINT
    -DNDEBUG
    -DCRC_CHECK=1
    -DNON_INTRUSIVE_CRC_CHECK=0
    -march=rv32imc_zba_zbb_zbs_zbc  # for cv32a60x
    -mabi=ilp32                      # for cv32a60x
)

# Include paths
INCLUDES=(
    -I$MATRIX_BASE/codes/src
    -I$MATRIX_BASE/codes/aifftr
    -I../tests/custom/env
    -I../tests/custom/common
)

# Source files - using CVA6's runtime files but your application code
CVA6_RUNTIME=(
    ../tests/custom/common/syscalls.c
    ../tests/custom/common/crt.S
)

# Your aifftr benchmark files
MATRIX_SOURCES=(
    $MATRIX_BASE/codes/aifftr/bmark_lite.c
    $MATRIX_BASE/codes/aifftr/algotst.c
    $MATRIX_BASE/codes/src/thal.c
    $MATRIX_BASE/codes/src/crc.c
    $MATRIX_BASE/codes/src/heap.c
    $MATRIX_BASE/codes/src/thlib.c
)

# Combine all options
GCC_OPTS="${CVA6_RUNTIME[*]} ${GCC_CFLAGS[*]} ${INCLUDES[*]}"

# Check if cva6.py exists
if [ ! -f "cva6.py" ]; then
    echo "Error: cva6.py not found in $(pwd)"
    echo "Make sure you're in the correct directory or the script paths are correct"
    exit 1
fi

# First create the stubs file
cat > aifftr_stubs.c << 'EOF'
#include <stdarg.h>
#include <stdint.h>

typedef struct { int quot; int rem; } div_t;

div_t div(int numerator, int denominator) {
    div_t result;
    result.quot = numerator / denominator;
    result.rem = numerator % denominator;
    return result;
}

static unsigned long rand_seed = 1;
int rand(void) {
    rand_seed = (rand_seed * 1103515245 + 12345) & 0x7fffffff;
    return (int)(rand_seed);
}

void srand(unsigned int seed) { rand_seed = seed; }

int vprintf(const char *format, va_list ap) { return 0; }

int vsprintf(char *str, const char *format, va_list ap) {
    char *dst = str;
    const char *src = format;
    while (*src) {
        if (*src == '%') {
            src++;
            if (*src) src++;
            *dst++ = '?';
        } else {
            *dst++ = *src++;
        }
    }
    *dst = '\0';
    return dst - str;
}
EOF

# Build the aifftr benchmark with stubs
# Combine all gcc options into a single string, including stubs
ALL_GCC_OPTS="${MATRIX_SOURCES[1]} ${MATRIX_SOURCES[2]} ${MATRIX_SOURCES[3]} ${MATRIX_SOURCES[4]} ${MATRIX_SOURCES[5]} aifftr_stubs.c ${CVA6_RUNTIME[0]} ${CVA6_RUNTIME[1]} ${GCC_CFLAGS[@]} ${INCLUDES[@]}"

echo "Building aifftr benchmark..."
python3 cva6.py $CVA6_FLAGS \
    --c_tests "${MATRIX_SOURCES[0]}" \
    --sv_seed 1 \
    --gcc_opts "$ALL_GCC_OPTS"

echo "Build complete. Output should be in out_*/directed_tests/"
echo "Run with the same command you used for median, just change the .o file path"