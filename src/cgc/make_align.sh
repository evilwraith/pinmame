#!/bin/sh
# cgc_align.c -> cgc_align_so.h (needs arm-linux-gnueabihf-gcc and python3)
set -e
cd "$(dirname "$0")"
so=$(mktemp)
arm-linux-gnueabihf-gcc -shared -nostdlib -O2 -fPIC -fno-builtin -fno-stack-protector -Wall -Wextra -o "$so" cgc_align.c
python3 - "$so" > cgc_align_so.h <<'P'
import sys
so = open(sys.argv[1], 'rb').read()
print('// license:BSD-3-Clause')
print('// Made by src/cgc/make_align.sh from cgc_align.c: a 32-bit ARM library, which the 64-bit build cannot compile itself')
print('static const unsigned char cgc_align_so[] = {')
for i in range(0, len(so), 32): print('\t' + ','.join(str(b) for b in so[i:i + 32]) + ',')
print('};')
P
rm -f "$so"
