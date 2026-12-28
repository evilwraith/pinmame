#!/bin/sh
# The libraries for a game's own 32-bit process: cgc_align.c -> cgc_align_so.h, cgc_fh2_lib.c -> cgc_fh2_lib_so.h
# (needs arm-linux-gnueabihf-gcc and python3)
set -e
cd "$(dirname "$0")"
so=$(mktemp)
for name in cgc_align cgc_fh2_lib; do
	arm-linux-gnueabihf-gcc -shared -nostdlib -O2 -fPIC -fno-builtin -fno-stack-protector -Wall -Wextra -o "$so" $name.c
	python3 - "$so" $name > ${name}_so.h <<'P'
import sys
so = open(sys.argv[1], 'rb').read()
print('// license:BSD-3-Clause')
print('// Made by src/cgc/make_arm32.sh from %s.c: a 32-bit ARM library, which the 64-bit build cannot compile itself' % sys.argv[2])
print('static const unsigned char %s_so[] = {' % sys.argv[2])
for i in range(0, len(so), 32): print('\t' + ','.join(str(b) for b in so[i:i + 32]) + ',')
print('};')
P
done
rm -f "$so"
