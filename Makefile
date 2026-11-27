CC ?= cc
CFLAGS ?= -O2 -Wall -Wextra
CFLAGS += -std=c99 -fwrapv

all: takcli

takcli: takcli.c takdec.c takdec.h
	$(CC) $(CFLAGS) takcli.c takdec.c -o $@

test: test_synth.c takdec.c takdec.h takcli
	$(CC) $(CFLAGS) test_synth.c takdec.c -o test_synth && ./test_synth && ./takcli -c synth.tak synth.wav

clean:
	rm -f takcli test_synth *.o synth.*
