DSP := ../../firmware/components/dsp_core
CFLAGS := -std=c99 -Wall -Wextra -O2 -I$(DSP)/include

test_dsp: test_dsp.c $(DSP)/fft.c $(DSP)/gcc_phat.c $(DSP)/vad.c $(DSP)/tracker.c $(DSP)/chirp.c
	$(CC) $(CFLAGS) -o $@ $^ -lm

.PHONY: run clean
run: test_dsp
	./test_dsp

clean:
	rm -f test_dsp
