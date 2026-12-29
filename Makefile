CFLAGS ?= -O3 -march=native -ffast-math -Wall -Wextra

nwaim: nwaim.c mapfit.c mapfit.h
	$(CC) $(CFLAGS) -o $@ nwaim.c mapfit.c -lm

clean:
	rm -f nwaim

.PHONY: clean
