CFLAGS ?= -O3 -march=native -ffast-math -Wall -Wextra

# the live view (nwaim -w) needs Xlib; without it, everything else still works
ifeq ($(shell pkg-config --exists x11 && echo yes),yes)
VIEW_FLAGS := $(shell pkg-config --cflags x11)
VIEW_LIBS := $(shell pkg-config --libs x11)
else
VIEW_FLAGS := -DNO_X11
endif

nwaim: nwaim.c flymany.h learn.c learn.h mapfit.c mapfit.h view.c view.h
	$(CC) $(CFLAGS) $(VIEW_FLAGS) -o $@ nwaim.c learn.c mapfit.c view.c $(VIEW_LIBS) -lm

clean:
	rm -f nwaim

.PHONY: clean
