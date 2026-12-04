CFLAGS ?= -O2 -Wall -Wextra
PREFIX ?= /usr/local

ipu4-softisp: ipu4-softisp.c gpu-backend.c gpu-backend.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -DGPU_LIBRARY_PATH='"$(PREFIX)/lib/xps7390/libipu4_gpu.so"' -o $@ ipu4-softisp.c gpu-backend.c -lm -ldl

install: ipu4-softisp
	install -D -m755 ipu4-softisp $(DESTDIR)$(PREFIX)/bin/ipu4-softisp
	if test -f gpu/build/libipu4_gpu.so; then \
		install -D -m755 gpu/build/libipu4_gpu.so $(DESTDIR)$(PREFIX)/lib/xps7390/libipu4_gpu.so; \
	fi

clean:
	rm -f ipu4-softisp

.PHONY: install clean gpu install-gpu
gpu:
	$(MAKE) -C gpu

install-gpu: gpu
	$(MAKE) install
