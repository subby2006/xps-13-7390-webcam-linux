# Fedora build dependencies: gcc make vulkan-headers vulkan-loader-devel
# glslang pkgconf-pkg-config python3. Runtime requires libvulkan and a GPU ICD.
CC ?= cc
CFLAGS ?= -O2 -Wall -Wextra
VULKAN_CFLAGS ?= $(shell pkg-config --cflags vulkan)
VULKAN_LIBS ?= $(shell pkg-config --libs vulkan)
GLSLANG_VALIDATOR ?= glslangValidator
PYTHON ?= python3

.PHONY: all clean
all: build/libipu4_gpu.so

build:
	mkdir -p build

build/temporal.spv: isp.comp | build
	$(GLSLANG_VALIDATOR) -V --target-env vulkan1.0 -DTEMPORAL=1 -o $@ $<

build/spatial.spv: isp.comp | build
	$(GLSLANG_VALIDATOR) -V --target-env vulkan1.0 -DSPATIAL=1 -o $@ $<

build/demosaic.spv: isp.comp | build
	$(GLSLANG_VALIDATOR) -V --target-env vulkan1.0 -o $@ $<

build/shaders.h: build/temporal.spv build/spatial.spv build/demosaic.spv embed-shaders.py
	$(PYTHON) embed-shaders.py build $@

build/libipu4_gpu.so: vulkan.c build/shaders.h
	$(CC) $(CPPFLAGS) $(CFLAGS) $(VULKAN_CFLAGS) -std=c11 -fPIC -shared -Wl,-z,defs -o $@ vulkan.c $(VULKAN_LIBS)

clean:
	rm -rf build
