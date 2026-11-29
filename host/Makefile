# Convenience wrapper: the build is CMake (CMakeLists.txt). `make` configures build/ and builds
# libamyx, amyx-test and the examples; `make install PREFIX=...`; `make clean`.
PREFIX ?= /usr/local
BUILD  ?= build
CMAKE_FLAGS ?=

all: $(BUILD)/CMakeCache.txt
	cmake --build $(BUILD) -j
	ln -sf $(BUILD)/amyx-test amyx-test

$(BUILD)/CMakeCache.txt:
	cmake -B $(BUILD) -DCMAKE_INSTALL_PREFIX=$(PREFIX) $(CMAKE_FLAGS)

install: all
	cmake --install $(BUILD)

test: all
	cd $(BUILD) && ctest --output-on-failure

# ESP32-S3 cross-check of the DSP slot plugins (docker image espressif/idf:v5.4.1)
esp-lint:
	dsp-host/tools/esp_lint.sh

# the host-side DSP plugin report (amyx-dsp check for every registered plugin)
dsp-check: all
	$(BUILD)/dsp-host/amyx-dsp check

clean:
	rm -rf $(BUILD) amyx-test

.PHONY: all install test clean esp-lint dsp-check
