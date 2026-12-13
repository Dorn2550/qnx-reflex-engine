# Deterministic Robot Collision & Thruster Reflex Engine
#
#   make qnx    -> build/qnx/reflex_engine   (QNX SDP: qcc -Vgcc_ntox86_64)
#   make host   -> build/host/reflex_engine  (Linux/WSL: gcc, POSIX fallback)
#   make clean
#
# Other QNX targets:  make qnx QNX_VARIANT=gcc_ntoaarch64le

TARGET      := reflex_engine
SRC_DIR     := src
SRCS        := $(wildcard $(SRC_DIR)/*.c)
HDRS        := $(wildcard $(SRC_DIR)/*.h)

# ---- QNX Neutrino (source qnxsdp-env.sh first) ----------------------
QCC         ?= qcc
QNX_VARIANT ?= gcc_ntox86_64
QNX_CFLAGS  := -V$(QNX_VARIANT) -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter
QNX_LDLIBS  := -lm -lsocket

# ---- Host Linux / POSIX --------------------------------------------
HOST_CC     ?= gcc
HOST_CFLAGS := -std=gnu11 -O2 -Wall -Wextra -Wno-unused-parameter -D_GNU_SOURCE -pthread
HOST_LDLIBS := -pthread -lm

QNX_OUT     := build/qnx/$(TARGET)
HOST_OUT    := build/host/$(TARGET)

.PHONY: all qnx host clean

all: host

qnx: $(QNX_OUT)

host: $(HOST_OUT)

$(QNX_OUT): $(SRCS) $(HDRS)
	@mkdir -p $(dir $@)
	$(QCC) $(QNX_CFLAGS) -o $@ $(SRCS) $(QNX_LDLIBS)
	@echo "Built $@ for QNX ($(QNX_VARIANT))"

$(HOST_OUT): $(SRCS) $(HDRS)
	@mkdir -p $(dir $@)
	$(HOST_CC) $(HOST_CFLAGS) -o $@ $(SRCS) $(HOST_LDLIBS)
	@echo "Built $@ for host (POSIX fallback)"

clean:
	rm -rf build
