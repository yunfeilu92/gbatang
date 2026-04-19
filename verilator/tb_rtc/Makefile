# Standalone Verilator testbench for gba_gpio_rtc.sv
#
# Builds only the RTC module (no rest of GBATang core) with a small
# C++ driver (tb_rtc_main.cpp). Produces obj_dir/Vgba_gpio_rtc which,
# when run, executes 5 unit tests and exits 0 on pass / 1 on fail.

TOP     = gba_gpio_rtc
SRC     = ../../src/memory/$(TOP).sv
DRIVER  = tb_rtc_main.cpp
OUT     = obj_dir/V$(TOP)

VFLAGS  = --cc --exe --build -j 1 \
          -Wno-WIDTH -Wno-UNUSED -Wno-PINMISSING \
          --top-module $(TOP)

.PHONY: all run clean

all: $(OUT)

$(OUT): $(SRC) $(DRIVER)
	@echo "### Verilate + build $(TOP) standalone ###"
	verilator $(VFLAGS) -CFLAGS "-O2 -g" $(SRC) $(DRIVER)

run: $(OUT)
	./$(OUT)

clean:
	rm -rf obj_dir
